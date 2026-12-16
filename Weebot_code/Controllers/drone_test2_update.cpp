// drone_test2_update.cpp  --  Icarus demo controller (Webots R2025a, Mavic 2 Pro)
//
// This is Based on our team's original drone_test2 controller
//.    
//    What it does:
//   * Down-facing camera ("downcam", body-mounted, wide FOV) finds the red pad.
//     Detection is brightness-independent (ratio test) so the dim-light test works.
//   * Tilt-compensated vision: the camera is fixed to the body, so the roll/pitch
//     the drone uses to move would make the pad appear to move. The IMU angles are
//     removed before the pad offset is computed.
//   * Each camera fix gives a pad position on the ground; fixes are filtered into
//     one estimate and the drone flies to that estimate (fast, smooth control loop),
//     instead of chasing raw, noisy image errors.
//   * States: TAKEOFF -> SEARCH -> ALIGN -> DESCEND (FINAL below 0.3 m) -> LANDED,
//     ABORT (pad lost 0.5 s -> hover; back -> resume; not back in 8 s -> land),
//     EMERGENCY (space bar, controlled descent).
//   * Soft touchdown: descends until ground contact, then ramps the motors down.
//   * Delivery mission ("mission" trials, and free runs in the Webots window): plans a
//     route from the depot to the yard around every tree in DEF OBSTACLES (A* + line-of-
//     sight smoothing), flies it under the pine canopy, then hands over to vision.
//   * Open-loop baseline mode: GPS-only descent with 2 m (1 sigma) GPS error.
//   * Trial runner: reads logs/<ICARUS_PLAN>, places the drone at the start offset,
//     applies wind / dim light / hidden pad, logs one row per trial, then resets.
//   * Cinematic camera + live "what the drone sees" HUD when the window is shown.
//
// Environment variables
//   ICARUS_PLAN   plan file in logs/ (set by scripts/run_trials.ps1). Not set: one free
//                 run (the delivery mission if the world has a DEPOT, otherwise a landing).
//   ICARUS_BATCH  quit Webots when the plan is done.
//   ICARUS_TRACE  write a per-step flight trace (CSV) to this path (debugging).
//
// Keys (click the 3D view first): SPACE emergency landing, C cinematic camera on/off.

#include <webots/Camera.hpp>
#include <webots/Display.hpp>
#include <webots/Field.hpp>
#include <webots/GPS.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Keyboard.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/RangeFinder.hpp>
#include <webots/Supervisor.hpp>

#include <algorithm>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iostream>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>
#ifdef _WIN32
#include <direct.h>
#define GETCWD _getcwd
#else
#include <unistd.h>
#define GETCWD getcwd
#endif

using namespace webots;

// -----tunables-----------------
namespace {

const double PI = 3.14159265358979323846;
const double G = 9.81;

// Heights are above the ground (0 = drone resting on the floor).
const double HOVER_H = 1.5;            // search height (proposal: 1.5 m)
const double CRUISE_H = 2.0;           // mission cruise height: under the pine canopy (starts ~3 m)
const double CLIMB_RATE = 0.9;         // m/s
const double DESCENT_FAST = 0.30;      // m/s above 0.6 m camera height (faster costs accuracy)
const double DESCENT_FINAL = 0.30;     // m/s for the last ~0.3 m (touchdown)
const double DESCENT_SLOW = 0.15;      // m/s below
const double EMERGENCY_RATE = 0.40;    // m/s controlled emergency descent
const double FINAL_HEIGHT = 0.30;      // camera height below which the pad fills the view
const double ALIGN_TOL_M = 0.15;       // pad within this (and slow) -> start descending (the gate does the rest)
const double SEARCH_YAW = 1.0;         // yaw command while searching
const double ABORT_AFTER_S = 0.5;      // pad lost this long -> hover (goal: abort within 1 s)
const double ABORT_TIMEOUT_S = 8.0;    // hover this long without the pad -> land in place
const double TRIAL_TIMEOUT_S = 90.0;
const double MISSION_TIMEOUT_S = 180.0;
const double SETTLE_S = 0.4;           // after spawning: motors idle, sensors settle
const double MEASURE_AFTER_S = 1.0;    // after touchdown: measure the landing error
const double MOTOR_RAMP_S = 0.5;       // after touchdown: motors ramp to zero

// Camera (must match the "downcam" in the world file)
const int VISION_PERIOD_MS = 32;       // ~30 fps, like the Pi camera
const double CAM_HFOV = 2.0;           // rad
// Playback speed when the run is started in Webots' normal (real-time) mode. 
//The controller switches to fast mode and paces it to this multiple of real time. Physics is unchanged.
const double PLAYBACK_SPEED = 1.5;
// Forward obstacle sensing (mission): camera + depth sensor looking ahead
const int SENSE_PERIOD_MS = 96;       // ~10 Hz: each update renders the scene twice
const double SENSE_RANGE = 8.0;        // m, obstacles shown in the vision window
const double CORRIDOR_HALF = 0.6;      // m, half width of the flight corridor checked ahead
const double CORRIDOR_VERT = 0.5;      // m above/below the drone
const double AVOID_DIST = 3.0;         // m, react to anything in the corridor closer than this
const double AVOID_ACC = 1.0;          // m/s^2, largest sideways push away from it
const double CAM_REST_H = 0.005;       // camera height above the pad top when landed
const int MIN_RED_PIXELS = 150;
const int REQUIRED_FRAMES = 5;
const double PAD_FILTER = 0.35;        // weight of each new fix in the pad estimate

// Horizontal control (accelerations in m/s^2). Inner loop: equilibrium tilt =
// disturbance / P gain, so 1 disturbance unit = G / P m/s^2 of acceleration.
const double ROLL_P = 50.0;
const double PITCH_P = 30.0;
const double KP_POS = 2.6;             // (m/s^2)/m      -> ~1.6 rad/s, faster than the wind gusts
const double KD_POS = 3.2;             // (m/s^2)/(m/s)  -> well damped
const double KI_POS = 1.2;             // (m/s^2)/(m s)  trims out steady wind
const double I_LIMIT = 1.0;            // m/s^2 (wind)
const double PREC_ACC_LIMIT = 1.3;     // m/s^2 in hover/landing (roll tilt limit allows ~1.2)
// Tilt limits, measured with ramped step commands at hover: stable to 0.12 rad of roll and
// 0.20 rad of pitch as long as the command ramps (CMD_SLEW). Sudden jumps of ~3 units flip it.
const double MAX_PITCH_TILT = 0.17;    // rad (~10 degrees): forward flight uses pitch
const double MAX_ROLL_TILT = 0.12;     // rad (~7 degrees)
const double CMD_SLEW = 6.0;           // inner-loop units per second
const double DRAG = 0.6;               // 1/s, world damping 0.5/s -> ~0.69/s

// Mission cruise
const double CRUISE_SPEED = 2.2;       // m/s (faster cuts the tree corners closer and saves no time)
const double LOOKAHEAD = 1.8;          // m
const double KV = 1.8;                 // (m/s^2)/(m/s)
const double BRAKE_ACC = 0.6;          // m/s^2 used to plan the stop at the end of the route
const double PLAN_RES = 0.25;          // m
const double PLAN_SAFETY = 0.85;       // drone half-span + margin, added to every obstacle
const double GPS_HANDOFF[2] = {0.8, -0.6};  // where "GPS" puts the drone; vision does the rest

// Yaw
const double K_YAW = 1.6;
const double YAW_LIMIT = 1.3;

// Altitude: PID on height with speed damping, added to the hover motor speed.
// Thrust per propeller = 0.00026 w^2 and hover is w ~ 69.4 rad/s for the 0.51 kg Mavic,
// so 1 rad/s more on all four motors gives ~0.28 m/s^2 of vertical acceleration.
const double VERTICAL_THRUST = 69.4;   // rad/s, hover (from the original controller)
const double ALT_KP = 20.0;            // (rad/s)/m      -> ~2.5 rad/s closed loop
const double ALT_KD = 16.0;            // (rad/s)/(m/s)  -> critically damped
const double ALT_KI = 6.0;             // (rad/s)/(m s)  removes the hover-speed error
const double ALT_I_LIMIT = 6.0;        // rad/s
const double ALT_LIMIT = 9.0;          // rad/s either way (~2.5 m/s^2)

// Disturbances for the robustness trials
const double WIND_FORCE_N = 0.5;
const double DIM_FACTOR = 0.25;
const double HIDE_H = 1.0;             // forced lost-pad test: hide when below this height
const double HIDE_DURATION_S = 3.0;
const double GPS_SIGMA_M = 2.0;        // baseline: 95% radius 4.9 m -> sigma = 2.0 m

enum State { SETTLE, TAKEOFF, CRUISE, APPROACH, SEARCH, ALIGN, DESCEND, ABORT, NAVIGATE, LANDED, EMERGENCY };
enum Mode { MODE_VISION, MODE_BASELINE, MODE_MISSION };

double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
double wrapPi(double a) { return std::atan2(std::sin(a), std::cos(a)); }

struct P2 { double x = 0, y = 0; };

// ----trial plan-------
struct Trial {
  bool active = false;       // true when a plan file drives this run
  bool done = false;         // plan exhausted
  int id = 0;
  Mode mode = MODE_VISION;
  double dx = 0, dy = 0, yaw = 0;
  bool wind = false, dim = false, forcedLost = false, record = false;
  int index = 0, total = 0;
};

std::string logDir() { return "../../logs/"; }

Trial loadTrial(std::string &planName) {
  Trial t;
  const char *env = std::getenv("ICARUS_PLAN");
  if (!env || !*env) return t;  // no plan: one free run
  planName = env;
  std::ifstream plan(logDir() + planName);
  if (!plan) {
    std::cout << "Plan " << planName << " not found in logs/. Free run." << std::endl;
    return t;
  }
  std::vector<std::string> rows;
  std::string line;
  std::getline(plan, line);  // header
  while (std::getline(plan, line))
    if (!line.empty() && line != "\r") rows.push_back(line);
  t.total = (int)rows.size();
  int n = 0;
  {
    std::ifstream c(logDir() + planName + ".counter");
    if (c) c >> n;
  }
  // Guard: if the previous trial left no result (Webots restarted the controller before it
  // finished, which happens now and then between trials), run that trial again, once.
  if (n > 0 && n <= t.total) {
    std::string prevId = rows[n - 1].substr(0, rows[n - 1].find(','));
    std::string resPath = logDir() + (planName == "trial_plan.csv" ? std::string("trials.csv") : planName + ".results.csv");
    bool found = false;
    std::ifstream rf(resPath);
    for (std::string r; std::getline(rf, r);)
      if (r.compare(0, prevId.size() + 1, prevId + ",") == 0) { found = true; break; }
    int retried = -1;
    { std::ifstream m(logDir() + planName + ".retry"); if (m) m >> retried; }
    if (!found && retried != n - 1) {
      std::cout << "Trial " << prevId << " left no result; running it again." << std::endl;
      n -= 1;
      std::ofstream(logDir() + planName + ".retry") << n;
    }
  }
  t.active = true;
  t.index = n;
  if (n >= t.total) { t.done = true; return t; }
  std::stringstream ss(rows[n]);
  std::string f[9];
  for (int i = 0; i < 9 && std::getline(ss, f[i], ','); i++) {}
  t.id = std::atoi(f[0].c_str());
  t.mode = f[1].find("baseline") != std::string::npos ? MODE_BASELINE
         : f[1].find("mission") != std::string::npos  ? MODE_MISSION
                                                      : MODE_VISION;
  t.dx = std::atof(f[2].c_str());
  t.dy = std::atof(f[3].c_str());
  t.yaw = std::atof(f[4].c_str());
  t.wind = std::atoi(f[5].c_str()) != 0;
  t.dim = std::atoi(f[6].c_str()) != 0;
  t.forcedLost = std::atoi(f[7].c_str()) != 0;
  t.record = std::atoi(f[8].c_str()) != 0;
  std::ofstream(logDir() + planName + ".counter") << (n + 1);
  return t;
}

const char *modeName(Mode m) { return m == MODE_BASELINE ? "baseline" : (m == MODE_MISSION ? "mission" : "vision"); }

void appendResult(const std::string &file, const Trial &t, double errCm, double acq, double landing,
                  int crash, double abortT) {
  bool exists = false;
  { std::ifstream in(file); exists = (bool)in; }
  std::ofstream out(file, std::ios::app);
  if (!exists)
    out << "trial,controller,start_offset_m,wind,dim_light,landing_error_cm,acq_time_s,"
           "landing_time_s,crash,forced_lost_pad,abort_time_s\n";
  out << t.id << "," << modeName(t.mode) << "," << std::sqrt(t.dx * t.dx + t.dy * t.dy) << ","
      << (t.wind ? 1 : 0) << "," << (t.dim ? 1 : 0) << "," << errCm << "," << acq << "," << landing << ","
      << crash << "," << (t.forcedLost ? 1 : 0) << ",";
  if (t.forcedLost) out << abortT;
  out << "\n";
}

// ----obstacles + planner-----
struct Obstacle { double x, y, r; };

// Radius of each tree type at cruise height (from the PROTO meshes / bounding objects).
double treeRadius(const std::string &type) {
  if (type == "Pine") return 0.45;          // bare trunk below ~3 m
  if (type == "Oak") return 2.0;            // foliage from ~1 m
  if (type == "Cypress") return 0.95;
  if (type == "Sassafras") return 4.6;
  if (type == "BigSassafras") return 7.8;
  return 1.0;
}

bool pointFree(const std::vector<Obstacle> &obs, double x, double y, double extra) {
  for (const Obstacle &o : obs)
    if (std::hypot(x - o.x, y - o.y) <= o.r + PLAN_SAFETY + extra) return false;
  return true;
}

bool segmentFree(const std::vector<Obstacle> &obs, P2 a, P2 b, double extra) {
  int n = std::max(2, (int)(std::hypot(b.x - a.x, b.y - a.y) / 0.1));
  for (int i = 0; i <= n; i++) {
    double t = (double)i / n;
    if (!pointFree(obs, a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, extra)) return false;
  }
  return true;
}

// A* on a grid over inflated circles (with a small cost for passing close to obstacles,
// which centres the route in the gaps), then line-of-sight shortcutting.
std::vector<P2> planRoute(const std::vector<Obstacle> &obs, P2 start, P2 goal) {
  const double x0 = std::min(start.x, goal.x) - 8, x1 = std::max(start.x, goal.x) + 8;
  const double y0 = std::min(start.y, goal.y) - 18, y1 = std::max(start.y, goal.y) + 18;
  const int nx = (int)((x1 - x0) / PLAN_RES) + 1, ny = (int)((y1 - y0) / PLAN_RES) + 1;
  std::vector<char> blocked(nx * ny, 0);
  std::vector<float> penalty(nx * ny, 0.f);
  for (int i = 0; i < nx; i++)
    for (int j = 0; j < ny; j++) {
      double x = x0 + i * PLAN_RES, y = y0 + j * PLAN_RES, d = 1e9;
      for (const Obstacle &o : obs) d = std::min(d, std::hypot(x - o.x, y - o.y) - o.r - PLAN_SAFETY);
      blocked[i * ny + j] = d <= 0;
      penalty[i * ny + j] = d > 1.0 ? 0.f : (float)((1.0 - d) * 2.0);
    }
  auto cellOf = [&](P2 p) {
    int i = std::clamp((int)std::lround((p.x - x0) / PLAN_RES), 0, nx - 1);
    int j = std::clamp((int)std::lround((p.y - y0) / PLAN_RES), 0, ny - 1);
    return i * ny + j;
  };
  const int s = cellOf(start), g = cellOf(goal);
  blocked[s] = blocked[g] = 0;
  std::vector<double> cost(nx * ny, 1e18);
  std::vector<int> came(nx * ny, -1);
  typedef std::pair<double, int> QE;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> open;
  cost[s] = 0;
  open.push({0, s});
  const int di[8] = {1, -1, 0, 0, 1, 1, -1, -1}, dj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const int gi = g / ny, gj = g % ny;
  while (!open.empty()) {
    QE top = open.top();
    open.pop();
    int c = top.second;
    if (c == g) break;
    int ci = c / ny, cj = c % ny;
    for (int k = 0; k < 8; k++) {
      int ni = ci + di[k], nj = cj + dj[k];
      if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
      int n = ni * ny + nj;
      if (blocked[n]) continue;
      double nc = cost[c] + std::hypot(di[k], dj[k]) * PLAN_RES * (1.0 + penalty[n]);
      if (nc < cost[n]) {
        cost[n] = nc;
        came[n] = c;
        open.push({nc + std::hypot(ni - gi, nj - gj) * PLAN_RES, n});
      }
    }
  }
  std::vector<P2> raw;
  if (came[g] < 0 && g != s) return raw;  // no route
  for (int c = g; c >= 0; c = came[c]) {
    P2 p;
    p.x = x0 + (c / ny) * PLAN_RES;
    p.y = y0 + (c % ny) * PLAN_RES;
    raw.push_back(p);
    if (c == s) break;
  }
  std::reverse(raw.begin(), raw.end());
  raw.front() = start;
  raw.back() = goal;
  std::vector<P2> out{raw.front()};
  size_t i = 0;
  while (i + 1 < raw.size()) {
    size_t j = raw.size() - 1;
    while (j > i + 1 && !segmentFree(obs, raw[i], raw[j], 0.15)) j--;
    out.push_back(raw[j]);
    i = j;
  }
  return out;
}

struct Route {
  std::vector<P2> pts;
  std::vector<double> s;  // cumulative length
  double length() const { return s.empty() ? 0 : s.back(); }
  void build(const std::vector<P2> &p) {
    pts = p;
    s.assign(p.size(), 0.0);
    for (size_t i = 1; i < p.size(); i++) s[i] = s[i - 1] + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y);
  }
  P2 at(double d) const {
    d = clampd(d, 0, length());
    for (size_t i = 1; i < pts.size(); i++)
      if (d <= s[i] || i + 1 == pts.size()) {
        double seg = std::max(1e-9, s[i] - s[i - 1]), t = (d - s[i - 1]) / seg;
        P2 r;
        r.x = pts[i - 1].x + (pts[i].x - pts[i - 1].x) * t;
        r.y = pts[i - 1].y + (pts[i].y - pts[i - 1].y) * t;
        return r;
      }
    return pts.back();
  }
  // Progress along the route closest to p, searched near the previous progress so it
  // only moves forward.
  double project(P2 p, double prev) const {
    double best = prev, bestD = 1e18;
    for (double d = std::max(0.0, prev - 1.0); d <= std::min(length(), prev + 6.0); d += 0.05) {
      P2 q = at(d);
      double dd = std::hypot(q.x - p.x, q.y - p.y);
      if (dd < bestD) { bestD = dd; best = d; }
    }
    return std::max(prev, best);
  }
};

// -----control helpers--------
struct Cmd { double pitch = 0, roll = 0; };

// Body-frame acceleration request -> pitch/roll disturbances for the inner loop.
Cmd accelToCmd(double aF, double aR) {
  Cmd c;
  c.pitch = clampd(-aF * PITCH_P / G, -MAX_PITCH_TILT * PITCH_P, MAX_PITCH_TILT * PITCH_P);  // negative = forward
  c.roll = clampd(-aR * ROLL_P / G, -MAX_ROLL_TILT * ROLL_P, MAX_ROLL_TILT * ROLL_P);      // negative = right
  return c;
}

// Position hold / precision move to a world point. Returns world-frame acceleration.
P2 holdAccel(P2 err, P2 vel, P2 &integ, double dt, bool useIntegral) {
  if (useIntegral) {
    integ.x = clampd(integ.x + KI_POS * err.x * dt, -I_LIMIT, I_LIMIT);
    integ.y = clampd(integ.y + KI_POS * err.y * dt, -I_LIMIT, I_LIMIT);
  }
  P2 a;
  a.x = KP_POS * err.x - KD_POS * vel.x + integ.x;
  a.y = KP_POS * err.y - KD_POS * vel.y + integ.y;
  double m = std::hypot(a.x, a.y);
  if (m > PREC_ACC_LIMIT) { a.x *= PREC_ACC_LIMIT / m; a.y *= PREC_ACC_LIMIT / m; }
  return a;
}

std::string stateText(State s, double hc, Mode mode) {
  switch (s) {
    case SETTLE: return "READY";
    case TAKEOFF: return "TAKEOFF";
    case CRUISE: return "EN ROUTE - AVOIDING OBSTACLES";
    case APPROACH: return "ARRIVING - SWITCHING TO VISION";
    case SEARCH: return "SEARCH";
    case ALIGN: return "ALIGN";
    case DESCEND:
      if (mode == MODE_BASELINE) return "BLIND DESCENT (GPS only)";
      return hc < FINAL_HEIGHT ? "FINAL" : "DESCEND";
    case ABORT: return "ABORT: PAD LOST - HOVER";
    case NAVIGATE: return "GPS NAVIGATE (open loop)";
    case LANDED: return mode == MODE_MISSION ? "DELIVERED" : "LANDED";
    case EMERGENCY: return "EMERGENCY LANDING";
  }
  return "?";
}

// Axis-angle orientation for a Viewpoint looking from pos to target (z up, looks along +x).
void lookAt(const double pos[3], const double target[3], double rot[4]) {
  double dx = target[0] - pos[0], dy = target[1] - pos[1], dz = target[2] - pos[2];
  double yaw = std::atan2(dy, dx), pitch = -std::atan2(dz, std::hypot(dx, dy));
  double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  double w = cy * cp, x = -sy * sp, y = cy * sp, z = sy * cp;
  double ang = 2 * std::acos(clampd(w, -1, 1)), s = std::sqrt(std::max(1e-12, 1 - w * w));
  rot[0] = x / s; rot[1] = y / s; rot[2] = z / s; rot[3] = ang;
}

void scaleField(Node *n, const char *name, double factor) {
  if (!n) return;
  Field *f = n->getField(name);
  if (f) f->setSFFloat(f->getSFFloat() * factor);
}

}  // namespace

// ------ main -------
int main() {
  Supervisor *robot = new Supervisor();
  const int timeStep = (int)robot->getBasicTimeStep();
  const double dt = timeStep / 1000.0;

  GPS *gps = robot->getGPS("gps");
  gps->enable(timeStep);
  InertialUnit *imu = robot->getInertialUnit("inertial unit");
  imu->enable(timeStep);
  Gyro *gyro = robot->getGyro("gyro");
  gyro->enable(timeStep);
  Keyboard *keyboard = robot->getKeyboard();
  keyboard->enable(timeStep);

  Camera *cam = robot->getCamera("downcam");
  if (!cam) {
    std::cout << "WARNING: no 'downcam' in the world, using the forward gimbal camera.\n"
                 "         Use worlds/icarus_demo.wbt for the demo." << std::endl;
    cam = robot->getCamera("camera");
  }
  if (!cam) {
    std::cout << "Camera not found!" << std::endl;
    delete robot;
    return 1;
  }
  cam->enable(VISION_PERIOD_MS);
  const int W = cam->getWidth();
  const int H = cam->getHeight();
  const double FX = (W / 2.0) / std::tan(CAM_HFOV / 2.0);

  Motor *fl = robot->getMotor("front left propeller");
  Motor *fr = robot->getMotor("front right propeller");
  Motor *rl = robot->getMotor("rear left propeller");
  Motor *rr = robot->getMotor("rear right propeller");
  Motor *motors[4] = {fl, fr, rl, rr};
  for (Motor *m : motors) {
    m->setPosition(INFINITY);
    m->setVelocity(1.0);  // idle spin keeps the physics awake (as in the original)
  }

  if (const char *lp = std::getenv("ICARUS_STDOUT")) std::freopen(lp, "a", stdout);  // debugging

  // -------- trial setup --------------------
  std::string planName;
  Trial trial = loadTrial(planName);
  const std::string resultFile =
      logDir() + (planName == "trial_plan.csv" ? std::string("trials.csv") : planName + ".results.csv");
  const bool batch = std::getenv("ICARUS_BATCH") != nullptr;

  if (trial.done) {
    std::cout << "ALL " << trial.total << " TRIALS DONE. Results: " << resultFile << std::endl;
    if (batch) robot->simulationQuit(0);
    else robot->simulationSetMode(Supervisor::SIMULATION_MODE_PAUSE);
    while (robot->step(timeStep) != -1) {}
    delete robot;
    return 0;
  }

  Node *self = robot->getSelf();
  Node *targetNode = robot->getFromDef("TARGET");
  Node *sun = robot->getFromDef("SUN");
  Node *sky = robot->getFromDef("SKY");
  Node *depot = robot->getFromDef("DEPOT");
  Node *obstacleGroup = robot->getFromDef("OBSTACLES");
  Node *view = robot->getFromDef("VIEW");
  double tx = 0, ty = 0, tz = 0;
  if (targetNode) {
    const double *p = targetNode->getField("translation")->getSFVec3f();
    tx = p[0]; ty = p[1]; tz = p[2];
  }
  double spawnZ = 0.065;
  if (self) spawnZ = self->getField("translation")->getSFVec3f()[2];

  Mode mode = trial.active ? trial.mode : (depot && obstacleGroup ? MODE_MISSION : MODE_VISION);

  if (trial.active && (!self || !targetNode)) {
    std::cout << "ERROR: plan mode needs supervisor TRUE and DEF TARGET in the world." << std::endl;
    robot->simulationQuit(1);
    while (robot->step(timeStep) != -1) {}
    delete robot;
    return 1;
  }

  robot->step(timeStep);  // the scene must be stepped once before the drone can be moved

  std::mt19937 rng(12345 + trial.id);
  double estX = tx, estY = ty;  // baseline GPS estimate of the pad
  if (trial.active) {
    double pos[3] = {tx + trial.dx, ty + trial.dy, spawnZ};
    double yaw0 = trial.yaw;
    if (mode == MODE_MISSION && depot) {
      const double *d = depot->getField("translation")->getSFVec3f();
      pos[0] = d[0]; pos[1] = d[1];
      yaw0 = 0.0;
    }
    self->getField("translation")->setSFVec3f(pos);
    double rot[4] = {0, 0, 1, yaw0};
    self->getField("rotation")->setSFRotation(rot);
    self->resetPhysics();
    if (trial.dim) {
      scaleField(sun, "luminosity", DIM_FACTOR);
      scaleField(sun, "intensity", DIM_FACTOR);
      scaleField(sun, "ambientIntensity", DIM_FACTOR);
      scaleField(sky, "luminosity", DIM_FACTOR);
    }
    std::normal_distribution<double> gpsNoise(0.0, GPS_SIGMA_M);
    estX = tx + gpsNoise(rng);
    estY = ty + gpsNoise(rng);
    std::cout << "TRIAL " << trial.id << " (" << trial.index + 1 << "/" << trial.total << ") "
              << modeName(mode) << " offset=(" << trial.dx << "," << trial.dy << ") wind=" << trial.wind
              << " dim=" << trial.dim << " forcedLost=" << trial.forcedLost << std::endl;
  } else {
    std::cout << (mode == MODE_MISSION ? "Free run: delivery mission from the depot."
                                       : "Free run: vision landing.") << std::endl;
  }

  // ---- mission route --------------------------------------------------------------
  std::vector<Obstacle> obstacles;
  Route route;
  if (mode == MODE_MISSION && obstacleGroup) {
    Field *ch = obstacleGroup->getField("children");
    for (int i = 0; ch && i < ch->getCount(); i++) {
      Node *n = ch->getMFNode(i);
      Field *tf = n ? n->getField("translation") : nullptr;
      if (!tf) continue;
      const double *p = tf->getSFVec3f();
      double r = treeRadius(n->getTypeName());
      Field *sc = n->getField("scale");
      if (sc && sc->getType() == Field::SF_FLOAT) r *= sc->getSFFloat();
      obstacles.push_back({p[0], p[1], r});
    }
  }

  // Presentation (cinematic camera, HUD, route markers) only when someone can see it.
  const char *snapDir = std::getenv("ICARUS_SNAP");  // debugging: save the 3D view every 0.5 s
  double nextSnap = 0.0;
  const bool presentation = !(batch && !trial.record) || snapDir;
  bool cinematic = view != nullptr;  // the follow camera is always on (C toggles it)
  Display *hud = robot->getDisplay("hud");  // computer-vision view, shown in every run
  if (hud) hud->setFont("Arial", 11, true);
  std::vector<unsigned char> hudBuf(hud ? (size_t)hud->getWidth() * hud->getHeight() * 4 : 0);
  // Forward sensing for the mission: what the drone itself sees ahead.
  Camera *fcam = mode == MODE_MISSION ? robot->getCamera("frontcam") : nullptr;
  RangeFinder *depth = mode == MODE_MISSION ? robot->getRangeFinder("frontdepth") : nullptr;
  if (!fcam || !depth) fcam = nullptr, depth = nullptr;
  if (fcam) { fcam->enable(SENSE_PERIOD_MS); depth->enable(SENSE_PERIOD_MS); }
  double nextSense = 0.0;
  bool senseView = false;            // vision window shows the forward sensing view
  double threatDist = 99.0;          // nearest thing inside the flight corridor (m, forward)
  double threatLat = 0.0;            // its sideways position (m, left positive)
  bool sensorsOn = fcam != nullptr;
  bool avoidingNow = false;
  double avoidTime = 0.0, minCorridor = 99.0;

  std::ofstream trace;
  if (const char *tp = std::getenv("ICARUS_TRACE")) {
    bool fresh = !std::ifstream(tp).good();
    trace.open(tp, std::ios::app);
    if (fresh) trace << "t,state,x,y,z,roll,pitch,yaw,vx,vy,vz,padx,pady,seen,red,cmdp,cmdr,yawcmd,truez,camx,camy,camz,tgx,tgy,tgz\n";
  }

  // ---- state ----------------------------------------------------------------------
  State state = SETTLE;
  double groundZ = spawnZ;        // GPS z when resting on the ground (measured in SETTLE)
  double altInteg = 0.0;          // altitude integrator (rad/s)
  double desiredH = 0.0;          // desired height above ground
  double yawRef = 0.0;
  P2 hold, integ;
  double progress = 0.0;
  int routeMarkers = 0;

  int detectFrames = 0;
  bool confirmed = false, padKnown = false;
  int outliers = 0;
  P2 pad;                          // filtered pad estimate (world)
  double lastSeen = -1e9, nextVision = 0.0;
  double cx = W / 2.0, cy = H / 2.0;
  int redCount = 0, bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
  int hudFrame = 0;

  double searchStart = 0, acqAt = -1, acqAbs = -1;
  double abortStart = 0, abortTime = 99.0, hideTime = -1;
  bool hidden = false, hideDone = false;
  double landedAt = -1, navArrived = -1, contactSince = -1;
  double errF = 1.0;  // smoothed horizontal error during the descent
  double lastSpeeds[4] = {0, 0, 0, 0};
  int crash = 0;
  bool recording = false;

  // camera
  double camPos[3] = {0, 0, 0}, camTgt[3] = {0, 0, 0};
  bool camInit = false;
  double orbitAngle = 0.0;
  double followAngle = 0.0;
  bool followInit = false;
  std::deque<std::pair<double, P2>> trail;  // (time, position) for the chase camera
  double lastTrail = -1;
  int lastKey = -1;

  // ---- playback pacing ----------------------------------------------------------------------
  using Clock = std::chrono::steady_clock;
  double playback = PLAYBACK_SPEED;
  if (const char *ps = std::getenv("ICARUS_SPEED")) playback = std::atof(ps);
  // The marker remembers that fast mode was our doing, so a Reset (which keeps fast mode) still paces.
  const std::string paceMarker = logDir() + ".playback";
  const auto mode0 = robot->simulationGetMode();
  bool pacing = playback > 1.0 && !batch &&
                (mode0 == Supervisor::SIMULATION_MODE_REAL_TIME ||
                 (mode0 == Supervisor::SIMULATION_MODE_FAST && std::ifstream(paceMarker).good()));
  if (pacing) {
    robot->simulationSetMode(Supervisor::SIMULATION_MODE_FAST);
    std::ofstream(paceMarker) << playback;
    std::cout << "Playing at " << playback << "x real time." << std::endl;
  }
  Clock::time_point paceStart = Clock::now();
  double paceSim0 = robot->getTime();
  auto pace = [&]() {
    if (!pacing) return;
    if (robot->simulationGetMode() == Supervisor::SIMULATION_MODE_REAL_TIME)  // normal play pressed again
      robot->simulationSetMode(Supervisor::SIMULATION_MODE_FAST);
    const double target = (robot->getTime() - paceSim0) / playback;
    const double elapsed = std::chrono::duration<double>(Clock::now() - paceStart).count();
    if (elapsed > target + 0.25) {  // behind (after a pause or a slow frame): restart the clock, don't race
      paceStart = Clock::now();
      paceSim0 = robot->getTime();
    } else if (target > elapsed + 0.002) {
      std::this_thread::sleep_for(std::chrono::duration<double>(target - elapsed));
    }
  };

  // ---- main loop ------------------------------------------------------------------
  while (robot->step(timeStep) != -1) {
    pace();
    const double now = robot->getTime();
    const double *pos = gps->getValues();
    const double *rpy = imu->getRollPitchYaw();
    const double *gy = gyro->getValues();
    const double roll = rpy[0], pitch = rpy[1], yaw = rpy[2];
    double sv[3] = {0, 0, 0};
    if (state != SETTLE) {  // the first readings after a spawn jump are not real motion
      const double *s = gps->getSpeedVector();
      sv[0] = s[0]; sv[1] = s[1]; sv[2] = s[2];
    }
    const double hAG = pos[2] - groundZ;                // height above ground
    const double hc = std::max(0.02, hAG + CAM_REST_H);  // camera height above the pad top
    P2 me; me.x = pos[0]; me.y = pos[1];
    P2 vel; vel.x = sv[0]; vel.y = sv[1];
    const double speed = std::hypot(vel.x, vel.y);

    if (recording == false && trial.active && trial.record && now > 2 * dt) {
      char cwd[1024];
      std::string dir = GETCWD(cwd, sizeof cwd) ? std::string(cwd) : std::string(".");
      char name[80];
      const char *tag = mode == MODE_BASELINE ? "baseline"
                      : mode == MODE_MISSION  ? "mission"
                      : trial.forcedLost      ? "lostpad"
                      : trial.wind            ? "wind"
                                              : "vision";
      std::snprintf(name, sizeof name, "/../../recordings/trial_%03d_%s.mp4", trial.id, tag);
      robot->movieStartRecording(dir + name, 1280, 720, 0, 90, 1, false);
      recording = true;
    }

    // ---- keys -----------------------------------------------------------------------
    int key = keyboard->getKey();
    if (key == ' ' && state != LANDED && state != EMERGENCY && state != SETTLE) {
      state = EMERGENCY;
      hold = me;
      std::cout << "EMERGENCY LANDING ACTIVATED" << std::endl;
    }
    if ((key == 'C' || key == 'c') && key != lastKey && view) {
      cinematic = !cinematic;
      std::cout << "Cinematic camera " << (cinematic ? "on" : "off") << std::endl;
    }
    lastKey = key;

    // ---- crash check (flipped) ------------------------------------------------------
    if (state != LANDED && state != SETTLE && (std::fabs(roll) > 1.2 || std::fabs(pitch) > 1.2)) {
      crash = 1;
      std::cout << "CRASH detected (airframe flipped)." << std::endl;
      state = LANDED;
      landedAt = now;
      for (int i = 0; i < 4; i++) lastSpeeds[i] = 0;
    }

    // ---- vision ---------------------------------------------------------------------
    if (!senseView && now + 1e-9 >= nextVision) {
      nextVision += VISION_PERIOD_MS / 1000.0;
      const unsigned char *img = cam->getImage();
      if (img) {
        long sumX = 0, sumY = 0;
        int n = 0, x0 = W, y0 = H, x1 = -1, y1 = -1;
        for (int y = 0; y < H; y++) {
          const unsigned char *row = img + (size_t)y * W * 4;
          for (int x = 0; x < W; x++) {
            int b = row[4 * x], g = row[4 * x + 1], r = row[4 * x + 2];
            if (r >= 40 && r > 2 * g && r > 2 * b) {
              n++; sumX += x; sumY += y;
              if (x < x0) x0 = x;
              if (x > x1) x1 = x;
              if (y < y0) y0 = y;
              if (y > y1) y1 = y;
            }
          }
        }
        redCount = n;
        if (n >= MIN_RED_PIXELS) {
          cx = (double)sumX / n;
          cy = (double)sumY / n;
          bx0 = x0; by0 = y0; bx1 = x1; by1 = y1;
          detectFrames++;
          lastSeen = now;
          // Pad position on the ground. Image up = forward, image right = right.
          // Remove the body tilt: nose-down pitch tilts the camera backwards,
          // right-down roll tilts it to the left.
          bool whole = x0 > 2 && y0 > 2 && x1 < W - 3 && y1 < H - 3;
          if (state != SETTLE && state != LANDED && whole && hc > 0.12) {
            double aF = std::atan2(-(cy - H / 2.0), FX) - pitch;
            double aR = std::atan2(cx - W / 2.0, FX) - roll;
            double eF = hc * std::tan(clampd(aF, -1.3, 1.3));
            double eR = hc * std::tan(clampd(aR, -1.3, 1.3));
            P2 m;
            m.x = me.x + eF * std::cos(yaw) + eR * std::sin(yaw);
            m.y = me.y + eF * std::sin(yaw) - eR * std::cos(yaw);
            if (!padKnown) {
              pad = m; padKnown = true; outliers = 0;
            } else if (std::hypot(m.x - pad.x, m.y - pad.y) > 0.6 && ++outliers < 3) {
              // single wild fix (glint, partial view): ignore
            } else {
              if (outliers >= 3) pad = m;  // consistently elsewhere: re-lock
              pad.x += PAD_FILTER * (m.x - pad.x);
              pad.y += PAD_FILTER * (m.y - pad.y);
              outliers = 0;
            }
          }
        } else {
          detectFrames = 0;
        }
        bool was = confirmed;
        confirmed = detectFrames >= REQUIRED_FRAMES;
        if (confirmed && !was && mode != MODE_BASELINE) std::cout << "Red Target Detected!" << std::endl;
        if (!confirmed && was && mode != MODE_BASELINE) std::cout << "Lost Target!" << std::endl;
        if (confirmed && acqAt < 0 && (state == SEARCH || state == APPROACH || state == ALIGN) &&
            mode != MODE_BASELINE) {
          acqAt = now - searchStart;
          acqAbs = now;
        }

        // HUD: what the drone sees, with the detection drawn on top (~15 fps).
        if (hud && !senseView && (hudFrame++ % 2 == 0)) {
          const int hw = hud->getWidth(), hh = hud->getHeight();
          const int sx = W / hw, sy = H / hh;
          for (int y = 0; y < hh; y++)
            for (int x = 0; x < hw; x++) {
              const unsigned char *p = img + ((size_t)(y * sy) * W + (size_t)x * sx) * 4;
              unsigned char *q = &hudBuf[((size_t)y * hw + x) * 4];
              if (p[2] >= 40 && p[2] > 2 * p[1] && p[2] > 2 * p[0]) {
                q[0] = 0x70; q[1] = 0xFF; q[2] = 0x30;  // pixel the detector classified as pad
              } else {
                q[0] = p[0]; q[1] = p[1]; q[2] = p[2];
              }
              q[3] = 255;
            }
          ImageRef *ir = hud->imageNew(hw, hh, hudBuf.data(), Display::BGRA);
          hud->imagePaste(ir, 0, 0, false);
          hud->imageDelete(ir);
          hud->setAlpha(1.0);
          hud->setColor(0xFFFFFF);
          hud->drawLine(hw / 2 - 8, hh / 2, hw / 2 + 8, hh / 2);
          hud->drawLine(hw / 2, hh / 2 - 8, hw / 2, hh / 2 + 8);
          bool seenNow = n >= MIN_RED_PIXELS;
          if (seenNow) {
            int rx = bx0 / sx, ry = by0 / sy, rw = std::max(2, (bx1 - bx0) / sx), rh = std::max(2, (by1 - by0) / sy);
            hud->setColor(confirmed ? 0x30FF70 : 0xFFD040);
            hud->drawRectangle(rx - 2, ry - 2, rw + 4, rh + 4);
            hud->drawRectangle(rx - 3, ry - 3, rw + 6, rh + 6);
            hud->drawLine(hw / 2, hh / 2, (int)(cx / sx), (int)(cy / sy));
          }
          if (state == LANDED) {  // the camera is pressed against the pad: show the result instead
            hud->setAlpha(1.0);
            hud->setColor(0x14181C);
            hud->fillRectangle(0, 0, hw, hh);
            hud->setColor(0x30FF70);
            hud->drawText("TOUCHDOWN", hw / 2 - 32, hh / 2 - 6);
            seenNow = false;
          }
          hud->setColor(0x101418);  // solid bars: Display alpha blending renders them light grey
          hud->setAlpha(1.0);
          hud->fillRectangle(0, 0, hw, 18);
          hud->fillRectangle(0, hh - 18, hw, 18);
          hud->setAlpha(1.0);
          hud->setColor(seenNow ? (confirmed ? 0x30FF70 : 0xFFD040) : 0xFFFFFF);
          hud->drawText(state == LANDED ? "COMPUTER VISION   LANDED"
                        : seenNow ? (confirmed ? "COMPUTER VISION   PAD LOCKED" : "COMPUTER VISION   PAD?")
                                  : "COMPUTER VISION   SEARCHING",
                        6, 4);
          char hb[96];
          double e = padKnown ? 100.0 * std::hypot(pad.x - me.x, pad.y - me.y) : -1;
          if (e >= 0) std::snprintf(hb, sizeof hb, "pad px %d   height %.2f m   offset %.0f cm", n, std::max(0.0, hAG), e);
          else std::snprintf(hb, sizeof hb, "pad px %d   height %.2f m", n, std::max(0.0, hAG));
          hud->setColor(0xFFFFFF);
          hud->drawText(hb, 6, hh - 15);
        }
      }
    }
    // ---- forward obstacle sensing (mission flight) --------------------------------------
    const bool wasSense = senseView;
    senseView = sensorsOn && (state == CRUISE || (state == TAKEOFF && hAG > 0.6));
    // the down camera is not needed while flying the route; pausing it keeps the sim fast
    if (senseView && !wasSense) cam->disable();
    if (!senseView && wasSense) { cam->enable(VISION_PERIOD_MS); nextVision = now + VISION_PERIOD_MS / 1000.0; }
    if (sensorsOn && !senseView && state != SETTLE && state != TAKEOFF) {
      fcam->disable(); depth->disable(); sensorsOn = false;  // landing: the down camera takes over
      threatDist = 99.0;
    }
    if (senseView && now + 1e-9 >= nextSense) {
      nextSense = now + SENSE_PERIOD_MS / 1000.0;
      const float *dimg = depth->getRangeImage();
      const unsigned char *fimg = fcam->getImage();
      if (dimg && fimg) {
        const int DW = depth->getWidth(), DH = depth->getHeight();
        const double fd = (DW / 2.0) / std::tan(depth->getFov() / 2.0);
        const double maxR = depth->getMaxRange() - 0.05;
        const double cr = std::cos(roll), sr = std::sin(roll), cpt = std::cos(pitch), spt = std::sin(pitch);
        static std::vector<unsigned char> cls;
        static std::vector<float> rng;
        cls.assign((size_t)DW * DH, 0);
        rng.assign((size_t)DW * DH, 99.f);
        double nearest = 99.0, latSum = 0.0; int latN = 0;
        std::vector<double> colMin(DW, 99.0);
        for (int v = 0; v < DH; v++)
          for (int u = 0; u < DW; u++) {
            const double d = dimg[v * DW + u];
            if (!(d > 0.0) || d >= maxR) continue;
            // depth pixel -> point in the drone's level frame (forward, left, up)
            const double X = d, Y = -(u - DW / 2.0) / fd * d, Z = -(v - DH / 2.0) / fd * d;
            const double y1 = Y * cr - Z * sr, z1 = Y * sr + Z * cr;
            const double x2 = X * cpt + z1 * spt, z2 = -X * spt + z1 * cpt;
            if (hAG + z2 < 0.3) continue;  // ground
            const double r = std::hypot(x2, y1);
            if (r > SENSE_RANGE) continue;
            const size_t k = (size_t)v * DW + u;
            cls[k] = 1; rng[k] = (float)r;
            colMin[u] = std::min(colMin[u], r);
            if (x2 > 0.05 && x2 < AVOID_DIST && std::fabs(y1) < CORRIDOR_HALF && std::fabs(z2) < CORRIDOR_VERT) {
              cls[k] = 2;  // inside the corridor and close enough to steer around
              if (x2 < nearest - 0.3) { nearest = x2; latSum = 0; latN = 0; }
              if (x2 < nearest + 0.3) { nearest = std::min(nearest, x2); latSum += y1; latN++; }
            }
          }
        threatDist = nearest;
        threatLat = latN ? latSum / latN : 0.0;

        // group columns into obstacles (one box per tree / object)
        struct Obj { int u0, u1, top, bot; double r; bool threat; };
        std::vector<Obj> objs;
        for (int u = 0; u < DW; u++) {
          if (colMin[u] > SENSE_RANGE) continue;
          int u1 = u;
          while (u1 + 1 < DW && colMin[u1 + 1] <= SENSE_RANGE && std::fabs(colMin[u1 + 1] - colMin[u1]) < 0.7) u1++;
          if (u1 - u >= 1) {
            Obj o{u, u1, DH, -1, 99.0, false};
            for (int uu = u; uu <= u1; uu++) o.r = std::min(o.r, colMin[uu]);
            for (int uu = u; uu <= u1; uu++)
              for (int v = 0; v < DH; v++) {
                const size_t k = (size_t)v * DW + uu;
                if (cls[k] && rng[k] < o.r + 1.0) { o.top = std::min(o.top, v); o.bot = std::max(o.bot, v); }
                if (cls[k] == 2) o.threat = true;
              }
            if (o.bot >= o.top) objs.push_back(o);
          }
          u = u1;
        }
        std::sort(objs.begin(), objs.end(), [](const Obj &a, const Obj &b) { return a.r < b.r; });
        if (objs.size() > 5) objs.resize(5);

        if (hud && (hudFrame++ % 2 == 0)) {
          const int hw = hud->getWidth(), hh = hud->getHeight();
          const int FW = fcam->getWidth(), FH = fcam->getHeight();
          for (int y = 0; y < hh; y++)
            for (int x = 0; x < hw; x++) {
              const unsigned char *p = fimg + ((size_t)(y * FH / hh) * FW + (size_t)(x * FW / hw)) * 4;
              unsigned char *q = &hudBuf[((size_t)y * hw + x) * 4];
              double b = p[0], g = p[1], r = p[2];
              const size_t k = (size_t)(y * DH / hh) * DW + (size_t)(x * DW / hw);
              if (cls[k]) {  // tint what the depth sensor sees: red = close, yellow, blue = far
                double t = clampd(rng[k] / SENSE_RANGE, 0.0, 1.0), hr, hg, hb, a = 0.55;
                if (cls[k] == 2) { hr = 255; hg = 30; hb = 30; a = 0.7; }
                else if (t < 0.5) { hr = 255; hg = 60 + 280 * t; hb = 30; }
                else { hr = 255 - 390 * (t - 0.5); hg = 200 + 40 * (t - 0.5); hb = 30 + 450 * (t - 0.5); }
                r = r * (1 - a) + hr * a; g = g * (1 - a) + hg * a; b = b * (1 - a) + hb * a;
              }
              q[0] = (unsigned char)clampd(b, 0, 255); q[1] = (unsigned char)clampd(g, 0, 255);
              q[2] = (unsigned char)clampd(r, 0, 255); q[3] = 255;
            }
          ImageRef *ir = hud->imageNew(hw, hh, hudBuf.data(), Display::BGRA);
          hud->imagePaste(ir, 0, 0, false);
          hud->imageDelete(ir);
          hud->setAlpha(1.0);
          const bool avoiding = threatDist < AVOID_DIST;
          // the flight corridor the depth sensor checks, drawn as a tunnel at the drone's height
          const double fh = (hw / 2.0) / std::tan(depth->getFov() / 2.0);
          auto proj = [&](double x, double y, double z, int &pu, int &pv) {
            const double Xc = x * cpt - z * spt, Zc = x * spt + z * cpt;
            pu = (int)(hw / 2.0 - fh * y / Xc); pv = (int)(hh / 2.0 - fh * Zc / Xc);
          };
          int nu[4], nv[4], fu[4], fv[4];
          const double cy[4] = {CORRIDOR_HALF, -CORRIDOR_HALF, -CORRIDOR_HALF, CORRIDOR_HALF};
          const double cz[4] = {CORRIDOR_VERT, CORRIDOR_VERT, -CORRIDOR_VERT, -CORRIDOR_VERT};
          for (int i = 0; i < 4; i++) { proj(1.5, cy[i], cz[i], nu[i], nv[i]); proj(AVOID_DIST, cy[i], cz[i], fu[i], fv[i]); }
          hud->setColor(avoiding ? 0xFF4040 : 0x40FFB0);
          for (int i = 0; i < 4; i++) {
            const int j = (i + 1) % 4;
            hud->drawLine(nu[i], nv[i], nu[j], nv[j]);
            hud->drawLine(fu[i], fv[i], fu[j], fv[j]);
            hud->drawLine(nu[i], nv[i], fu[i], fv[i]);
          }
          for (const Obj &o : objs) {
            const int x0 = o.u0 * hw / DW, x1 = (o.u1 + 1) * hw / DW, y0 = o.top * hh / DH, y1 = (o.bot + 1) * hh / DH;
            hud->setColor(o.threat ? 0xFF4040 : (o.r < AVOID_DIST ? 0xFFB030 : 0x70D0FF));
            hud->drawRectangle(x0, y0, x1 - x0, y1 - y0);
            char lb[16];
            std::snprintf(lb, sizeof lb, "%.1f m", o.r);
            hud->drawText(lb, x0 + 2, std::max(20, std::min(hh - 32, y1 - 14)));  // at the base
          }
          hud->setColor(0x101418);
          hud->fillRectangle(0, 0, hw, 18);
          hud->fillRectangle(0, hh - 18, hw, 18);
          char tb[96];
          if (avoiding) std::snprintf(tb, sizeof tb, "OBSTACLE SENSING   AVOIDING  %.1f m", threatDist);
          else std::snprintf(tb, sizeof tb, "OBSTACLE SENSING   PATH CLEAR");
          hud->setColor(avoiding ? 0xFF6060 : 0x30FF70);
          hud->drawText(tb, 6, 4);
          if (objs.empty()) std::snprintf(tb, sizeof tb, "depth: nothing within %.0f m", SENSE_RANGE);
          else std::snprintf(tb, sizeof tb, "depth: %d objects   nearest %.1f m", (int)objs.size(), objs[0].r);
          hud->setColor(0xFFFFFF);
          hud->drawText(tb, 6, hh - 15);
        }
      }
    }

    const double lostFor = now - lastSeen;
    const bool visible = lostFor < ABORT_AFTER_S;

    // ---- disturbances for robustness trials -----------------------------------------
    if (trial.active && trial.wind && self && state != LANDED && state != SETTLE) {
      double phase = 2.0 * PI * now / 4.0;
      double mag = WIND_FORCE_N * (0.7 + 0.3 * std::sin(phase));
      double ang = 0.7 + 0.3 * std::sin(0.37 * now);
      double f[3] = {mag * std::cos(ang), mag * std::sin(ang), 0.0};
      self->addForce(f, false);
    }
    if (trial.active && trial.forcedLost && targetNode) {
      if (!hideDone && !hidden && state == DESCEND && hAG < HIDE_H) {
        double p[3] = {tx, ty, -1.0};
        targetNode->getField("translation")->setSFVec3f(p);
        hidden = true;
        hideTime = now;
        std::cout << "TEST: pad hidden." << std::endl;
      }
      if (hidden && now - hideTime >= HIDE_DURATION_S) {
        double p[3] = {tx, ty, tz};
        targetNode->getField("translation")->setSFVec3f(p);
        hidden = false;
        hideDone = true;
        std::cout << "TEST: pad restored." << std::endl;
      }
    }

    // ---- state machine ----------------------------------------------------------------
    P2 accW;                  // world-frame acceleration request
    double yawCmd = 0.0;
    bool yawHold = true;
    auto goHold = [&](P2 target, bool useI) {
      P2 e; e.x = target.x - me.x; e.y = target.y - me.y;
      accW = holdAccel(e, vel, integ, dt, useI);
    };
    auto startAbort = [&]() {
      state = ABORT;
      abortStart = now;
      hold = me;
      desiredH = std::max(hAG, 0.5);
      if (hideTime >= 0 && abortTime > 90) abortTime = now - hideTime;
      std::cout << "ABORT: pad lost. Hovering." << std::endl;
    };

    switch (state) {
      case SETTLE:
        if (now >= SETTLE_S) {
          groundZ = pos[2];
          hold = me;
          yawRef = yaw;
          altInteg = 0.0;
          desiredH = 0.0;
          state = TAKEOFF;
          std::cout << "Automatic Drone Flight Started!" << std::endl;
          if (mode == MODE_MISSION) {
            P2 goal; goal.x = tx + GPS_HANDOFF[0]; goal.y = ty + GPS_HANDOFF[1];
            std::vector<P2> p = planRoute(obstacles, me, goal);
            if (p.size() < 2) {
              std::cout << "No route found to the yard. Landing here." << std::endl;
              mode = MODE_VISION;
            } else {
              route.build(p);
              progress = 0.0;
              std::printf("Route planned: %.1f m, %d waypoints, %d obstacles avoided.\n", route.length(),
                          (int)p.size(), (int)obstacles.size());
              std::fflush(stdout);
              P2 first = route.at(std::min(2.0, route.length()));
              yawRef = std::atan2(first.y - me.y, first.x - me.x);
              if (presentation) {  // glowing route markers at cruise height
                std::ostringstream ss;
                ss << "DEF ROUTE Group { children [";
                int k = 0;
                for (double d = 1.0; d < route.length() - 0.5; d += 0.9, k++) {
                  P2 q = route.at(d);
                  ss << " Pose { translation " << q.x << " " << q.y << " " << groundZ + CRUISE_H - 0.15
                     << " children [ ";
                  if (k == 0)
                    ss << "DEF ROUTE_DOT Shape { castShadows FALSE appearance PBRAppearance { baseColor 0.2 0.8 1 "
                          "emissiveColor 0.1 0.65 1 transparency 0.35 roughness 1 metalness 0 } geometry Sphere "
                          "{ radius 0.045 subdivision 1 } }";
                  else
                    ss << "USE ROUTE_DOT";
                  ss << " ] }";
                }
                ss << " ] }";
                robot->getRoot()->getField("children")->importMFNodeFromString(-1, ss.str());
                routeMarkers = k;
              }
            }
          }
        }
        break;

      case TAKEOFF: {
        const double h = mode == MODE_MISSION ? CRUISE_H : HOVER_H;
        // The propellers need ~2.5 s to spin up from idle; climb only once airborne.
        if (hAG < 0.03) desiredH = 0.25;  // more thrust here does not lift off sooner and upsets the attitude loop
        else desiredH = std::min(h, desiredH + CLIMB_RATE * dt);
        if (hAG > 0.3) goHold(hold, false);  // no horizontal corrections while touching the ground
        if (hAG >= h - 0.12) {
          searchStart = now;
          integ = P2();
          if (mode == MODE_BASELINE) {
            state = NAVIGATE;
            std::cout << "Navigating on GPS only (open loop)." << std::endl;
          } else if (mode == MODE_MISSION) {
            state = CRUISE;
            std::cout << "Cruise height reached. Flying the route." << std::endl;
          } else {
            state = SEARCH;
            std::cout << "Takeoff altitude reached. Searching for the red pad..." << std::endl;
          }
        }
        break;
      }

      case CRUISE: {
        desiredH = CRUISE_H;
        progress = route.project(me, progress);
        const double remaining = route.length() - progress;
        P2 carrot = route.at(progress + LOOKAHEAD);
        P2 d; d.x = carrot.x - me.x; d.y = carrot.y - me.y;
        double dn = std::max(1e-6, std::hypot(d.x, d.y));
        // slow down for the end of the route and for sharp corners ahead
        P2 a1 = route.at(progress + 0.5), a2 = route.at(progress + 3.0), a0 = route.at(progress);
        double h1 = std::atan2(a1.y - a0.y, a1.x - a0.x), h2 = std::atan2(a2.y - a1.y, a2.x - a1.x);
        double turn = std::fabs(wrapPi(h2 - h1));
        double vmax = CRUISE_SPEED * (1.0 - 0.45 * std::min(1.0, turn / 0.9));
        double v = std::min(vmax, std::sqrt(2.0 * BRAKE_ACC * std::max(0.0, remaining - 0.15)) + 0.05);
        if (remaining < 0.25) { d.x = route.pts.back().x - me.x; d.y = route.pts.back().y - me.y; v = 0; }
        // reactive layer on top of the planned route: the depth sensor checks the corridor ahead
        const double avoidK = threatDist < AVOID_DIST ? clampd((AVOID_DIST - threatDist) / (AVOID_DIST - 1.0), 0.0, 1.0) : 0.0;
        v *= 1.0 - 0.6 * avoidK;
        if (avoidK > 0 && !avoidingNow) std::printf("t=%.1f s  Obstacle %.1f m ahead in the corridor: steering around it.\n", now, threatDist), std::fflush(stdout);
        avoidingNow = avoidK > 0;
        if (avoidingNow) avoidTime += dt;
        minCorridor = std::min(minCorridor, threatDist);
        P2 vdes; vdes.x = v * d.x / dn; vdes.y = v * d.y / dn;
        accW.x = KV * (vdes.x - vel.x) + DRAG * vdes.x;
        accW.y = KV * (vdes.y - vel.y) + DRAG * vdes.y;
        if (avoidK > 0) {  // push sideways, away from where the obstacle is
          const double side = (threatLat >= 0 ? -1.0 : 1.0) * AVOID_ACC * avoidK;
          accW.x += -std::sin(yaw) * side;
          accW.y += std::cos(yaw) * side;
        }
        if (v > 0.4) yawRef = std::atan2(d.y, d.x);  // nose along the route
        if (remaining < 0.35 && speed < 0.35) {
          state = APPROACH;
          hold = route.pts.back();
          integ = P2();
          searchStart = now;
          std::cout << "Arrived at the GPS waypoint. Switching to vision." << std::endl;
          std::cout << "Depth sensor: closest object in the corridor " << minCorridor << " m, avoidance active "
                    << avoidTime << " s." << std::endl;
        }
        break;
      }

      case APPROACH:
        desiredH = std::max(HOVER_H, desiredH - DESCENT_FAST * dt);
        goHold(hold, true);
        if (std::fabs(hAG - HOVER_H) < 0.1) {
          if (confirmed && padKnown) {
            state = ALIGN; integ = P2();
            std::cout << "Target Found! Aligning." << std::endl;
          } else {
            state = SEARCH; hold = me;
            std::cout << "Searching for the red pad..." << std::endl;
          }
        }
        break;

      case SEARCH:
        desiredH = HOVER_H;
        goHold(hold, false);
        yawHold = false;
        yawCmd = SEARCH_YAW;
        if (confirmed && padKnown) {
          state = ALIGN;
          integ = P2();
          yawRef = yaw;
          std::cout << "Target Found! Aligning." << std::endl;
        }
        break;

      case ALIGN:  // keeps the current height (1.5 m from SEARCH, lower when resuming after ABORT)
        if (visible && padKnown) goHold(pad, true);
        else goHold(me, false);
        if (lostFor > ABORT_AFTER_S) {
          startAbort();
        } else if (padKnown && std::hypot(pad.x - me.x, pad.y - me.y) < ALIGN_TOL_M && speed < 0.2) {
          state = DESCEND;
          desiredH = hAG;
          errF = std::hypot(pad.x - me.x, pad.y - me.y);
          std::cout << "Aligned. Descending through the funnel." << std::endl;
        }
        break;

      case DESCEND: {
        P2 target = pad;
        if (mode == MODE_BASELINE) {  // open loop: GPS estimate only, no gate, no vision
          target.x = estX; target.y = estY;
          goHold(target, true);
          double rate = hc > 0.6 ? DESCENT_FAST : DESCENT_SLOW;
          desiredH = std::max(-0.3, std::min(desiredH, hAG + 0.3) - rate * dt);
        } else {
          goHold(target, true);
          // Gate on a smoothed error so gusts that swing the drone around the pad don't
          // stall the descent; the instantaneous error only has to stay inside 2x the gate.
          double err = std::hypot(pad.x - me.x, pad.y - me.y);
          errF += (err - errF) * std::min(1.0, dt / 0.8);
          double gate = 0.05 + 0.07 * clampd((hc - 0.3) / 1.2, 0.0, 1.0);  // 12 cm -> 5 cm
          bool final = hc < FINAL_HEIGHT;
          double rate = hc > 0.6 ? DESCENT_FAST : (final ? DESCENT_FINAL : DESCENT_SLOW);
          if (final || (visible && errF <= gate && err <= 2.0 * gate && speed < 0.3))
            desiredH = std::max(-0.3, std::min(desiredH, hAG + 0.3) - rate * dt);
          if (lostFor > ABORT_AFTER_S && !final) startAbort();
        }
        // touchdown: on the ground, or no longer going down while within a few cm of it
        if (hAG < 0.05 && sv[2] > -0.03) {
          if (contactSince < 0) contactSince = now;
        } else {
          contactSince = -1;
        }
        if (state == DESCEND && (hAG <= 0.012 || (contactSince >= 0 && now - contactSince > 0.25))) {
          state = LANDED;
          landedAt = now;
          std::cout << (mode == MODE_MISSION ? "Package delivered! Landed on the pad." : "Successful Landing!")
                    << std::endl;
        }
        break;
      }

      case ABORT:
        goHold(hold, false);
        if (confirmed) {
          state = ALIGN; integ = P2();
          std::cout << "Pad re-acquired. Resuming." << std::endl;
        } else if (now - abortStart > ABORT_TIMEOUT_S) {
          state = EMERGENCY;
          hold = me;
          std::cout << "Pad not recovered. Landing in place." << std::endl;
        }
        break;

      case NAVIGATE: {  // baseline: fly to the GPS estimate at hover height
        desiredH = HOVER_H;
        P2 target; target.x = estX; target.y = estY;
        goHold(target, true);
        if (std::hypot(estX - me.x, estY - me.y) < 0.3 && speed < 0.2) {
          if (navArrived < 0) navArrived = now;
          if (now - navArrived > 1.0) {
            state = DESCEND;
            desiredH = hAG;
            acqAbs = now;
            std::cout << "At GPS position. Descending blind." << std::endl;
          }
        } else {
          navArrived = -1;
        }
        break;
      }

      case EMERGENCY:
        goHold(hold, false);
        desiredH = std::max(-0.3, std::min(desiredH, hAG + 0.3) - EMERGENCY_RATE * dt);
        if (hAG < 0.05 && sv[2] > -0.03) {
          if (contactSince < 0) contactSince = now;
        } else {
          contactSince = -1;
        }
        if (hAG <= 0.012 || (contactSince >= 0 && now - contactSince > 0.25)) {
          state = LANDED;
          landedAt = now;
          std::cout << "Emergency Landing was a success!" << std::endl;
        }
        break;

      case LANDED:
        break;
    }

    // ---- yaw ----------------------------------------------------------------------------
    if (yawHold && state != SETTLE && state != LANDED)
      yawCmd = clampd(K_YAW * wrapPi(yawRef - yaw), -YAW_LIMIT, YAW_LIMIT);

    // ---- mixer --------------------------------------------------------------------------
    Cmd cmd;
    if (state == SETTLE) {
      for (Motor *m : motors) m->setVelocity(1.0);
    } else if (state == LANDED) {
      double k = std::max(0.0, 1.0 - (now - landedAt) / MOTOR_RAMP_S);
      fl->setVelocity(lastSpeeds[0] * k);
      fr->setVelocity(-lastSpeeds[1] * k);
      rl->setVelocity(-lastSpeeds[2] * k);
      rr->setVelocity(lastSpeeds[3] * k);
    } else {
      double aF = accW.x * std::cos(yaw) + accW.y * std::sin(yaw);
      double aR = accW.x * std::sin(yaw) - accW.y * std::cos(yaw);
      cmd = accelToCmd(aF, aR);
      const double ez = clampd(groundZ + desiredH - pos[2], -1.0, 1.0);
      if (hAG > 0.03) altInteg = clampd(altInteg + ALT_KI * ez * dt, -ALT_I_LIMIT, ALT_I_LIMIT);
      const double vertical = clampd(ALT_KP * ez - ALT_KD * sv[2] + altInteg, -ALT_LIMIT, ALT_LIMIT);
      {  // slew-limit the tilt commands: sudden jumps excite a wobble that can flip the drone
        static double pr = 0.0, pp = 0.0;
        const double step = CMD_SLEW * dt;
        pr += clampd(cmd.roll - pr, -step, step);
        pp += clampd(cmd.pitch - pp, -step, step);
        cmd.roll = pr; cmd.pitch = pp;
      }
      double rollInput = ROLL_P * clampd(roll, -1.0, 1.0) + gy[0] + cmd.roll;
      double pitchInput = PITCH_P * clampd(pitch, -1.0, 1.0) + gy[1] + cmd.pitch;
      double yawInput = yawCmd;
      lastSpeeds[0] = VERTICAL_THRUST + vertical - rollInput + pitchInput - yawInput;
      lastSpeeds[1] = VERTICAL_THRUST + vertical + rollInput + pitchInput + yawInput;
      lastSpeeds[2] = VERTICAL_THRUST + vertical - rollInput - pitchInput + yawInput;
      lastSpeeds[3] = VERTICAL_THRUST + vertical + rollInput - pitchInput - yawInput;
      fl->setVelocity(lastSpeeds[0]);
      fr->setVelocity(-lastSpeeds[1]);
      rl->setVelocity(-lastSpeeds[2]);
      rr->setVelocity(lastSpeeds[3]);
    }

    if (trace.is_open() && (int)std::lround(now / dt) % 4 == 0) {
      trace << now << "," << state << "," << pos[0] << "," << pos[1] << "," << pos[2] << "," << roll << ","
            << pitch << "," << yaw << "," << sv[0] << "," << sv[1] << "," << sv[2] << "," << pad.x << ","
            << pad.y << "," << (visible ? 1 : 0) << "," << redCount << "," << cmd.pitch << "," << cmd.roll
            << "," << yawCmd << "," << (self ? self->getPosition()[2] : 0.0) << "," << camPos[0] << "," << camPos[1] << "," << camPos[2] << "," << camTgt[0] << "," << camTgt[1] << "," << camTgt[2] << "\n";
    }

    // ---- cinematic camera -----------------------------------------------------------------
    if (now - lastTrail >= 0.05) {
      trail.push_back({now, me});
      lastTrail = now;
      while (trail.size() > 300) trail.pop_front();
    }
    if (cinematic) {
      double want[3], wantTgt[3];
      double pz = pos[2];
      bool chase = mode == MODE_MISSION && (state == CRUISE || (state == TAKEOFF && hAG > 0.8));
      if (mode == MODE_MISSION && (state == SETTLE || (state == TAKEOFF && hAG <= 0.8))) {
        // intro: low wide shot at the depot
        want[0] = me.x - 4.6; want[1] = me.y - 3.4; want[2] = groundZ + 1.2;
        wantTgt[0] = me.x + 2.5; wantTgt[1] = me.y + 0.8; wantTgt[2] = pz + 0.5;
        followInit = false;
      } else if (chase) {
        followInit = false;
        // follow from behind along the route already flown (always clear of the trees)
        P2 back = me;
        for (auto it = trail.rbegin(); it != trail.rend(); ++it)
          if (std::hypot(it->second.x - me.x, it->second.y - me.y) >= 3.2) { back = it->second; break; }
        if (back.x == me.x && back.y == me.y) { back.x = me.x - 3.2 * std::cos(yaw); back.y = me.y - 3.2 * std::sin(yaw); }
        want[0] = back.x; want[1] = back.y; want[2] = pz + 0.65;
        wantTgt[0] = me.x + 1.2 * vel.x; wantTgt[1] = me.y + 1.2 * vel.y; wantTgt[2] = pz - 0.1;
      } else {
        // follow the drone: a little behind and above it, slowly drifting around so its
        // movement over the ground (and the pad below it) stays easy to read
        if (!camInit || followInit == false) {
          followAngle = std::atan2(camInit ? camPos[1] - me.y : -std::sin(yaw),
                                   camInit ? camPos[0] - me.x : -std::cos(yaw));
          followInit = true;
        }
        followAngle += 0.05 * dt;
        double h = clampd(hAG, 0.0, 2.0);
        double rad = 2.6 + 0.4 * h;
        want[0] = me.x + rad * std::cos(followAngle);
        want[1] = me.y + rad * std::sin(followAngle);
        want[2] = std::max(groundZ + 1.0, pz + 1.1);
        wantTgt[0] = me.x; wantTgt[1] = me.y; wantTgt[2] = pz - 0.35;
      }
      if (!camInit) {
        for (int i = 0; i < 3; i++) { camPos[i] = want[i]; camTgt[i] = wantTgt[i]; }
        camInit = true;
      }
      double kp = std::min(1.0, dt * 2.5), kt = std::min(1.0, dt * 5.0);
      for (int i = 0; i < 3; i++) {
        camPos[i] += kp * (want[i] - camPos[i]);
        camTgt[i] += kt * (wantTgt[i] - camTgt[i]);
      }
      double rot[4];
      lookAt(camPos, camTgt, rot);
      view->getField("position")->setSFVec3f(camPos);
      view->getField("orientation")->setSFRotation(rot);
    }

    if (snapDir && now >= nextSnap) {
      char sn[512];
      std::snprintf(sn, sizeof sn, "%s/snap_%03d_%06.2f.jpg", snapDir, trial.id, now);
      robot->exportImage(sn, 85);
      nextSnap = now + 0.5;
    }

    // ---- on-screen labels -------------------------------------------------------------------
    {
      char buf[160];
      double errCm = 0.0;
      if (self && targetNode) {
        const double *p = self->getPosition();
        errCm = 100.0 * std::hypot(p[0] - tx, p[1] - ty);
      }
      auto label = [&](int id, const std::string &text, double y, double size, int color) {
        robot->setLabel(id, text, 0.0215, y + 0.0035, size, 0x000000, 0.45, "Arial");  // drop shadow
        robot->setLabel(id + 3, text, 0.02, y, size, color, 0.0, "Arial");
      };
      label(0, stateText(state, hc, mode), 0.02, 0.07,
            state == ABORT || state == EMERGENCY ? 0xFF5050 : 0xFFFFFF);
      if (mode == MODE_MISSION && (state == CRUISE || state == TAKEOFF || state == SETTLE))
        std::snprintf(buf, sizeof buf, "Height %.1f m   Speed %.1f m/s   To go %.0f m   t = %.1f s",
                      std::max(0.0, hAG), speed, route.length() - progress, now);
      else
        std::snprintf(buf, sizeof buf, "Height %.2f m   Pad error %.0f cm   t = %.1f s", std::max(0.0, hAG),
                      errCm, now);
      label(1, buf, 0.09, 0.05, 0xF2F2F2);
      if (mode == MODE_MISSION)
        std::snprintf(buf, sizeof buf, "DELIVERY MISSION   route %.0f m around %d trees   then vision landing",
                      route.length(), (int)obstacles.size());
      else if (trial.active)
        std::snprintf(buf, sizeof buf, "Trial %d/%d  %s%s%s%s", trial.index + 1, trial.total,
                      mode == MODE_BASELINE ? "OPEN LOOP (GPS only)" : "VISION", trial.wind ? "  + WIND" : "",
                      trial.dim ? "  + DIM LIGHT" : "", trial.forcedLost ? "  + PAD COVERED TEST" : "");
      else
        buf[0] = 0;
      label(2, buf, 0.14, 0.05, 0x9AD8FF);
    }

    // ---- finish -------------------------------------------------------------------------------
    const double timeout = mode == MODE_MISSION ? MISSION_TIMEOUT_S : TRIAL_TIMEOUT_S;
    bool timedOut = now > timeout && state != LANDED;
    if (timedOut) std::cout << "Trial timed out." << std::endl;
    bool finished = (state == LANDED && now - landedAt >= MEASURE_AFTER_S) || timedOut;

    if (finished) {
      for (Motor *m : motors) m->setVelocity(0.0);
      if (trial.active) {
        const double *p = self->getPosition();
        double errCm = timedOut ? 999.0 : 100.0 * std::hypot(p[0] - tx, p[1] - ty);
        if (crash) errCm = 999.0;
        double acq = mode == MODE_BASELINE ? 0.0 : (acqAt >= 0 ? acqAt : 99.0);
        double landing = (acqAbs >= 0 && landedAt >= 0) ? landedAt - acqAbs : 99.0;
        appendResult(resultFile, trial, errCm, acq, landing, crash, abortTime);
        std::cout << "RESULT trial " << trial.id << ": error " << errCm << " cm, acquisition " << acq
                  << " s, landing " << landing << " s, crash " << crash << std::endl;
        if (trace.is_open()) trace.close();
        if (recording) {
          for (int i = 0; i < (int)(1.0 / dt); i++) robot->step(timeStep);  // 1 s of the result on screen
          robot->movieStopRecording();
          while (!robot->movieIsReady()) robot->step(timeStep);
        }
        // Reload the world for the next trial: Webots terminates this controller and starts a fresh
        // one. (simulationReset() does not restart controllers, so the old one kept running and
        // sometimes fought the new one.)
        robot->worldReload();
        while (robot->step(timeStep) != -1) {}
        delete robot;
        return 0;
      }
      // free run: stay landed, keep the camera and labels as they are
      std::cout << (mode == MODE_MISSION ? "Delivery complete. Press Reset (or Ctrl+Shift+T) to fly it again."
                                         : "Done. Press Reset to fly again.")
                << std::endl;
      (void)routeMarkers;
      const double *fp = gps->getValues();
      const double fx = fp[0], fy = fp[1];  // where the drone ended up
      orbitAngle = std::atan2(camPos[1] - fy, camPos[0] - fx);
      while (robot->step(timeStep) != -1) {
        pace();
        if (cinematic) {
          orbitAngle += 0.07 * dt;
          double want[3] = {fx + 2.8 * std::cos(orbitAngle), fy + 2.8 * std::sin(orbitAngle), groundZ + 1.3};
          double tgt[3] = {fx, fy, groundZ + 0.05};
          for (int i = 0; i < 3; i++) camPos[i] += std::min(1.0, dt * 1.2) * (want[i] - camPos[i]);
          for (int i = 0; i < 3; i++) camTgt[i] += std::min(1.0, dt * 4.0) * (tgt[i] - camTgt[i]);
          double rot[4];
          lookAt(camPos, camTgt, rot);
          view->getField("position")->setSFVec3f(camPos);
          view->getField("orientation")->setSFRotation(rot);
        }
      }
      delete robot;
      return 0;
    }
  }

  delete robot;
  return 0;
}
