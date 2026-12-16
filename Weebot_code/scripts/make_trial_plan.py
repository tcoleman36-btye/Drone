"""Write the trial plans the controller reads.

  py -3.12 scripts\\make_trial_plan.py

Creates in logs\\:
  trial_plan.csv           10 trials, no recording (batch run)
  trial_plan_showcase.csv  4 landing trials + the delivery mission, record=1 (run in the Webots window to film)

Columns: trial,controller,start_dx,start_dy,start_yaw,wind,dim_light,forced_lost_pad,record
start_dx/dy = where the drone starts relative to the pad centre (metres).
controller = vision | baseline | mission (mission ignores the start columns and takes off from the depot).
"""
import csv, math, os, random

random.seed(2026)
HEADER = "trial,controller,start_dx,start_dy,start_yaw,wind,dim_light,forced_lost_pad,record".split(",")


def start(radius):
    """Random start pose on a circle of `radius` m around the pad: (dx, dy, yaw), rounded to mm/mrad."""
    a = random.uniform(0, 2 * math.pi)
    return round(radius * math.cos(a), 3), round(radius * math.sin(a), 3), round(random.uniform(-math.pi, math.pi), 3)


rows = []
n = 0


def add(ctrl, radius, wind=0, dim=0, lost=0, rec=0):
    """Append one trial row. Flags are 0/1; `rec` asks the controller to film the trial."""
    global n
    n += 1
    dx, dy, yaw = start(radius)
    rows.append([n, ctrl, dx, dy, yaw, wind, dim, lost, rec])


# 10 trials in total (kept short on purpose)
for _ in range(2): add("vision", 1.0)                         # MVP set: 1 m offset
for _ in range(3): add("vision", random.uniform(1.0, 2.0))    # final set: 1-2 m
for _ in range(2): add("baseline", random.uniform(1.0, 2.0))  # open-loop GPS-only descent
for _ in range(2): add("vision", random.uniform(1.0, 2.0), wind=1, dim=1)  # robustness
for _ in range(1): add("vision", random.uniform(1.0, 2.0), lost=1)         # pad covered

os.makedirs("logs", exist_ok=True)
with open("logs/trial_plan.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(HEADER); w.writerows(rows)

show = []
for i, (ctrl, r, wind, dim, lost) in enumerate([("vision", 1.5, 0, 0, 0), ("baseline", 1.5, 0, 0, 0),
                                                  ("vision", 1.5, 1, 1, 0), ("vision", 1.5, 0, 0, 1)], start=1):
    dx, dy, yaw = start(r)
    show.append([i, ctrl, dx, dy, yaw, wind, dim, lost, 1])
# the delivery mission: depot -> through the tree grove -> vision landing (start is fixed at the depot)
show.append([len(show) + 1, "mission", 0, 0, 0, 0, 0, 0, 1])
with open("logs/trial_plan_showcase.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(HEADER); w.writerows(show)

print(f"wrote logs/trial_plan.csv ({len(rows)} trials) and logs/trial_plan_showcase.csv ({len(show)} trials)")
