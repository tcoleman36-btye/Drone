
// Original code it's base on: drone_test2.cpp
//date: December 12, 2026
//purpose: To make it so that we can test the code with a real drone.


// Original code it's base on: drone_test2.cpp
//date: December 12, 2026
//purpose: To make it so that we can test the code with a real drone.

#include "camera.hpp"
#include "target_detection.hpp"
#include "state_machine.hpp"
#include "sensor_manager.hpp"
#include "flight_controller.hpp"
//flight controller is a placeholder untill we buide the phsyical drone. 

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <atomic>
#include <csignal>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>
#include <string>

// Shutdown control
static std::atomic<bool> running(true);

void handleSignal(int signal) {
    running = false;
}

// Autonomous detection settings.
const int ALIGN_TOLERANCE = 15;
const int REQUIRED_DETECTION_FRAMES = 5;
const double CLOSE_TARGET_COVERAGE = 0.15;
const int CAMERA_FAILURE_LIMIT = 10;
const double FULL_ROTATION = 6.283185307179586;

int main() {

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "==============================\n";
    std::cout << "Autonomous Drone Controller\n";
    std::cout << "Raspberry Pi Zero 2 W\n";
    std::cout << "Team Icarus\n";
    std::cout << "==============================\n";
    
    // Camera, sensors and flightcontroller
    Camera camera;
    SensorManager sensors;
    FlightController flightController;

    double previousYaw = 0.0;
    double rotationProgress = 0.0;

    // Starts the Raspberry Pi camera.
    std::cout << "Starting Camera...\n";

    if (!camera.start()) {
        std::cerr << "ERROR: Camera failed to start.\n";
        return 1;
    }

    std::cout << "Camera started successfully!\n";

    // This code is base on the orginal Weebot Code I worked on for the simulations
    RobotState droneState = RobotState::TAKEOFF;

     // Target detection
    int detectionFrames = 0;
    int cameraFailureCount = 0;
    bool targetDetected = false;

    static RobotState previousState = RobotState::TAKEOFF;

    //main Loop
    while (running) {

        cv::Mat frame;

        bool frameAvailable = camera.read(frame);

        TargetInfo target;

          // Captures camera image.
        if (!frameAvailable) {

            cameraFailureCount++;

            std::cerr << "Camera frame unavailable: "
                      << cameraFailureCount << "/"
                      << CAMERA_FAILURE_LIMIT << "\n";

            detectionFrames = 0;
            targetDetected = false;

            if (cameraFailureCount >= CAMERA_FAILURE_LIMIT) {

                std::cerr << "Camera failure limit reached.\n";
                
                //Emergency is our fail safe incase things go off the railsa.
                droneState = RobotState::EMERGENCY;

                std::cerr << "EMERGENCY STATE ACTIVATED!\n";
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(100)
            );

        }
        else {

            cameraFailureCount = 0;

             // Detect a red target.
            target = detectRedTarget(frame);

            // Confirms target detection over multiple frames.
            if (target.detected) {
                detectionFrames++;
            }
            else {
                detectionFrames = 0;
            }

            bool previousDetection = targetDetected;

            targetDetected =
                detectionFrames >= REQUIRED_DETECTION_FRAMES;

            if (targetDetected && !previousDetection) {
                std::cout << "Red Target Detected!\n";
            }

            if (!targetDetected && previousDetection) {
                std::cout << "Lost Target!\n";
            }
        }

         // This will allow EMERGENCY to execute when the camera fails
        if (frameAvailable || droneState == RobotState::EMERGENCY) {

            switch (droneState) {

                //Takeoff
                case RobotState::TAKEOFF: {

                    if (!flightController.isConnected()) {
                        std::cerr << "Flight Controller not connected!\n";
                        droneState = RobotState::EMERGENCY;
                        break;
                    }

                    if (!sensors.isAltitudeValid()) {
                        std::cerr << "Altitude telemetry unavailable!\n";
                        droneState = RobotState::EMERGENCY;
                        break;
                    }

                    {
                        SensorData data = sensors.getSensorData();
                        const double TAKEOFF_ALTITUDE = 1.0;

                        if (data.altitude >= TAKEOFF_ALTITUDE) {

                            if (!sensors.isOrientationValid()) {
                                std::cerr << "Yaw telemetry unavailable!\n";
                                droneState = RobotState::EMERGENCY;
                                break;
                            }

                            previousYaw = data.yaw;
                            rotationProgress = 0.0;

                            droneState = RobotState::ROTATE;

                            std::cout << "Takeoff altitude reached!\n";
                            std::cout << "Automatic rotation activated...\n";
                        }
                        else {
                            std::cout << "TAKEOFF: Monitoring climb.\n";
                        }
                    }

                    break;
                }

                //Rotation
                case RobotState::ROTATE: {

                    if (!sensors.isOrientationValid()) {
                        std::cerr << "Yaw telemetry unavailable!\n";
                        droneState = RobotState::EMERGENCY;
                        break;
                    }

                    {
                        SensorData data = sensors.getSensorData();
                        double currentYaw = data.yaw;

                        double yawChange = std::atan2(
                            std::sin(currentYaw - previousYaw),
                            std::cos(currentYaw - previousYaw)
                        );

                        rotationProgress += std::abs(yawChange);
                        previousYaw = currentYaw;

                        if (rotationProgress >= FULL_ROTATION) {

                            droneState = RobotState::SEARCH;

                            std::cout << "Rotation successful!\n";
                            std::cout << "Searching for Red Target...\n";
                        }
                        else {
                            std::cout << "ROTATE: Monitoring rotation progress.\n";
                        }
                    }

                    break;
                }

                //Search
                case RobotState::SEARCH:

                    if (targetDetected) {

                        droneState = RobotState::TARGET_FOUND;

                        std::cout << "Target Found! Stopping search.\n";
                    }
                    else {

                        std::cout << "Searching for red target...\n";
                    }

                    break;
                    
                //Target Found
                case RobotState::TARGET_FOUND:

                    std::cout << "Preparing to align with target.\n";

                    droneState = RobotState::ALIGN;

                    break;

                //Align
                case RobotState::ALIGN: {

                    if (!targetDetected) {

                        droneState = RobotState::SEARCH;

                        std::cout << "Target lost. Searching again.\n";

                        break;
                    }

                    int targetErrorX = target.centerX - (frame.cols / 2);

                    if (std::abs(targetErrorX) <= ALIGN_TOLERANCE) {

                        droneState = RobotState::APPROACH;

                        std::cout << "Target centered!\n";
                    }
                    else if (targetErrorX < 0) {

                        std::cout << "Target is left of center.\n";
                    }
                    else {

                        std::cout << "Target is right of center.\n";
                    }

                    break;
                }

                //apprach
                case RobotState::APPROACH: {

                    if (!targetDetected) {

                        droneState = RobotState::SEARCH;

                        std::cout << "Target lost during approach.\n";

                        break;
                    }

                    {
                        int targetErrorX = target.centerX - (frame.cols / 2);

                        if (target.coverage >= CLOSE_TARGET_COVERAGE &&
                            std::abs(targetErrorX) <= ALIGN_TOLERANCE * 2) {

                            droneState = RobotState::DESCEND;

                            std::cout << "Target is close enough, preparing to descend.\n";
                        }
                        else {
                            std::cout << "APPROACH: Moving Towards the target.\n";

                            if (targetErrorX < 0) {
                                std::cout << "Target is left of center.\n";
                            }
                            else if (targetErrorX > 0) {
                                std::cout << "Target is right of center.\n";
                            }
                            else {
                                std::cout << "Target is centered.\n";
                            }
                        }
                    }

                    break;
                }

                //Descends to target
                case RobotState::DESCEND: {

                    if (!sensors.isAltitudeValid()) {

                        std::cerr << "Altitude telemetry unavailable!\n";

                        droneState = RobotState::EMERGENCY;

                        break;
                    }

                    SensorData data = sensors.getSensorData();

                    std::cout << "DESCEND: Monitoring altitude.\n";

                    std::cout << "Actual Altitude: "
                              << data.altitude << " m\n";

                    break;
                }

                //Lands
                case RobotState::LANDED:

                    std::cout << "Drone landed.\n";

                    running = false;

                    break;

                case RobotState::EMERGENCY: {

                    std::cerr << "EMERGENCY: Flight safety condition triggered!\n";

                    if (!flightController.isConnected()) {
                        std::cerr << "Flight Controller is unavailable!\n";
                        break;
                    }

                    if (!sensors.isAltitudeValid()) {
                        std::cerr << "Altitude telemetry is unavailable!\n";
                        break;
                    }

                    SensorData data = sensors.getSensorData();

                    std::cout << "Emergency landing: Monitoring altitude.\n";
                    std::cout << "Actual Altitude: " << data.altitude << " m\n";

                    break;
                }
            }
        }

        if (droneState != previousState) {

            std::cout << "State changed: "
                      << stateName(droneState)
                      << "\n";

            previousState = droneState;
        }

        //This is the set up for the live camera for the drone
        if (frameAvailable) {

            if (target.detected) {

                cv::circle(
                    frame,
                    cv::Point(target.centerX, target.centerY),
                    8,
                    cv::Scalar(0, 255, 0),
                    -1
                );

                std::string centerText =
                    "Center: (" +
                    std::to_string(target.centerX) +
                    ", " +
                    std::to_string(target.centerY) +
                    ")";

                cv::putText(
                    frame,
                    centerText,
                    cv::Point(20, 70),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.6,
                    cv::Scalar(255, 255, 255),
                    2
                );

                std::string coverageText =
                    "Coverage: " +
                    std::to_string(target.coverage * 100.0) +
                    "%";

                cv::putText(
                    frame,
                    coverageText,
                    cv::Point(20, 100),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.6,
                    cv::Scalar(255, 255, 255),
                    2
                );
            }

            if (targetDetected) {

                cv::putText(
                    frame,
                    "RED TARGET CONFIRMED",
                    cv::Point(20, 35),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.8,
                    cv::Scalar(0, 255, 0),
                    2
                );
            }
            else {

                cv::putText(
                    frame,
                    "Searching for red target...",
                    cv::Point(20, 35),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.8,
                    cv::Scalar(0, 0, 255),
                    2
                );
            }

            std::string stateText =
                "State: " + stateName(droneState);

            cv::putText(
                frame,
                stateText,
                cv::Point(20, 140),
                cv::FONT_HERSHEY_SIMPLEX,
                0.6,
                cv::Scalar(255, 255, 0),
                2
            );

            cv::imshow("Real-Time Red Detection", frame);

            int key = cv::waitKey(1);

            //Use q to turn off the live Camera
            if (key == 'q' || key == 'Q') {
                running = false;
            }

            if (key == ' ' &&
                droneState != RobotState::LANDED &&
                droneState != RobotState::EMERGENCY) {

                droneState = RobotState::EMERGENCY;

                std::cerr << "EMERGENCY STATE ACTIVATED!\n";
            }
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(50)
        );
    }

    camera.stop();

    cv::destroyAllWindows();

    flightController.disconnect();

    std::cout << "Autonomous program stopped.\n";

    return 0;
}
