// Original code it's base on: drone_test2.cpp
//date: December 12, 2026
//purpose: To make it so that we can test the code with a real drone.

#include "camera.hpp"
#include "target_detection.hpp"
#include "state_machine.hpp"
#include "sensor_manager.hpp"
#include "flight_controller.hpp"

#include <opencv2/core.hpp>
#include <atomic>
#include <csignal>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>

// Shutdown control
static std::atomic<bool> running(true);

void handleSignal(int signal) {
    running = false;
}

// Autonomous detection settings.
constexpr int ALIGN_TOLERANCE = 15;
constexpr int REQUIRED_DETECTION_FRAMES = 5;
constexpr double CLOSE_TARGET_COVERAGE = 0.15;
constexpr int CAMERA_FAILURE_LIMIT = 10;

int main() {

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "==============================\n";
    std::cout << "Autonomous Drone Controller\n";
    std::cout << "Raspberry Pi Zero 2 W\n";
    std::cout << "Team Icarus\n";
    std::cout << "==============================\n";

    // Camera and target detection.
    Camera camera;
    TargetDetection detector;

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

    // Main loop
    while (running) {

        cv::Mat frame;

        // Captures camera image.
        if (!camera.read(frame)) {

            cameraFailureCount++;

            std::cerr << "Camera frame unavailable: "
                      << cameraFailureCount << "/"
                      << CAMERA_FAILURE_LIMIT << "\n";

            if (cameraFailureCount >= CAMERA_FAILURE_LIMIT) {

                std::cerr << "Camera failure limit reached.\n";
                
                //Emergency is our fail safe incase things go off the railsa.
                droneState = RobotState::EMERGENCY;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(100)
            );

            if (droneState != RobotState::EMERGENCY)
                continue;
        }
        else {

            cameraFailureCount = 0;

            // Detect red targets. (IMPORTANT)
            TargetInfo target = detector.detect(frame);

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

            // Calculates the target's position.
            int width = frame.cols;
            int centerX = target.centerX;

            int targetErrorX = centerX - (width / 2);

            // Autonomous state machine.
            switch (droneState) {

                // TAKEOFF
                case RobotState::TAKEOFF:

                    // Requires verified flight-controller altitude telemetry and takeoff control.
                    std::cout << "TAKEOFF: Waiting for flight-controller integration.\n";

                    break;

                // ROTATE
                case RobotState::ROTATE:

                    // Requires verified yaw telemetry and flight-controller rotation commands.
                    std::cout << "ROTATE: Waiting for flight-controller integration.\n";

                    break;

                // SEARCH
                case RobotState::SEARCH:

                    if (targetDetected) {

                        droneState = RobotState::TARGET_FOUND;

                        std::cout << "Target Found! Stopping search.\n";
                    }
                    else {

                        std::cout << "Searching for red target...\n";
                    }

                    break;

                // TARGET FOUND
                case RobotState::TARGET_FOUND:

                    std::cout << "Preparing to align with target.\n";

                    droneState = RobotState::ALIGN;

                    break;

                // ALIGN
                case RobotState::ALIGN:

                    if (!targetDetected) {

                        droneState = RobotState::SEARCH;

                        std::cout << "Target lost. Searching again.\n";

                        break;
                    }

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

                // APPROACH
                case RobotState::APPROACH:

                    if (!targetDetected) {

                        droneState = RobotState::SEARCH;

                        std::cout << "Target lost during approach.\n";

                        break;
                    }

                    {

                        // Calculates target coverage.
                        double targetCoverage = target.coverage;

                        // Checks target alignment.
                        bool targetCentered =
                            std::abs(targetErrorX) <= ALIGN_TOLERANCE * 2;

                        // Check the target's size, once it's close enought it will slowly land.
                        bool closeEnough =
                            targetCoverage >= CLOSE_TARGET_COVERAGE;

                        if (closeEnough && targetCentered) {

                            droneState = RobotState::DESCEND;

                            std::cout << "Target is close and centered!\n";

                            std::cout << "Landing sequence requested.\n";
                        }
                        else {

                            std::cout << "Approach conditions not yet met.\n";
                        }
                    }

                    break;

                // DESCEND
                case RobotState::DESCEND:

                    // Original Webots descent logic must be adapted to verified flight-controller telemetry and landing commands.
                    std::cout << "DESCEND: Waiting for landing interface.\n";

                    break;

                // LANDED
                case RobotState::LANDED:

                    std::cout << "Drone landed.\n";

                    running = false;

                    break;

                // EMERGENCY
                case RobotState::EMERGENCY:

                    std::cerr << "EMERGENCY STATE ACTIVATED!\n";

                    // This only stops the companion program. It does NOT perform an emergency landing.
                    running = false;

                    break;
            }
        }

        // Display the state changes.
        static RobotState previousState = RobotState::TAKEOFF;

        if (droneState != previousState) {

            std::cout << "State changed: "
                      << stateName(droneState)
                      << "\n";

            previousState = droneState;
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(50)
        );
    }

    // Camera cleanup.
    camera.stop();

    std::cout << "Autonomous program stopped.\n";

    return 0;
}
