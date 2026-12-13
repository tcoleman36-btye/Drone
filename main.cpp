
// Original code it's base on: drone_test2.cpp
//date: December 12, 2026
//purpose: To make it so that we can test the code with a real drone.


#include "camera.hpp"
#include "target_detection.hpp"
#include "state_machine.hpp"
#include "sensor_manager.hpp"
#include "flight_controller.hpp"
// Flight controller is a placeholder until we build the physical drone.

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <atomic>
#include <csignal>
#include <chrono>
#include <iostream>
#include <thread>
#include <cmath>

// Shutdown control
static std::atomic<bool> running(true);

void handleSignal(int) {
    running = false;
}

// Autonomous the detection settings.
const int ALIGN_TOLERANCE = 15;
const int REQUIRED_DETECTION_FRAMES = 5;
const double CLOSE_TARGET_COVERAGE = 0.15;
const int CAMERA_FAILURE_LIMIT = 10;
const double FULL_ROTATION = 6.283185307179586;

int main() {

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    std::cout << "==============================\n";
    std::cout << "Real-Time Red Target Detection\n";
    std::cout << "Raspberry Pi Zero 2 W\n";
    std::cout << "Team Icarus\n";
    std::cout << "==============================\n";

    // Camera, sensors and flight controller
    Camera camera;
    SensorManager sensors;
    FlightController flightController;

    // Target detection variables
    int detectionFrames = 0;
    int cameraFailureCount = 0;
    bool targetDetected = false;

    // Starts the Raspberry Pi camera.
    std::cout << "Starting Camera...\n";

    if (!camera.start()) {
        std::cerr << "ERROR: Camera failed to start.\n";
        return 1;
    }

    std::cout << "Camera started successfully!\n";
    std::cout << "Real-time detection active.\n";
    std::cout << "Press Q to quit.\n";

    // Main camera loop
    while (running) {

        cv::Mat frame;

        // Captures camera image.
        bool frameAvailable = camera.read(frame);

        if (!frameAvailable) {

            cameraFailureCount++;

            std::cerr << "Camera frame unavailable: "
                      << cameraFailureCount << "/"
                      << CAMERA_FAILURE_LIMIT << "\n";

            detectionFrames = 0;
            targetDetected = false;

            if (cameraFailureCount >= CAMERA_FAILURE_LIMIT) {
                std::cerr << "Camera failure limit reached.\n";
                break;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(100)
            );

            continue;
        }

        cameraFailureCount = 0;

        // Detect red targets.
        TargetInfo target = detectRedTarget(frame);

        // Confirms detection over multiple consecutive frames.
        if (target.detected) {
            detectionFrames++;
        }
        else {
            detectionFrames = 0;
        }

        bool previousDetection = targetDetected;

        targetDetected =
            detectionFrames >= REQUIRED_DETECTION_FRAMES;

        // Draw a circle around the detected target's center.
        if (target.detected) {

            cv::circle(
                frame,
                cv::Point(target.centerX, target.centerY),
                8,
                cv::Scalar(0, 255, 0),
                -1
            );
        }

        // Display detection status.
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

            if (!previousDetection) {

                std::cout << "Red Target Detected!\n";

                std::cout << "Center X: "
                          << target.centerX << "\n";

                std::cout << "Center Y: "
                          << target.centerY << "\n";

                std::cout << "Red Pixels: "
                          << target.redPixelCount << "\n";

                std::cout << "Coverage: "
                          << target.coverage << "\n";
            }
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

            if (previousDetection) {
                std::cout << "Lost Target!\n";
            }
        }

        // Display target information.
        if (target.detected) {

            std::string centerText = "Center: (" + std::to_string(target.centerX) + ", " + std::to_string(target.centerY) + ")";

            cv::putText(
                frame,
                centerText,
                cv::Point(20, 70),
                cv::FONT_HERSHEY_SIMPLEX,
                0.6,
                cv::Scalar(255, 255, 255),
                2
            );

            std::string coverageText = "Coverage: " + std::to_string(target.coverage);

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

        //SInce the drone is going to be moving to the target, this will make the detection appear in real time.
        cv::imshow("Real-Time Red Detection", frame);

        // this will Check keyboard input once per frame.
        int key = cv::waitKey(1);

        if (key == 'q' || key == 'Q') {
            running = false;
            break;
        }
    }

    // Camera cleanup.
    camera.stop();

    cv::destroyAllWindows();

    std::cout << "Real-time detection stopped.\n";

    return 0;
}
