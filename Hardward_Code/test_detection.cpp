#include "camera.hpp"
#include "target_detection.hpp"
#include <opencv2/opencv.hpp>
#include <iostream>

int main() {

    std::cout << "TEST PROGRAM STARTED!\n";

    Camera camera;

    std::cout << "Camera object created.\n";

    if (!camera.startVideo("Videos/test_video.mp4")) {
        std::cerr << "Could not open video.\n";
        return 1;
    }

    std::cout << "VIDEO OPENED SUCCESSFULLY!\n";

    cv::Mat frame;

    while (camera.read(frame)) {

        std::cout << "FRAME RECEIVED!\n";

        TargetInfo target = detectRedTarget(frame);

        if (target.detected) {
            std::cout << "RED TARGET DETECTED!\n";
        }

        cv::imshow("Red Target Detection Test", frame);

        if (cv::waitKey(30) == 'q') {
            break;
        }
    }

    std::cout << "VIDEO LOOP ENDED.\n";

    camera.stop();
    cv::destroyAllWindows();

    return 0;
}