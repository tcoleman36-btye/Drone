#include "camera.hpp"
#include <iostream>

//constructor
Camera::Camera() {
    cameraRunning = false;
}

//opens the camera
bool Camera::start(int cameraIndex) {

    capture.release();
    cameraRunning = false;

    capture.open(cameraIndex);

    if (!capture.isOpened()) {
        std::cerr << "Error: unable to open the camera.\n";
        return false;
    }

    cameraRunning = true;
    std::cout << "Camera started!\n";
    return true;
}

//open video file for testing
bool Camera::startVideo(const std::string& videoPath) {
    capture.release();
    cameraRunning = false;
    capture.open(videoPath);

    if (!capture.isOpened()) {
        std::cerr << "Error: unable to open video file.\n";
        return false;
    }

    cameraRunning = true;
    std::cout << "Video file opening was successful.\n";
    return true;

}

// next frame
bool Camera::read(cv::Mat& frame) {
    if (!cameraRunning || !capture.isOpened()) {
        return false;
    }

    if (!capture.read(frame) || frame.empty()) {
        return false;
    }

    return true;
}

//checks if the camera is open
bool Camera::isOpened() const {
    return cameraRunning && capture.isOpened();
}

// this releases the camera
void Camera::stop() {
    if (capture.isOpened()) {
        capture.release();
    }

    cameraRunning = false;

    std::cout << "Camera stopped.\n";
}

// destructor
Camera::~Camera() {
    stop();
}