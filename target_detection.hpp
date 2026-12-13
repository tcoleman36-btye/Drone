#ifndef TARGET_DETECTION_HPP
#define TARGET_DETECTION_HPP

#include <opencv2/opencv.hpp>

//Store information about the detected Target
struct TargetInfo {
    bool detected = false;

    int centerX = 0;
    int centerY = 0;

    double coverage = 0.0;

    int redPixelCount = 0;
};

TargetInfo detectRedTarget(const cv::Mat& frame);

#endif 
