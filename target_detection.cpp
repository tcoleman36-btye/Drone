#include "target_detection.hpp"
#include <iostream>

//this reduces false detections from noise.
const int MIN_RED_PIXELS = 100;

//This looks for a red target, once it spots it, the system will calculate the center so the drone can move twoards it 
TargetInfo detectRedTarget(const cv::Mat& frame) {

    TargetInfo target;

    //Check if the image is valid.
    if (frame.empty()) {
        std::cerr << "Error: empty camera frame.\n";
        return target;
    }

    if (frame.channels() != 3) {
        std::cerr << "Error: Expected a 3-channel color image.\n";
        return target;
    }

    // split image color channel
    std::vector<cv::Mat> channels;
    cv::split(frame, channels);

    cv::Mat blue = channels[0];
    cv::Mat green = channels[1];
    cv::Mat red = channels[2];

    //this will allow us to compare red against the other colors
    cv::Mat redFloat;
    cv::Mat greenFloat;
    cv::Mat blueFloat;

    red.convertTo(redFloat, CV_32F);
    green.convertTo(greenFloat, CV_32F);
    blue.convertTo(blueFloat, CV_32F);

    //red detection condition
    cv::Mat redThreshold;
    cv::Mat greenThreshold;
    cv::Mat blueThreshold;

    cv::compare(red, 100, redThreshold, cv::CMP_GT);

    cv::compare(
        redFloat,
        greenFloat * 1.5,
        greenThreshold,
        cv::CMP_GT
    );

    cv::compare(
        redFloat,
        blueFloat * 1.5,
        blueThreshold,
        cv::CMP_GT
    );

    //combine all thre detection conditions

    cv::Mat redMask;
    cv::bitwise_and(
        redThreshold,
        greenThreshold,
        redMask
    );

    cv::bitwise_and(
        redMask,
        blueThreshold,
        redMask
    );

    // count detected red pixels
    target.redPixelCount = cv::countNonZero(redMask);

    // Calculate image coverage
    int totalPixels = frame.rows * frame.cols;

    if (totalPixels <= 0) {
         std::cerr << "Error: invalid image dimensions.\n";
          return target;
    }

    target.coverage = static_cast<double>(target.redPixelCount) /totalPixels;

    //checks whether there is enough red being detected
    if (target.redPixelCount < MIN_RED_PIXELS) {
        return target;
    }

    //calculates the center of the detected area
    cv::Moments moments = cv::moments(redMask, true);

    if (moments.m00 == 0) {
        return target;
    }

    target.centerX = static_cast<int>(moments.m10 / moments.m00);

    target.centerY = static_cast<int>(moments.m01 / moments.m00);

    target.detected = true; 

    return target;
}