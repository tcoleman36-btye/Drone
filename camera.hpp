#ifndef CAMERA_HPP
#define CAMERA_HPP

#include <opencv2/opencv.hpp>
#include <string>

class Camera {
private:
    cv::VideoCapture capture;
    bool cameraRunning;

public:
   //Constructor
   Camera();

   //Opens the default camera
   bool start(int cameraIndex = 0);

   //Opens video file for testing purposes
   bool startVideo(const std::string& videoPath);

   //Captures next frame
   bool read(cv::Mat& frame);

   //open camera check
   bool isOpened() const;

   //releases camera
   void stop();

   //Destructor
   ~Camera();
   
};

#endif