// File:          drone_test2.cpp
// Date:                   
// Description:
// Author:
// Modifications:

// You may need to add webots include files such as
// <webots/DistanceSensor.hpp>, <webots/Motor.hpp>, etc.
// and/or to add some other includes


#include <webots/Robot.hpp>
#include <webots/Motor.hpp>
#include <webots/GPS.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Keyboard.hpp>
#include <webots/Gyro.hpp>
#include <webots/Camera.hpp>
#include <algorithm>
#include <iostream>
#include <cmath>


using namespace webots;

// Keeps a value within a minimum and maximum range.
double clamp(double value, double low, double high) {
    if (value < low)
        return low;

    if (value > high)
        return high;

    return value;
}

int main(int argc, char **argv) {

    // Create the Robot instance.
    Robot *robot = new Robot();

    // Get simulation time step.
    int timeStep = (int)robot->getBasicTimeStep();

    // Sensors
    GPS *gps = robot->getGPS("gps");
    gps->enable(timeStep);
    
    Keyboard *keyboard = robot->getKeyboard();
    keyboard->enable(timeStep);

    InertialUnit *imu = robot->getInertialUnit("inertial unit");
    imu->enable(timeStep);

    Gyro *gyro = robot->getGyro("gyro");
    gyro->enable(timeStep);

    // Camera
    Camera *camera = robot->getCamera("camera");

    if (camera == nullptr) {
        std::cout << "Camera not found!" << std::endl;
        delete robot;
        return 1;
    }

    camera->enable(timeStep);

    std::cout << "Camera Activated!" << std::endl;

    // Motors
    Motor *frontLeft = robot->getMotor("front left propeller");
    Motor *frontRight = robot->getMotor("front right propeller");
    Motor *rearLeft = robot->getMotor("rear left propeller");
    Motor *rearRight = robot->getMotor("rear right propeller");

    // Velocity control
    frontLeft->setPosition(INFINITY);
    frontRight->setPosition(INFINITY);
    rearLeft->setPosition(INFINITY);
    rearRight->setPosition(INFINITY);

    // Initial motor speeds
    frontLeft->setVelocity(1.0);
    frontRight->setVelocity(-1.0);
    rearLeft->setVelocity(-1.0);
    rearRight->setVelocity(1.0);

    // Flight parameters
    const double verticalThrust = 69.4;
    const double verticalOffset = 0.6;
    const double verticalP = 3.0;

    const double rollP = 50.0;
    const double pitchP = 30.0;

    // Target altitude
    double targetAltitude = 1.0;

    std::cout << "Automatic Drone Flight Started!" << std::endl;

    // Drone states
    const int TAKEOFF = 0;
    const int ROTATE = 1;
    const int SEARCH = 2;
    const int TARGET_FOUND = 3;
    const int ALIGN = 4;
    const int APPROACH = 5;
    const int DESCEND = 6;
    const int LANDED = 7;
    const int EMERGENCY = 8;

    int droneState = TAKEOFF;

    // Target detection
    bool targetDetected = false;

    int detectionFrames = 0;
    const int requiredFrames = 5;

    // Rotation
    double previousYaw = 0.0;
    double rotationProgress = 0.0;

    const double fullRotation = 2.0 * acos(-1.0);

    const double rotationSpeed = 0.6;
    const double searchSpeed = 0.35;

    // Target alignment and approach settings
    const double alignmentGain = 0.003;
    const int alignmentTolerance = 15;

    // Negative pitch moves the drone forward, matching the tested UP keyboard direction.
    const double approachSpeed = -0.5;

    // Landing settings
    const double descentRate = 0.15;
    const double landingHeight = 0.15;

    // Starting threshold: 15% of the camera image. This will need testing and adjustment.
    const double closeTargetPercent = 0.15;

    static double lastAltitudePrint = 0.0;
    static double lastStatusPrint = 0.0;

    // Main loop
    while (robot->step(timeStep) != -1) {

        // GPS
        const double *position = gps->getValues();

        // Orientation
        const double *rpy = imu->getRollPitchYaw();

        // Gyroscope
        const double *rotation = gyro->getValues();

        // Extract sensor values
        double roll = rpy[0];
        double pitch = rpy[1];
        double currentYaw = rpy[2];

        // Track automatic rotation progress
        if (droneState == ROTATE) {

            double yawChange = atan2(
                sin(currentYaw - previousYaw),
                cos(currentYaw - previousYaw)
            );

            rotationProgress += fabs(yawChange);
        }

        previousYaw = currentYaw;

        // GPS altitude axis
        // Preserved from your original controller.
        double altitude = position[2];

        double rollVelocity = rotation[0];
        double pitchVelocity = rotation[1];

        // Automatic control disturbances
        double yawDisturbance = 0.0;
        double pitchDisturbance = 0.0;
        
        //create a fail safe
        int key = keyboard->getKey();
        
        if (key == ' ' && 
            droneState != LANDED &&
            droneState != EMERGENCY) {
            
            droneState = EMERGENCY;
            
            std::cout << "EMERGENCY LANDING ACTIVATED" << std::endl;
        }
            

        // Camera target detection
        const unsigned char *image = camera->getImage();

        int redPixelCount = 0;
        int sumX = 0;
        int sumY = 0;

        int centerX = 0;
        int centerY = 0;

        int width = camera->getWidth();
        int height = camera->getHeight();

        if (image != nullptr) {

            for (int y = 0; y < height; y++) {

                for (int x = 0; x < width; x++) {

                    int red = Camera::imageGetRed(
                        image, width, x, y
                    );

                    int green = Camera::imageGetGreen(
                        image, width, x, y
                    );

                    int blue = Camera::imageGetBlue(
                        image, width, x, y
                    );

                    // Detect strongly red pixels
                    if (red > 150 &&
                        red > green * 1.5 &&
                        red > blue * 1.5) {

                        redPixelCount++;

                        sumX += x;
                        sumY += y;
                    }
                }
            }
        }

        // Calculate target center
        if (redPixelCount > 100) {

            centerX = sumX / redPixelCount;
            centerY = sumY / redPixelCount;
        }

        // Confirm target detection over multiple frames
        if (image != nullptr && redPixelCount > 100) {
            detectionFrames++;
        }
        else {
            detectionFrames = 0;
        }

        bool previousDetection = targetDetected;

        targetDetected = (detectionFrames >= requiredFrames);

        if (targetDetected && !previousDetection) {
            std::cout << "Red Target Detected!" << std::endl;
        }

        if (!targetDetected && previousDetection) {
            std::cout << "Lost Target!" << std::endl;
        }

        // Display target information occasionally
        static double lastTargetPrint = 0.0;

        if (targetDetected &&
            robot->getTime() - lastTargetPrint >= 0.5) {

            std::cout << "Target Center X: "
                      << centerX << std::endl;

            std::cout << "Target Center Y: "
                      << centerY << std::endl;

            lastTargetPrint = robot->getTime();
        }

        // Decision making
        switch (droneState) {

            // TAKEOFF
            case TAKEOFF:

                if (altitude >= 1.0) {

                    droneState = ROTATE;

                    previousYaw = rpy[2];
                    rotationProgress = 0.0;

                    std::cout << "Automatic rotation activated..." << std::endl;
                }

                break;

            // ROTATE
            case ROTATE:

                yawDisturbance = rotationSpeed;

                if (rotationProgress >= fullRotation) {

                    yawDisturbance = 0.0;

                    droneState = SEARCH;

                    std::cout << "Rotation Successful!" << std::endl;

                    std::cout << "Searching for red target..." << std::endl;
                }

                break;

            // SEARCH
            case SEARCH:

                yawDisturbance = searchSpeed;

                if (targetDetected) {

                    yawDisturbance = 0.0;

                    droneState = TARGET_FOUND;

                    std::cout << "Target Found! Stopping rotation..." << std::endl;
                }

                break;

            // TARGET FOUND
            case TARGET_FOUND:

                yawDisturbance = 0.0;

                std::cout << "Preparing to align with the target." << std::endl;

                droneState = ALIGN;

                break;

            // ALIGN
            case ALIGN: {

                pitchDisturbance = 0.0;

                if (!targetDetected) {

                    yawDisturbance = 0.0;
                    pitchDisturbance = 0.0;

                    droneState = SEARCH;

                    std::cout
                        << "Searching for target again..."
                        << std::endl;

                    break;
                }

                // Find target horizontal position
                int targetErrorX = centerX - (width / 2);

                yawDisturbance = clamp(
                    -alignmentGain * targetErrorX,
                    -0.4,
                    0.4
                );

                // Checks whether target is centered
                if (std::abs(targetErrorX) <= alignmentTolerance) {

                    yawDisturbance = 0.0;

                    droneState = APPROACH;

                    std::cout
                        << "Target centered! Moving toward box..."
                        << std::endl;
                }

                break;
            }

            // APPROACH
            case APPROACH:

                if (!targetDetected) {

                    pitchDisturbance = 0.0;
                    yawDisturbance = 0.0;

                    droneState = SEARCH;

                    std::cout << "Target lost during approach. Searching again." << std::endl;

                    break;
                }

                {

                    // Continuously correct horizontal alignment
                    int targetErrorX = centerX - (width / 2);

                    yawDisturbance = clamp(
                        -alignmentGain * targetErrorX,
                        -0.4,
                        0.4
                    );

                    // Calculate target coverage in camera image
                    int totalPixels = width * height;

                    double targetCoverage =
                        (double)redPixelCount / totalPixels;

                    // Check target alignment and size
                    bool targetCentered =
                        std::abs(targetErrorX) <= alignmentTolerance * 2;

                    bool closeEnough =
                        targetCoverage >= closeTargetPercent;

                    if (closeEnough && targetCentered) {

                        pitchDisturbance = 0.0;
                        yawDisturbance = 0.0;

                        droneState = DESCEND;

                        std::cout << "Target is close and centered!" << std::endl;

                        std::cout << "Beginning landing sequence..." << std::endl;
                    }

                    else {

                        // Automatically move forward
                        pitchDisturbance = approachSpeed;

                        // Display approach progress
                        if (robot->getTime() - lastStatusPrint >= 0.5) {

                            std::cout << "APPROACH: Moving toward target."
                                << std::endl;

                            std::cout << "Target coverage: "
                                << targetCoverage * 100.0
                                << "%" << std::endl;

                            lastStatusPrint = robot->getTime();
                        }
                    }
                }

                break;

            // DESCEND
            case DESCEND:

                // Stops horizontal movement
                pitchDisturbance = 0.0;
                yawDisturbance = 0.0;
                

                // Slowly lower the altitude target
                targetAltitude -=
                    descentRate * (timeStep / 1000.0);

                
                targetAltitude = std::max(
                    landingHeight - verticalOffset,
                    targetAltitude
                );

                if (robot->getTime() - lastAltitudePrint >= 0.5) {

                    std::cout << "Actual Altitude: "
                        << altitude << std::endl;

                    std::cout << "Target Altitude: "
                        << targetAltitude + verticalOffset
                        << std::endl;

                    lastAltitudePrint = robot->getTime();
                }

                // Check whether drone has reached the ground
                if (altitude <= 0.70) {

                    droneState = LANDED;

                    std::cout << "Successful Landing!" << std::endl;
                    
                     frontLeft->setVelocity(0.0);
                     frontRight->setVelocity(0.0);
                     rearLeft->setVelocity(0.0);
                     rearRight->setVelocity(0.0);
                              
                }

                break;

            // LANDED
            case LANDED:
            
                pitchDisturbance = 0.0;
                yawDisturbance = 0.0;
                
                return 0;
                
                break;
             
            case EMERGENCY:
                 
                 pitchDisturbance = 0.0;
                 yawDisturbance = 0.0;
                
                 targetAltitude -= descentRate * (timeStep / 1000.0);
                 
                 targetAltitude = std::max(
                       landingHeight - verticalOffset,
                       targetAltitude
                 );
                 
                 if (altitude <= 0.50) {
                    
                    droneState = LANDED;
                    
                    std::cout << "Emergency Landing was a success!" << std::endl;
                 }
                 
                 break;
        }

        // Flight stabilization
        double rollInput =
            rollP * clamp(roll, -1.0, 1.0)
            + rollVelocity;

        double pitchInput =
            pitchP * clamp(pitch, -1.0, 1.0)
            + pitchVelocity
            + pitchDisturbance;

        double yawInput = yawDisturbance;

        double altitudeDifference =
            clamp(
                targetAltitude - altitude + verticalOffset,
                -1.0,
                1.0
            );

        double verticalInput =
            (droneState == EMERGENCY)
            ? -1.0
            : verticalP * pow(altitudeDifference, 3.0);

        // Motor control
        double frontLeftSpeed =
            verticalThrust + verticalInput
            - rollInput + pitchInput - yawInput;

        double frontRightSpeed =
            verticalThrust + verticalInput
            + rollInput + pitchInput + yawInput;

        double rearLeftSpeed =
            verticalThrust + verticalInput
            - rollInput - pitchInput + yawInput;

        double rearRightSpeed =
            verticalThrust + verticalInput
            + rollInput - pitchInput - yawInput;

        // Stops propellers after landing
        if (droneState == LANDED) {

            frontLeft->setVelocity(0.0);
            frontRight->setVelocity(0.0);
            rearLeft->setVelocity(0.0);
            rearRight->setVelocity(0.0);
        }

        else {

            frontLeft->setVelocity(frontLeftSpeed);
            frontRight->setVelocity(-frontRightSpeed);
            rearLeft->setVelocity(-rearLeftSpeed);
            rearRight->setVelocity(rearRightSpeed);
        }
    }

    // Cleanup
    delete robot;

    return 0;
}
