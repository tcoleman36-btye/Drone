#ifndef SENSOR_MANAGER_HPP
#define SENSOR_MANAGER_HPP

struct SensorData {

    double altitude = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;

    bool altitudeValid = false;
    bool orientationValid = false;
};

class SensorManager {
private:
    SensorData sensorData;
public:
    //Constructor
    SensorManager();

    //return current sensor infomation
    SensorData getSensorData() const;

    //updates sensor information 
    void updateSensorData(const SensorData& newData);

    //checks whether altitude information is vaild
    bool isAltitudeValid() const;

    //checks orientation information is vaild
    bool isOrientationValid()const;

};

#endif
