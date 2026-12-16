#include "sensor_manager.hpp"
#include <iostream>

//Constructor
SensorManager::SensorManager() {
    sensorData = SensorData{};
}

//returns current sensor information
SensorData SensorManager::getSensorData() const {
    return sensorData;
}

//updates sensor information
void SensorManager::updateSensorData(const SensorData& newData) {
    sensorData = newData;
    std::cout << "Sensor Data updated.\n";
}

//checks if altitude information is vaild
bool SensorManager::isAltitudeValid() const {
    return sensorData.altitudeValid;
}

bool SensorManager::isOrientationValid() const {
    return sensorData.orientationValid;
}
