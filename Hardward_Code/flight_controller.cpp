#include "flight_controller.hpp"
#include <iostream>

//constructor
FlightController::FlightController() {
    connected = false;
}

//connects to flight controller
bool FlightController::connect() {
    std::cout << "Flight controller connection is not configured yet.\n";
    return false;
}

//checks connection status
bool FlightController::isConnected() const {
    return connected;
}

//disconnects from flight controller
void FlightController::disconnect() {
    connected = false;
    std::cout << "Flight Controller Disconnected\n";
}

//Distructor
FlightController::~FlightController() {
    disconnect();
}

