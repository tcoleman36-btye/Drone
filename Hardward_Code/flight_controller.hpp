#ifndef FLIGHT_CONTROLLER_HPP
#define FLIGHT_CONTROLLER_HPP

#include <string>

//manage communication with the flight controller
class FlightController {
private:
    bool connected;

public:
    //constructor
    FlightController();

    //connect to the controller
    bool connect();

    //check connect status
    bool isConnected() const;

    //Disconnects from flight controller
    void disconnect();

    //destructor
    ~FlightController();
};

#endif