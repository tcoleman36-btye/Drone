#ifndef STATE_MACHINE_HPP
#define STATE_MACHINE_HPP

#include <string>

//Weebot drone States form the code
enum class RobotState {
    TAKEOFF,
    ROTATE,
    SEARCH,
    TARGET_FOUND,
    ALIGN,
    APPROACH,
    DESCEND,
    LANDED,
    EMERGENCY
};

// Now we return the name of the current states
inline std::string stateName(RobotState state) {

    switch (state) {

        case RobotState::TAKEOFF:
            return "TAKEOFF";

        case RobotState::ROTATE:
            return "ROTATE";

        case RobotState::SEARCH:
            return "SEARCH";

        case RobotState::TARGET_FOUND:
            return "TARGET_FOUND";

        case RobotState::ALIGN:
            return "ALIGN";

        case RobotState::APPROACH:
            return "APPROACH";

        case RobotState::DESCEND:
            return "DESCEND";

        case RobotState::LANDED:
            return "LANDED";

        case RobotState::EMERGENCY:
            return "EMERGENCY";

        default:
            return "UNKNOWN";
    }
}

#endif