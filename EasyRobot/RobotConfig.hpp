#pragma once

#include "EasyRobot.hpp"
#include "robot_factory.hpp"
#include "EasyLog.hpp"

namespace ER {
namespace Robot {

inline void init() {
    LOG_I("Robot init: Starting initialization");
    init_framework();
    LOG_I("Robot init: Framework initialized");
    Generated::init_all_modules();
    LOG_I("Robot init: All modules initialized");
}

inline void start() {
    start_framework();
}

}
}

extern "C" void start_easyrobot() {
    ER::Robot::start();
}
