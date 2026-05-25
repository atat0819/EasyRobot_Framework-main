#pragma once

#include "EasyLog.hpp"
#include "EasyRobot_Plot.h"
#include "hardware_pool.hpp"
#include "robot_factory.hpp"

namespace ER {

inline void Framework_Init() {
    ER_Plot_Init();
    HardwarePool::init_all();
    Generated::init_all_modules();
}

}
