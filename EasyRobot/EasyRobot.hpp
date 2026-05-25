#pragma once

#include "Types.hpp"
#include "BaseModule.hpp"
#include "FastTopic.hpp"
#include "Scheduler.hpp"
#include "DWT.hpp"
#include "LogTask.hpp"
#include "InputMapper.hpp"
#include "InputTypes.hpp"
#include "hardware_pool.hpp"
#include "Core/HALCallbacks.hpp"
#include "Common/Common.hpp"
#include "Algorithms/Algorithms.hpp"
#include "Drivers/Drivers.hpp"

namespace ER {

inline void init_framework() {
    HardwarePool::init_all();
    Scheduler::get_instance().init();
    init_log_task();
}

inline void start_framework() {
    start_log_task();
    Scheduler::get_instance().start();
}

inline void register_module(BaseModule* module) {
    Scheduler::get_instance().register_module(module);
}

}
