#pragma once

#include "Core/EasyLog.hpp"

namespace ER {
namespace Examples {

inline void demonstrate_logging() {
    LOG_I("=== Logging System Demo ===");
    
    LOG_D("This is a debug message");
    LOG_I("System initialized successfully");
    LOG_W("Warning: Low battery level: %d%%", 15);
    LOG_E("Error: Motor 0x201 offline!");
    LOG_F("Fatal: System crash detected!");
    
    LOG_I("Multiple values: a=%d, b=%.2f, c=%s", 42, 3.14f, "test");
    
    LOG_D("High frequency debug data: speed=%.2f, angle=%.1f", 1.5f, 45.0f);
}

}
}
