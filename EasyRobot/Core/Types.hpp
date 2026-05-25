#pragma once

#include <cstdint>
#include <cstddef>

extern "C" {
#include "cmsis_compiler.h"
}

namespace ER {

class ISRSafeCriticalSection {
public:
    ISRSafeCriticalSection() : primask_(__get_PRIMASK()) {
        __disable_irq();
    }
    ~ISRSafeCriticalSection() {
        __set_PRIMASK(primask_);
    }
    ISRSafeCriticalSection(const ISRSafeCriticalSection&) = delete;
    ISRSafeCriticalSection& operator=(const ISRSafeCriticalSection&) = delete;
private:
    uint32_t primask_;
};

using ModuleId = uint32_t;

enum class TopicId : uint32_t;

enum class Frequency : uint8_t {
    Freq_1000Hz = 0,
    Freq_500Hz,
    Freq_100Hz,
    Freq_50Hz,
    Freq_10Hz,
    Freq_1Hz
};

constexpr uint32_t FreqToHz(Frequency freq) {
    switch (freq) {
        case Frequency::Freq_1000Hz: return 1000;
        case Frequency::Freq_500Hz:  return 500;
        case Frequency::Freq_100Hz:  return 100;
        case Frequency::Freq_50Hz:   return 50;
        case Frequency::Freq_10Hz:   return 10;
        case Frequency::Freq_1Hz:    return 1;
        default: return 0;
    }
}

constexpr Frequency HzToFreq(uint32_t hz) {
    if (hz >= 1000) return Frequency::Freq_1000Hz;
    if (hz >= 500) return Frequency::Freq_500Hz;
    if (hz >= 100) return Frequency::Freq_100Hz;
    if (hz >= 50) return Frequency::Freq_50Hz;
    if (hz >= 10) return Frequency::Freq_10Hz;
    return Frequency::Freq_1Hz;
}

struct ModuleInfo {
    const char* name;
    ModuleId id;
    Frequency frequency;
};

struct ErrorInfo {
    ModuleId source_module;
    uint32_t error_code;
    const char* message;
    uint32_t timestamp;
};

struct MotorFeedback {
    int16_t angle;
    int16_t speed;
    int16_t torque;
    uint8_t temperature;
    uint8_t padding[3];
    uint32_t timestamp;
};

struct MotorCommand {
    int16_t current;
};

#pragma pack(push, 1)
struct RemoteData {
    int16_t ch0, ch1, ch2, ch3;
    int16_t scroll;
    uint8_t s1, s2;
    int16_t mouse_x, mouse_y, mouse_z;
    uint8_t mouse_left;
    uint8_t mouse_right;
    uint16_t keyboard;
    float left_x, left_y, right_x, right_y;
    uint32_t timestamp;
};

struct RemoteChannelsCAN {
    int16_t ch0, ch1, ch2, ch3;
};

struct RemoteSwitchesCAN {
    uint8_t s1, s2;
    int16_t scroll;
    uint16_t keyboard;
};

struct IMUData {
    float acc[3];
    float gyro[3];
    float angle[3];
    float quaternion[4];
    uint32_t timestamp;
};

struct GimbalYawOffset {
    float yaw_offset_rad;
    float yaw_offset_deg;
    uint32_t timestamp;
};
#pragma pack(pop)

}
