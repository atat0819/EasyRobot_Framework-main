#pragma once

#include <cmath>
#include <cstdint>

namespace ER {
namespace Utils {

namespace Constants {
    constexpr float PI = 3.14159265358979323846f;
    constexpr float TWO_PI = 2.0f * PI;
    constexpr float HALF_PI = PI / 2.0f;
    constexpr float G = 9.80665f;
    
    constexpr float RAD_TO_DEG = 180.0f / PI;
    constexpr float DEG_TO_RAD = PI / 180.0f;
    
    constexpr float RPM_TO_RAD_PER_SEC = TWO_PI / 60.0f;
    constexpr float RAD_PER_SEC_TO_RPM = 60.0f / TWO_PI;
    
    constexpr uint16_t DJI_ENCODER_MAX = 8192;
    constexpr uint16_t DJI_ENCODER_HALF = 4096;
    
    constexpr float DJI_ENCODER_TO_DEG = 360.0f / static_cast<float>(DJI_ENCODER_MAX);
    constexpr float DEG_TO_DJI_ENCODER = static_cast<float>(DJI_ENCODER_MAX) / 360.0f;
    
    constexpr float HI14_YAW_SCALE = 180.0f / 2048.0f;
    
    constexpr uint32_t DEFAULT_REMOTE_TIMEOUT_MS = 200;
    constexpr uint32_t DEFAULT_IMU_TIMEOUT_MS = 100;
    constexpr uint32_t DEFAULT_MOTOR_TIMEOUT_MS = 100;
    constexpr uint32_t DEFAULT_MOTOR_OFFLINE_TIMEOUT_MS = 50;
}

inline float deg_to_rad(float deg) {
    return deg * Constants::DEG_TO_RAD;
}

inline float rad_to_deg(float rad) {
    return rad * Constants::RAD_TO_DEG;
}

inline float normalize_angle(float angle) {
    while (angle > Constants::PI) angle -= Constants::TWO_PI;
    while (angle < -Constants::PI) angle += Constants::TWO_PI;
    return angle;
}

inline float normalize_angle_0_2pi(float angle) {
    while (angle < 0.0f) angle += Constants::TWO_PI;
    while (angle >= Constants::TWO_PI) angle -= Constants::TWO_PI;
    return angle;
}

inline float normalize_angle_deg(float angle) {
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

inline float normalize_dji_encoder_error(float error) {
    while (error > Constants::DJI_ENCODER_HALF) {
        error -= Constants::DJI_ENCODER_MAX;
    }
    while (error < -Constants::DJI_ENCODER_HALF) {
        error += Constants::DJI_ENCODER_MAX;
    }
    return error;
}

inline float rad_per_sec_to_rpm(float rad_per_sec) {
    return rad_per_sec * Constants::RAD_PER_SEC_TO_RPM;
}

inline float rpm_to_rad_per_sec(float rpm) {
    return rpm * Constants::RPM_TO_RAD_PER_SEC;
}

inline float encoder_to_deg(int16_t encoder_value) {
    return static_cast<float>(encoder_value) * Constants::DJI_ENCODER_TO_DEG;
}

inline float deg_to_encoder(float deg) {
    return deg * Constants::DEG_TO_DJI_ENCODER;
}

inline float clamp(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
}

inline float sign(float value) {
    if (value > 0.0f) return 1.0f;
    if (value < 0.0f) return -1.0f;
    return 0.0f;
}

inline bool is_near_zero(float value, float epsilon = 0.001f) {
    return std::abs(value) < epsilon;
}

inline float linear_interpolate(float x, float x0, float x1, float y0, float y1) {
    if (x1 == x0) return y0;
    return y0 + (x - x0) * (y1 - y0) / (x1 - x0);
}

}
}
