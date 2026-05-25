#pragma once

#include "Feedforward.hpp"
#include "Common/Utils.hpp"
#include <cmath>

namespace ER {
namespace Algorithms {

class CoordinateTransformer {
public:
    static void gimbal_to_chassis(
        float vx_gimbal, float vy_gimbal,
        float yaw_angle_rad,
        float& vx_chassis, float& vy_chassis
    ) {
        float cos_yaw = cosf(yaw_angle_rad);
        float sin_yaw = sinf(yaw_angle_rad);
        
        vx_chassis = vx_gimbal * cos_yaw - vy_gimbal * sin_yaw;
        vy_chassis = vx_gimbal * sin_yaw + vy_gimbal * cos_yaw;
    }

    static void chassis_to_gimbal(
        float vx_chassis, float vy_chassis,
        float yaw_angle_rad,
        float& vx_gimbal, float& vy_gimbal
    ) {
        float cos_yaw = cosf(yaw_angle_rad);
        float sin_yaw = sinf(yaw_angle_rad);
        
        vx_gimbal = vx_chassis * cos_yaw + vy_chassis * sin_yaw;
        vy_gimbal = -vx_chassis * sin_yaw + vy_chassis * cos_yaw;
    }

    static float normalize_angle(float angle) {
        return ER::Utils::normalize_angle(angle);
    }

    static float deg_to_rad(float deg) {
        return ER::Utils::deg_to_rad(deg);
    }

    static float rad_to_deg(float rad) {
        return ER::Utils::rad_to_deg(rad);
    }
};

}
}
