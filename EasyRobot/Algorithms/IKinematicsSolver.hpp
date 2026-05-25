#pragma once

#include "IKinematics.hpp"
#include <cstdint>

namespace ER {
namespace Algorithms {

struct ChassisOdometry {
    float vx = 0.0f;
    float vy = 0.0f;
    float vw = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
};

class IKinematicsSolver {
public:
    virtual ~IKinematicsSolver() = default;

    virtual uint8_t get_wheel_count() const = 0;

    virtual void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) = 0;

    virtual void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) = 0;

    virtual const char* get_solver_name() const = 0;
};

}
}
