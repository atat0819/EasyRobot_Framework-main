#pragma once

#include <cstdint>

namespace ER {
namespace Algorithms {

struct WheelOutput {
    float speed = 0.0f;
    float angle = 0.0f;
};

class IKinematics {
public:
    virtual ~IKinematics() = default;

    virtual void inverse_kinematics(float vx, float vy, float vw, WheelOutput out[4]) = 0;
};

}
}
