#pragma once

#include <cstdint>
#include "../Core/Types.hpp"

namespace ER {
namespace Algorithms {

struct ChassisVelocityCmd {
    float vx = 0.0f;
    float vy = 0.0f;
    float vw = 0.0f;
    uint32_t timestamp = 0;
    bool emergency_stop = false;
};

struct GimbalAngleCmd {
    float yaw = 0.0f;
    float pitch = 0.0f;
    uint32_t timestamp = 0;
};

struct BehaviorContext {
    float vx_remote = 0.0f;
    float vy_remote = 0.0f;
    float vw_remote = 0.0f;
    float gimbal_yaw_angle = 0.0f;
    float dt = 0.001f;
    const RemoteData* remote = nullptr;
    const IMUData* imu = nullptr;
};

class IChassisBehavior {
public:
    virtual ~IChassisBehavior() = default;

    virtual void on_enter() {}
    
    virtual ChassisVelocityCmd compute(const BehaviorContext& ctx) = 0;
    
    virtual void on_exit() {}

    virtual void reset() = 0;

    virtual const char* get_name() const = 0;
};

class ChassisBehavior : public IChassisBehavior {
public:
    ChassisVelocityCmd compute(
        float vx_remote,
        float vy_remote,
        float vw_remote,
        float gimbal_yaw_angle,
        float dt
    ) {
        BehaviorContext ctx;
        ctx.vx_remote = vx_remote;
        ctx.vy_remote = vy_remote;
        ctx.vw_remote = vw_remote;
        ctx.gimbal_yaw_angle = gimbal_yaw_angle;
        ctx.dt = dt;
        return IChassisBehavior::compute(ctx);
    }
};

}
}
