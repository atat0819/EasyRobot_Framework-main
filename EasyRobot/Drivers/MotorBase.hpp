#pragma once

#include "Types.hpp"
#include "Common/StateWatch.hpp"
#include "Common/BuzzerManager.hpp"
#include "CANBus.hpp"
#include <cstdint>

namespace ER {
namespace Drivers {

/**
 * @deprecated This class is deprecated and should not be used in new code.
 * 
 * Use MotorDriver instead, which:
 * - Inherits from BaseModule and can be managed by Scheduler
 * - Uses FastTopic for thread-safe data publishing
 * - Integrates with the robot configuration system
 * 
 * This class is kept for backward compatibility only.
 */
template <uint8_t N>
class [[deprecated("Use MotorDriver instead")]] MotorBase {
protected:
    struct UnitData {
        double angle_Deg;
        double angle_Rad;
        double velocity_Rad;
        double velocity_Rpm;
        double current_A;
        double torque_Nm;
        double temperature_C;
        double last_angle;
        double add_angle;
    };

    UnitData unit_data_[N];
    Common::StateWatch state_watch_[N];
    bool is_enabled_ = false;

    virtual void parse(const CANFrame& frame) = 0;

public:
    explicit MotorBase(uint32_t timeout_ms = 100) {
        for (int i = 0; i < N; i++) {
            state_watch_[i] = Common::StateWatch(timeout_ms);
        }
    }

    virtual ~MotorBase() = default;

    void updateTimestamp(uint8_t id) {
        if (id > 0 && id <= N) {
            state_watch_[id - 1].updateLastTime();
        }
    }

    bool isConnected(uint8_t id_state, uint8_t id_ring) {
        if (id_state > 0 && id_state <= N) {
            state_watch_[id_state - 1].updateTime();
            state_watch_[id_state - 1].checkStatus();
            if (state_watch_[id_state - 1].getStatus() == Common::DeviceStatus::OFFLINE) {
                Common::BuzzerManager::getInstance().requestMotorRing(id_ring);
            }
            return state_watch_[id_state - 1].getStatus() == Common::DeviceStatus::ONLINE;
        }
        return false;
    }

    float getAngleDeg(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].angle_Deg);
    }

    float getAngleRad(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].angle_Rad);
    }

    float getLastAngleDeg(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].last_angle);
    }

    float getAddAngleDeg(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].add_angle);
    }

    float getAddAngleRad(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].add_angle);
    }

    float getVelocityRads(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].velocity_Rad);
    }

    float getVelocityRpm(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].velocity_Rpm);
    }

    float getCurrent(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].current_A);
    }

    float getTorque(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].torque_Nm);
    }

    float getTemperature(uint8_t id) const {
        if (id == 0 || id > N) return 0.0f;
        return static_cast<float>(unit_data_[id - 1].temperature_C);
    }

    uint8_t getOfflineStatus() const {
        for (uint8_t i = 0; i < N; i++) {
            if (state_watch_[i].getStatus() != Common::DeviceStatus::ONLINE) {
                return i + 1;
            }
        }
        return 0;
    }

    bool isEnabled() const { return is_enabled_; }
    void setEnabled(bool enabled) { is_enabled_ = enabled; }
};

}
}
