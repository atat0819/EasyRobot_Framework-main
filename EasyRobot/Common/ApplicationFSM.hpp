#pragma once

#include <cstdint>
#include "../Core/FrameworkConfig.hpp"

namespace ER {
namespace Common {

static constexpr uint8_t FSM_STATUS_MAX = ER_FSM_MAX_STATUS;

enum class ChassisState {
    STOP = 0,
    FOLLOW,
    NOT_FOLLOW,
    KEYBOARD,
    STATUS_COUNT
};

enum class GimbalState {
    STOP = 0,
    VISION,
    MANUAL,
    KEYBOARD,
    STATUS_COUNT
};

enum class LaunchState {
    STOP = 0,
    CEASEFIRE,
    RAPIDFIRE,
    SINGLESHOT,
    KEYBOARD,
    STATUS_COUNT
};

struct FSMStatus {
    const char* name;
    uint32_t enter_count;
    uint32_t total_run_time;
    void* user_data;
};

class ChassisFSM {
public:
    FSMStatus status[FSM_STATUS_MAX];
    ChassisState current_state;

    ChassisFSM() : current_state(ChassisState::STOP), state_left_(2), state_right_(2), equipment_online_(false) {
        for (int i = 0; i < FSM_STATUS_MAX; i++) {
            status[i].name = "";
            status[i].enter_count = 0;
            status[i].total_run_time = 0;
            status[i].user_data = nullptr;
            state_run_time_[i] = 0;
        }
    }

    void init() {
        status[static_cast<int>(ChassisState::STOP)].name = "STOP";
        status[static_cast<int>(ChassisState::FOLLOW)].name = "FOLLOW";
        status[static_cast<int>(ChassisState::NOT_FOLLOW)].name = "NOT_FOLLOW";
        status[static_cast<int>(ChassisState::KEYBOARD)].name = "KEYBOARD";
    }

    ChassisState getNowState() const { return current_state; }
    const char* getNowStateName() const { return status[static_cast<int>(current_state)].name; }

    void setState(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;
    }

    void stateUpdate(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;

        if (!equipment_online_) {
            current_state = ChassisState::STOP;
            return;
        }

        if (state_left_ == 1 && state_right_ == 1) {
            current_state = ChassisState::STOP;
        } else if (state_left_ == 1 && state_right_ == 3) {
            current_state = ChassisState::FOLLOW;
        } else if (state_left_ == 3 && state_right_ == 1) {
            current_state = ChassisState::NOT_FOLLOW;
        } else if (state_left_ == 3 && state_right_ == 3) {
            current_state = ChassisState::KEYBOARD;
        }
    }

    void timUpdate() {
        state_run_time_[static_cast<int>(current_state)]++;
    }

    uint32_t getStateRunTime(ChassisState state) const {
        return state_run_time_[static_cast<int>(state)];
    }

    uint32_t getStateEnterCount(ChassisState state) const {
        return status[static_cast<int>(state)].enter_count;
    }

    void resetStateStatistics(ChassisState state) {
        status[static_cast<int>(state)].enter_count = 0;
        status[static_cast<int>(state)].total_run_time = 0;
        state_run_time_[static_cast<int>(state)] = 0;
    }

private:
    uint8_t state_left_;
    uint8_t state_right_;
    bool equipment_online_;
    uint32_t state_run_time_[FSM_STATUS_MAX] = {0};
};

class GimbalFSM {
public:
    FSMStatus status[FSM_STATUS_MAX];
    GimbalState current_state;

    GimbalFSM() : current_state(GimbalState::STOP), state_left_(2), state_right_(2), equipment_online_(false) {
        for (int i = 0; i < FSM_STATUS_MAX; i++) {
            status[i].name = "";
            status[i].enter_count = 0;
            status[i].total_run_time = 0;
            status[i].user_data = nullptr;
            state_run_time_[i] = 0;
        }
    }

    void init() {
        status[static_cast<int>(GimbalState::STOP)].name = "STOP";
        status[static_cast<int>(GimbalState::VISION)].name = "VISION";
        status[static_cast<int>(GimbalState::MANUAL)].name = "MANUAL";
        status[static_cast<int>(GimbalState::KEYBOARD)].name = "KEYBOARD";
    }

    GimbalState getNowState() const { return current_state; }
    const char* getNowStateName() const { return status[static_cast<int>(current_state)].name; }

    void setState(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;
    }

    void stateUpdate(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;

        if (!equipment_online_) {
            current_state = GimbalState::STOP;
            return;
        }

        if (state_left_ == 1 && state_right_ == 1) {
            current_state = GimbalState::STOP;
        } else if (state_left_ == 1 && state_right_ == 3) {
            current_state = GimbalState::VISION;
        } else if (state_left_ == 3 && state_right_ == 1) {
            current_state = GimbalState::MANUAL;
        } else if (state_left_ == 3 && state_right_ == 3) {
            current_state = GimbalState::KEYBOARD;
        }
    }

    void timUpdate() {
        state_run_time_[static_cast<int>(current_state)]++;
    }

    uint32_t getStateRunTime(GimbalState state) const {
        return state_run_time_[static_cast<int>(state)];
    }

    uint32_t getStateEnterCount(GimbalState state) const {
        return status[static_cast<int>(state)].enter_count;
    }

    void resetStateStatistics(GimbalState state) {
        status[static_cast<int>(state)].enter_count = 0;
        status[static_cast<int>(state)].total_run_time = 0;
        state_run_time_[static_cast<int>(state)] = 0;
    }

private:
    uint8_t state_left_;
    uint8_t state_right_;
    bool equipment_online_;
    uint32_t state_run_time_[FSM_STATUS_MAX] = {0};
};

class LaunchFSM {
public:
    FSMStatus status[FSM_STATUS_MAX];
    LaunchState current_state;

    LaunchFSM() : current_state(LaunchState::STOP), state_left_(2), state_right_(2), equipment_online_(false) {
        for (int i = 0; i < FSM_STATUS_MAX; i++) {
            status[i].name = "";
            status[i].enter_count = 0;
            status[i].total_run_time = 0;
            status[i].user_data = nullptr;
            state_run_time_[i] = 0;
        }
    }

    void init() {
        status[static_cast<int>(LaunchState::STOP)].name = "STOP";
        status[static_cast<int>(LaunchState::CEASEFIRE)].name = "CEASEFIRE";
        status[static_cast<int>(LaunchState::RAPIDFIRE)].name = "RAPIDFIRE";
        status[static_cast<int>(LaunchState::SINGLESHOT)].name = "SINGLESHOT";
        status[static_cast<int>(LaunchState::KEYBOARD)].name = "KEYBOARD";
    }

    LaunchState getNowState() const { return current_state; }
    const char* getNowStateName() const { return status[static_cast<int>(current_state)].name; }

    void setState(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;
    }

    void stateUpdate(uint8_t left, uint8_t right, bool equipment_online) {
        state_left_ = left;
        state_right_ = right;
        equipment_online_ = equipment_online;

        if (!equipment_online_) {
            current_state = LaunchState::STOP;
            return;
        }

        if (state_left_ == 1 && state_right_ == 1) {
            current_state = LaunchState::STOP;
        } else if (state_left_ == 1 && state_right_ == 3) {
            current_state = LaunchState::CEASEFIRE;
        } else if (state_left_ == 3 && state_right_ == 1) {
            current_state = LaunchState::RAPIDFIRE;
        } else if (state_left_ == 3 && state_right_ == 3) {
            current_state = LaunchState::KEYBOARD;
        }
    }

    void timUpdate() {
        state_run_time_[static_cast<int>(current_state)]++;
    }

    uint32_t getStateRunTime(LaunchState state) const {
        return state_run_time_[static_cast<int>(state)];
    }

    uint32_t getStateEnterCount(LaunchState state) const {
        return status[static_cast<int>(state)].enter_count;
    }

    void resetStateStatistics(LaunchState state) {
        status[static_cast<int>(state)].enter_count = 0;
        status[static_cast<int>(state)].total_run_time = 0;
        state_run_time_[static_cast<int>(state)] = 0;
    }

private:
    uint8_t state_left_;
    uint8_t state_right_;
    bool equipment_online_;
    uint32_t state_run_time_[FSM_STATUS_MAX] = {0};
};

}
}
