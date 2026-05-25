#pragma once

#include <cstdint>

namespace ER {
namespace Algorithms {

enum class FSMStage {
    DISABLE = 0,
    ENABLE
};

struct FSMStatus {
    FSMStage stage = FSMStage::DISABLE;
    uint32_t count = 0;
};

class FSM {
public:
    static constexpr uint8_t MAX_STATUS = ER_FSM_MAX_STATUS;

    void init(uint8_t status_count, uint8_t initial_status = 0) {
        status_count_ = status_count;
        current_status_ = initial_status;
        for (uint8_t i = 0; i < status_count; i++) {
            status_[i].stage = FSMStage::DISABLE;
            status_[i].count = 0;
        }
        status_[initial_status].stage = FSMStage::ENABLE;
    }

    uint8_t getCurrentStatus() const { return current_status_; }

    void setStatus(uint8_t next_status) {
        if (next_status >= status_count_) return;

        status_[current_status_].stage = FSMStage::DISABLE;
        status_[current_status_].count = 0;

        status_[next_status].stage = FSMStage::ENABLE;
        current_status_ = next_status;
    }

    void tick() {
        if (status_[current_status_].stage == FSMStage::ENABLE) {
            status_[current_status_].count++;
        }
    }

    uint32_t getElapsedTicks() const {
        return status_[current_status_].count;
    }

    FSMStage getStage(uint8_t status) const {
        if (status >= status_count_) return FSMStage::DISABLE;
        return status_[status].stage;
    }

private:
    FSMStatus status_[MAX_STATUS];
    uint8_t status_count_ = 0;
    uint8_t current_status_ = 0;
};

}
}
