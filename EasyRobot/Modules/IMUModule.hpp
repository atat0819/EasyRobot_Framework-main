#pragma once

#undef LOG_TAG
#define LOG_TAG "IMU"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"
#include "topics.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include <stdlib.h>
}

namespace ER {
namespace Modules {

class IMUModule : public BaseModule {
public:
    struct Config {
        TopicId imu_topic = TopicId::INVALID;
        uint32_t print_interval_ms = 100;
    };

    IMUModule(const char* name, Frequency freq, const Config& cfg)
        : BaseModule(name, freq)
        , cfg_(cfg)
        , imu_topic_(nullptr)
        , last_print_time_(0)
        , frame_count_(0)
    {
    }

    IMUModule(IMUModule&& other) noexcept
        : BaseModule(std::move(other))
        , cfg_(other.cfg_)
        , imu_topic_(other.imu_topic_)
        , last_print_time_(other.last_print_time_)
        , frame_count_(other.frame_count_)
    {
        other.imu_topic_ = nullptr;
    }

    IMUModule& operator=(IMUModule&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            cfg_ = other.cfg_;
            imu_topic_ = other.imu_topic_;
            last_print_time_ = other.last_print_time_;
            frame_count_ = other.frame_count_;
            other.imu_topic_ = nullptr;
        }
        return *this;
    }

    IMUModule(const IMUModule&) = delete;
    IMUModule& operator=(const IMUModule&) = delete;

    bool on_init() override {
        if (cfg_.imu_topic != TopicId::INVALID) {
            imu_topic_ = &get_topic<IMUData>(cfg_.imu_topic);
            LOG_I("IMU Topic: %s", name, get_topic_name(cfg_.imu_topic));
        } else {
            LOG_W("Warning: IMU topic not configured");
        }
        
        LOG_I("IMU Module initialized");
        return true;
    }

    void on_update() override {
        if (!imu_topic_) {
            return;
        }
        
        uint32_t current_time = HAL_GetTick();
        
        if (current_time - last_print_time_ >= cfg_.print_interval_ms) {
            last_print_time_ = current_time;
            
            const IMUData* imu_data = imu_topic_->subscribe();
            
            if (!imu_data) {
                LOG_W("No data available");
                return;
            }
            
            uint32_t age = current_time - imu_data->timestamp;
            if (age > 100) {
                LOG_W("Stale data (age: %ums)", age);
                return;
            }
            
            frame_count_++;
            
            int roll_int = (int)(imu_data->angle[0] * 10);
            int pitch_int = (int)(imu_data->angle[1] * 10);
            int yaw_int = (int)(imu_data->angle[2] * 10);
            
            int acc_x_int = (int)(imu_data->acc[0] * 100);
            int acc_y_int = (int)(imu_data->acc[1] * 100);
            int acc_z_int = (int)(imu_data->acc[2] * 100);
            
            int gyro_x_int = (int)(imu_data->gyro[0] * 100);
            int gyro_y_int = (int)(imu_data->gyro[1] * 100);
            int gyro_z_int = (int)(imu_data->gyro[2] * 100);
            
            LOG_D(
                "#%u Age:%ums | "
                "Roll:%d.%d° Pitch:%d.%d° Yaw:%d.%d° | "
                "Acc:[%d.%02d,%d.%02d,%d.%02d]g | "
                "Gyro:[%d.%02d,%d.%02d,%d.%02d]rad/s",
                frame_count_,
                age,
                roll_int / 10, abs(roll_int % 10),
                pitch_int / 10, abs(pitch_int % 10),
                yaw_int / 10, abs(yaw_int % 10),
                acc_x_int / 100, abs(acc_x_int % 100),
                acc_y_int / 100, abs(acc_y_int % 100),
                acc_z_int / 100, abs(acc_z_int % 100),
                gyro_x_int / 100, abs(gyro_x_int % 100),
                gyro_y_int / 100, abs(gyro_y_int % 100),
                gyro_z_int / 100, abs(gyro_z_int % 100)
            );
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("Error 0x%08X", code);
    }

private:
    Config cfg_;
    FastTopic<IMUData>* imu_topic_;
    uint32_t last_print_time_;
    uint32_t frame_count_;
};

}
}
