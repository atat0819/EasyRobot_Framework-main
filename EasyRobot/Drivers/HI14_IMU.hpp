#pragma once

#undef LOG_TAG
#define LOG_TAG "HI14_IMU"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/HALCallbacks.hpp"
#include "../Core/EasyLog.hpp"
#include "../Common/Utils.hpp"
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

extern "C" {
#include "stm32f4xx_hal.h"
#include "usart.h"
}

namespace ER {
namespace Drivers {

class HI14_IMU : public BaseModule, public HI14_IMU_Base {
public:
    static constexpr size_t RECEIVE_LENGTH = 54;
    static constexpr float Q31_ANGLE_SCALE = 87.890625f;
    static constexpr float Q15_GYRO_SCALE = 0.0275f;
    static constexpr float Q15_QUAT_SCALE = 0.0001f;

    HI14_IMU()
        : BaseModule("HI14_IMU", Frequency::Freq_1000Hz)
        , fb_topic_(nullptr)
        , uart_handle_(nullptr)
        , dma_handle_(nullptr)
        , last_rx_time_(0)
        , connected_(false)
        , rx_count_(0)
        , frame_error_count_(0)
        , step_(0)
        , err_count_(0)
    {
        memset(&imu_data_, 0, sizeof(imu_data_));
        memset(receive_arr_, 0, sizeof(receive_arr_));
        clue_ = 0;
    }

    HI14_IMU(const char* name, Frequency freq, TopicId topic_fb,
             USART_TypeDef* uart_instance = USART3)
        : BaseModule(name, freq)
        , fb_topic_(&get_topic<IMUData>(topic_fb))
        , uart_instance_(uart_instance)
        , uart_handle_(nullptr)
        , dma_handle_(nullptr)
        , last_rx_time_(0)
        , connected_(false)
        , rx_count_(0)
        , frame_error_count_(0)
        , step_(0)
        , err_count_(0)
    {
        memset(&imu_data_, 0, sizeof(imu_data_));
        memset(receive_arr_, 0, sizeof(receive_arr_));
        clue_ = 0;
    }

    HI14_IMU(HI14_IMU&& other) noexcept
        : BaseModule(std::move(other))
        , fb_topic_(other.fb_topic_)
        , uart_instance_(other.uart_instance_)
        , last_rx_time_(other.last_rx_time_)
        , connected_(other.connected_)
        , rx_count_(other.rx_count_)
        , frame_error_count_(other.frame_error_count_)
        , step_(other.step_)
        , err_count_(other.err_count_)
    {
        memcpy(&imu_data_, &other.imu_data_, sizeof(imu_data_));
        memcpy(receive_arr_, other.receive_arr_, sizeof(receive_arr_));
        clue_ = other.clue_;
        other.fb_topic_ = nullptr;
        other.connected_ = false;
        other.rx_count_ = 0;

        HI14_IMU_Registry<>::update_instance(uart_instance_, this);
    }

    HI14_IMU& operator=(HI14_IMU&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            fb_topic_ = other.fb_topic_;
            uart_instance_ = other.uart_instance_;
            last_rx_time_ = other.last_rx_time_;
            connected_ = other.connected_;
            rx_count_ = other.rx_count_;
            frame_error_count_ = other.frame_error_count_;
            step_ = other.step_;
            err_count_ = other.err_count_;
            memcpy(&imu_data_, &other.imu_data_, sizeof(imu_data_));
            memcpy(receive_arr_, other.receive_arr_, sizeof(receive_arr_));
            clue_ = other.clue_;
            other.fb_topic_ = nullptr;
            other.connected_ = false;
            other.rx_count_ = 0;

            HI14_IMU_Registry<>::update_instance(uart_instance_, this);
        }
        return *this;
    }

    bool on_init() override {
        uart_handle_ = get_uart_handle(uart_instance_);
        if (!uart_handle_) {
            LOG_E("Failed to find UART handle for instance 0x%p", uart_instance_);
            return false;
        }

        dma_handle_ = uart_handle_->hdmarx;
        if (!dma_handle_) {
            LOG_E("No DMA handle for UART");
            return false;
        }

        HI14_IMU_Registry<>::register_instance(uart_instance_, this);

        step_ = 0;
        err_count_ = 0;
        
        const char* uart_name = "UNKNOWN";
#ifdef UART8
        if (uart_instance_ == UART8) uart_name = "UART8";
#endif
        if (uart_instance_ == USART1) uart_name = "USART1";
        if (uart_instance_ == USART3) uart_name = "USART3";
        if (uart_instance_ == USART6) uart_name = "USART6";
        
        LOG_I("Init: UART=%s, Handle=0x%p, Baud=%lu", 
                          uart_name, uart_handle_, uart_handle_->Init.BaudRate);
        
        __HAL_DMA_DISABLE_IT(dma_handle_, DMA_IT_HT);
        LOG_D("DMA HT interrupt disabled");
        
        HAL_StatusTypeDef status = start_receive_clue();
        LOG_D("First IT receive status: %d (0=OK)", status);

        return true;
    }

    void on_update() override {
        if (last_rx_time_ != 0 && (HAL_GetTick() - last_rx_time_) > 100) {
            connected_ = false;
        }
        
        if (last_rx_time_ != 0 && (HAL_GetTick() - last_rx_time_) > 500) {
            LOG_W("No data for 500ms, restarting receive...");
            step_ = 0;
            if (uart_handle_->ErrorCode != HAL_UART_ERROR_NONE) {
                LOG_W("Clearing UART error: 0x%lX", uart_handle_->ErrorCode);
                __HAL_UART_CLEAR_OREFLAG(uart_handle_);
                uart_handle_->ErrorCode = HAL_UART_ERROR_NONE;
            }
            HAL_UART_AbortReceive(uart_handle_);
            start_receive_clue();
            last_rx_time_ = HAL_GetTick();
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("HI14_IMU Error 0x%08X", code);
        HAL_UART_AbortReceive(uart_handle_);
        connected_ = false;
    }
    
    void on_stop() override {
        HAL_UART_AbortReceive(uart_handle_);
        connected_ = false;
        step_ = 0;
        LOG_I("UART receive stopped");
    }
    
    bool on_resume() override {
        connected_ = false;
        step_ = 0;
        HAL_StatusTypeDef status = start_receive_clue();
        if (status != HAL_OK) {
            LOG_E("Failed to restart UART receive: %d", status);
            return false;
        }
        last_rx_time_ = HAL_GetTick();
        LOG_I("UART receive resumed");
        return true;
    }

    void on_rx_complete_isr() override {
        static uint32_t debug_counter = 0;
        
        if (__HAL_UART_GET_FLAG(uart_handle_, UART_FLAG_ORE) != RESET) {
            // LOG_W("ORE detected, clearing and restarting...");
            __HAL_UART_CLEAR_OREFLAG(uart_handle_);
            volatile uint32_t tmp = uart_handle_->Instance->DR;
            (void)tmp;
            uart_handle_->ErrorCode = HAL_UART_ERROR_NONE;
            step_ = 0;
            HAL_UART_AbortReceive(uart_handle_);
            start_receive_clue();
            return;
        }
        
        if (uart_handle_->ErrorCode != HAL_UART_ERROR_NONE) {
            // LOG_W("UART Error: 0x%lX, resetting...", uart_handle_->ErrorCode);
            __HAL_UART_CLEAR_OREFLAG(uart_handle_);
            uart_handle_->ErrorCode = HAL_UART_ERROR_NONE;
            step_ = 0;
            HAL_UART_AbortReceive(uart_handle_);
            start_receive_clue();
            return;
        }
        
        if (step_ == 0) {
            if (clue_ == 0x5A) {
                step_ = 1;
                if (debug_counter < 10) {
                    LOG_D("RX Step0: clue=0x5A -> Step1");
                }
            } else if (clue_ == 0xA5) {
                step_ = 2;
                if (debug_counter < 10) {
                    LOG_D("RX Step0: clue=0xA5 -> Step2(DMA)");
                }
                __HAL_DMA_DISABLE_IT(dma_handle_, DMA_IT_HT);
                HAL_UART_Receive_DMA(uart_handle_, receive_arr_, RECEIVE_LENGTH);
                return;
            } else {
                if (debug_counter < 10) {
                    LOG_D("RX Step0: clue=0x%02X (unexpected)", clue_);
                    debug_counter++;
                }
            }
            start_receive_clue();
            return;
        }

        if (step_ == 1) {
            if (clue_ == 0xA5) {
                step_ = 2;
                if (debug_counter < 10) {
                    LOG_D("RX Step1: clue=0xA5 -> Step2(DMA)");
                }
                __HAL_DMA_DISABLE_IT(dma_handle_, DMA_IT_HT);
                HAL_UART_Receive_DMA(uart_handle_, receive_arr_, RECEIVE_LENGTH);
                return;
            } else if (clue_ == 0x5A) {
                step_ = 1;
            } else {
                if (debug_counter < 10) {
                    LOG_D("RX Step1: clue=0x%02X (reset)", clue_);
                    debug_counter++;
                }
                step_ = 0;
            }
            start_receive_clue();
            return;
        }

        if (step_ == 2) {
            if (debug_counter < 10) {
                LOG_D("RX Step2: DMA complete, first bytes: %02X %02X %02X %02X",
                    receive_arr_[0], receive_arr_[1], receive_arr_[2], receive_arr_[3]);
            }
            parse_frame();
            step_ = 0;
            start_receive_clue();
        }
    }

    uint8_t* getRxBuffer() override { return &clue_; }

    void on_idle_isr() override {}

    bool isConnected() const {
        return connected_ && (HAL_GetTick() - last_rx_time_ < ER::Utils::Constants::DEFAULT_IMU_TIMEOUT_MS);
    }

    uint32_t getRxCount() const { return rx_count_; }
    uint32_t getFrameErrorCount() const { return frame_error_count_; }

    const IMUData getLastData() const {
        IMUData data;
        memcpy(data.acc, imu_data_.acc, sizeof(data.acc));
        memcpy(data.gyro, imu_data_.gyro, sizeof(data.gyro));
        memcpy(data.angle, imu_data_.angle, sizeof(data.angle));
        memcpy(data.quaternion, imu_data_.quaternion, sizeof(data.quaternion));
        data.timestamp = last_rx_time_;
        return data;
    }

    constexpr uint32_t get_frequency() const { return 1000; }

private:
    struct InternalData {
        float acc[3];
        float gyro[3];
        float angle[3];
        float quaternion[4];
    };

    InternalData imu_data_;
    FastTopic<IMUData>* fb_topic_;
    USART_TypeDef* uart_instance_;
    UART_HandleTypeDef* uart_handle_;
    DMA_HandleTypeDef* dma_handle_;
    uint32_t last_rx_time_;
    bool connected_;
    uint32_t rx_count_;
    uint32_t frame_error_count_;
    uint8_t step_;
    uint8_t err_count_;
    uint8_t clue_;
    uint8_t receive_arr_[RECEIVE_LENGTH];

    UART_HandleTypeDef* get_uart_handle(USART_TypeDef* instance) {
#ifdef UART8
        if (instance == UART8) return &huart8;
#endif
        if (instance == USART1) return &huart1;
        if (instance == USART3) return &huart3;
        if (instance == USART6) return &huart6;
        return nullptr;
    }

    HAL_StatusTypeDef start_receive_clue() {
        return HAL_UART_Receive_IT(uart_handle_, &clue_, 1);
    }

    void parse_frame() {
        static uint32_t parse_debug_counter = 0;
        
        if (receive_arr_[RECEIVE_LENGTH - 2] != 0x5A
            || receive_arr_[RECEIVE_LENGTH - 1] != 0xA5
            || receive_arr_[4] != 0x92)
        {
            frame_error_count_++;
            err_count_++;
            if (parse_debug_counter < 10) {
                LOG_D("Frame ERROR! tail=%02X %02X cmd=%02X, err_count=%d",
                    receive_arr_[RECEIVE_LENGTH - 2], receive_arr_[RECEIVE_LENGTH - 1],
                    receive_arr_[4], err_count_);
                parse_debug_counter++;
            }
            if (err_count_ >= 20) {
                step_ = 0;
                err_count_ = 0;
            }
            return;
        }

        if (parse_debug_counter < 10) {
            LOG_D("Frame OK! rx_count=%lu", rx_count_ + 1);
            parse_debug_counter++;
        }

        int32_t roll_q31, pitch_q31, yaw_q31;
        memcpy(&roll_q31, receive_arr_ + 32, 4);
        memcpy(&pitch_q31, receive_arr_ + 36, 4);
        memcpy(&yaw_q31, receive_arr_ + 40, 4);

        imu_data_.angle[0] = static_cast<float>(roll_q31) / Q31_ANGLE_SCALE;
        imu_data_.angle[1] = static_cast<float>(pitch_q31) / Q31_ANGLE_SCALE;
        
        float yaw_0_4096 = static_cast<float>(yaw_q31 + 180000) / Q31_ANGLE_SCALE;
        if (yaw_0_4096 >= 4096.0f) {
            yaw_0_4096 = 0.0f;
        }
        imu_data_.angle[2] = (yaw_0_4096 - 2048.0f) * Utils::Constants::HI14_YAW_SCALE;

        int16_t gyro_roll, gyro_pitch, gyro_yaw;
        memcpy(&gyro_pitch, receive_arr_ + 14, 2);
        memcpy(&gyro_roll, receive_arr_ + 16, 2);
        memcpy(&gyro_yaw, receive_arr_ + 18, 2);

        imu_data_.gyro[0] = static_cast<float>(gyro_roll) * Q15_GYRO_SCALE;
        imu_data_.gyro[1] = static_cast<float>(gyro_pitch) * Q15_GYRO_SCALE;
        imu_data_.gyro[2] = static_cast<float>(gyro_yaw) * Q15_GYRO_SCALE;

        int16_t qw, qx, qy, qz;
        memcpy(&qw, receive_arr_ + 44, 2);
        memcpy(&qx, receive_arr_ + 46, 2);
        memcpy(&qy, receive_arr_ + 48, 2);
        memcpy(&qz, receive_arr_ + 50, 2);

        imu_data_.quaternion[0] = static_cast<float>(qw) * Q15_QUAT_SCALE;
        imu_data_.quaternion[1] = static_cast<float>(qx) * Q15_QUAT_SCALE;
        imu_data_.quaternion[2] = static_cast<float>(qy) * Q15_QUAT_SCALE;
        imu_data_.quaternion[3] = static_cast<float>(qz) * Q15_QUAT_SCALE;

        imu_data_.acc[0] = 0.0f;
        imu_data_.acc[1] = 0.0f;
        imu_data_.acc[2] = 0.0f;

        last_rx_time_ = HAL_GetTick();
        connected_ = true;
        rx_count_++;
        err_count_ = 0;

        publish_feedback();
    }

    void publish_feedback() {
        if (!fb_topic_) return;
        IMUData fb;
        memcpy(fb.acc, imu_data_.acc, sizeof(fb.acc));
        memcpy(fb.gyro, imu_data_.gyro, sizeof(fb.gyro));
        memcpy(fb.angle, imu_data_.angle, sizeof(fb.angle));
        memcpy(fb.quaternion, imu_data_.quaternion, sizeof(fb.quaternion));
        fb.timestamp = HAL_GetTick();
        fb_topic_->publish(fb);
    }
};

}
}
