#pragma once

#undef LOG_TAG
#define LOG_TAG "HI12_IMU"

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

class HI12_IMU : public BaseModule, public HI12_IMU_Base {
public:
    static constexpr size_t FRAME_SIZE = 82;
    
    HI12_IMU()
        : BaseModule("HI12_IMU", Frequency::Freq_1000Hz)
        , fb_topic_(nullptr)
        , last_rx_time_(0)
        , connected_(false)
        , rx_count_(0)
        , frame_error_count_(0)
        , active_buffer_(0)
    {
        memset(&imu_data_, 0, sizeof(imu_data_));
        memset(rx_buffers_, 0, sizeof(rx_buffers_));
    }

    HI12_IMU(const char* name, Frequency freq, TopicId topic_fb)
        : BaseModule(name, freq)
        , fb_topic_(&get_topic<IMUData>(topic_fb))
        , last_rx_time_(0)
        , connected_(false)
        , rx_count_(0)
        , frame_error_count_(0)
        , active_buffer_(0)
    {
        memset(&imu_data_, 0, sizeof(imu_data_));
        memset(rx_buffers_, 0, sizeof(rx_buffers_));
    }

    HI12_IMU(HI12_IMU&& other) noexcept
        : BaseModule(std::move(other))
        , fb_topic_(other.fb_topic_)
        , last_rx_time_(other.last_rx_time_)
        , connected_(other.connected_)
        , rx_count_(other.rx_count_)
        , frame_error_count_(other.frame_error_count_)
        , active_buffer_(other.active_buffer_)
    {
        memcpy(&imu_data_, &other.imu_data_, sizeof(imu_data_));
        memcpy(rx_buffers_, other.rx_buffers_, sizeof(rx_buffers_));
        other.fb_topic_ = nullptr;
        other.connected_ = false;
        other.rx_count_ = 0;
        
        HI12_IMU_Registry<>::update_instance(USART1, this);
    }

    HI12_IMU& operator=(HI12_IMU&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            fb_topic_ = other.fb_topic_;
            last_rx_time_ = other.last_rx_time_;
            connected_ = other.connected_;
            rx_count_ = other.rx_count_;
            frame_error_count_ = other.frame_error_count_;
            active_buffer_ = other.active_buffer_;
            memcpy(&imu_data_, &other.imu_data_, sizeof(imu_data_));
            memcpy(rx_buffers_, other.rx_buffers_, sizeof(rx_buffers_));
            other.fb_topic_ = nullptr;
            other.connected_ = false;
            other.rx_count_ = 0;
            
            HI12_IMU_Registry<>::update_instance(USART1, this);
        }
        return *this;
    }

    bool on_init() override {
        HI12_IMU_Registry<>::register_instance(USART1, this);
        
        __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
        HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&huart1, rx_buffers_[0], FRAME_SIZE);
        if (status == HAL_OK) {
            LOG_I("DMA receive started successfully with double buffer");
        } else {
            LOG_E("DMA receive failed with status: %d", status);
        }
        return true;
    }

    void on_update() override {
        if (last_rx_time_ != 0 && (HAL_GetTick() - last_rx_time_) > 100) {
            connected_ = false;
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("Error 0x%08X", code);
    }

    void on_idle_isr() override {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
        
        HAL_UART_DMAStop(&huart1);
        
        size_t len = FRAME_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        
        if (len > 0) {
            uint8_t completed = active_buffer_;
            
            static uint32_t debug_counter = 0;
            if (debug_counter < 5) {
                LOG_D("[HI12_ISR] Rx len=%u, first bytes: %02X %02X %02X %02X",
                    len, 
                    rx_buffers_[completed][0],
                    rx_buffers_[completed][1],
                    rx_buffers_[completed][2],
                    rx_buffers_[completed][3]);
                debug_counter++;
            }
            
            parseData(rx_buffers_[completed], len);
            
            active_buffer_ = 1 - completed;
            HAL_UART_Receive_DMA(&huart1, rx_buffers_[active_buffer_], FRAME_SIZE);
        } else {
            HAL_UART_Receive_DMA(&huart1, rx_buffers_[active_buffer_], FRAME_SIZE);
        }
    }

    uint8_t* getRxBuffer() override { return rx_buffers_[active_buffer_]; }

    void parseData(const uint8_t* pData, uint32_t len) {
        if (pData == nullptr) return;

        int frame_start = -1;
        for (uint32_t i = 0; i < (len > 6 ? len - 6 : 0); i++) {
            if (pData[i] == 0x5A && pData[i+1] == 0xA5) {
                uint8_t len_low = pData[i+2];
                uint8_t len_high = pData[i+3];
                int possible_len = len_low + (len_high << 8);

                if (possible_len == 76) {
                    frame_start = i;
                    break;
                }
            }
        }

        if (frame_start < 0) {
            frame_error_count_++;
            return;
        }

        int offset = frame_start + 6;

        if (!verifyCRC(pData + frame_start)) {
            frame_error_count_++;
            return;
        }

        imu_data_.acc[0] = readFloat((uint8_t*)(pData + offset + 12));
        imu_data_.acc[1] = readFloat((uint8_t*)(pData + offset + 16));
        imu_data_.acc[2] = readFloat((uint8_t*)(pData + offset + 20));

        imu_data_.gyro[0] = readFloat((uint8_t*)(pData + offset + 24));
        imu_data_.gyro[1] = readFloat((uint8_t*)(pData + offset + 28));
        imu_data_.gyro[2] = readFloat((uint8_t*)(pData + offset + 32));

        imu_data_.angle[0] = readFloat((uint8_t*)(pData + offset + 48));
        imu_data_.angle[1] = readFloat((uint8_t*)(pData + offset + 52));
        imu_data_.angle[2] = readFloat((uint8_t*)(pData + offset + 56));

        imu_data_.quaternion[0] = readFloat((uint8_t*)(pData + offset + 60));
        imu_data_.quaternion[1] = readFloat((uint8_t*)(pData + offset + 64));
        imu_data_.quaternion[2] = readFloat((uint8_t*)(pData + offset + 68));
        imu_data_.quaternion[3] = readFloat((uint8_t*)(pData + offset + 72));

        last_rx_time_ = HAL_GetTick();
        connected_ = true;
        rx_count_++;

        publish_feedback();
    }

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

    struct InternalData {
        float acc[3];
        float gyro[3];
        float angle[3];
        float quaternion[4];
        uint8_t temperature;
    };

    InternalData imu_data_;
    FastTopic<IMUData>* fb_topic_;
    uint32_t last_rx_time_;
    bool connected_;
    uint32_t rx_count_;
    uint32_t frame_error_count_;
    uint8_t active_buffer_;
    uint8_t rx_buffers_[2][FRAME_SIZE];

    float readFloat(const uint8_t* p) {
        float r;
        memcpy(&r, p, 4);
        return r;
    }

    void crc16_update(uint16_t* currentCrc, const uint8_t* src, uint32_t lengthInBytes) {
        uint16_t crc = *currentCrc;
        for (uint32_t j = 0; j < lengthInBytes; ++j) {
            crc ^= (src[j] << 8);
            for (uint32_t i = 0; i < 8; ++i) {
                if (crc & 0x8000) {
                    crc = (crc << 1) ^ 0x1021;
                } else {
                    crc <<= 1;
                }
            }
        }
        *currentCrc = crc;
    }

    bool verifyCRC(const uint8_t* pData) {
        uint16_t payload_len = pData[2] + (pData[3] << 8);
        uint16_t crc_calculated = 0;
        crc16_update(&crc_calculated, pData, 4);
        crc16_update(&crc_calculated, pData + 6, payload_len);
        uint16_t crc_received = pData[4] + (pData[5] << 8);
        return crc_calculated == crc_received;
    }
};

}
}
