#pragma once

#undef LOG_TAG
#define LOG_TAG "Remote"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/HALCallbacks.hpp"
#include "../Core/EasyLog.hpp"
#include <cstdint>
#include <cstring>

extern "C" {
#include "usart.h"
}

namespace ER {
namespace Drivers {

class DT7_Remote : public BaseModule, public DT7_Remote_Base {
public:
    static constexpr size_t FRAME_SIZE = 18;
    static constexpr uint16_t CHANNEL_VALUE_MAX = 1684;
    static constexpr uint16_t CHANNEL_VALUE_MID = 1024;
    static constexpr uint16_t CHANNEL_VALUE_MIN = 364;
    static constexpr uint16_t CHANNEL_VALUE_RANGE = 660;
    
    DT7_Remote()
        : BaseModule("DT7_Remote", Frequency::Freq_50Hz)
        , fb_topic_(nullptr)
        , last_rx_time_(0)
        , rx_count_(0)
        , frame_error_count_(0)
        , active_buffer_(0)
    {
        memset(&data_, 0, sizeof(data_));
        memset(rx_buffers_, 0, sizeof(rx_buffers_));
    }

    DT7_Remote(const char* name, Frequency freq, TopicId topic_fb)
        : BaseModule(name, freq)
        , fb_topic_(&get_topic<RemoteData>(topic_fb))
        , last_rx_time_(0)
        , rx_count_(0)
        , frame_error_count_(0)
        , active_buffer_(0)
    {
        memset(&data_, 0, sizeof(data_));
        memset(rx_buffers_, 0, sizeof(rx_buffers_));
    }

    DT7_Remote(DT7_Remote&& other) noexcept
        : BaseModule(std::move(other))
        , fb_topic_(other.fb_topic_)
        , last_rx_time_(other.last_rx_time_)
        , rx_count_(other.rx_count_)
        , frame_error_count_(other.frame_error_count_)
        , active_buffer_(other.active_buffer_)
    {
        memcpy(&data_, &other.data_, sizeof(data_));
        memcpy(rx_buffers_, other.rx_buffers_, sizeof(rx_buffers_));
        other.fb_topic_ = nullptr;
        other.rx_count_ = 0;
        
        DT7_Remote_Registry<>::update_instance(USART1, this);
    }

    DT7_Remote& operator=(DT7_Remote&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            fb_topic_ = other.fb_topic_;
            last_rx_time_ = other.last_rx_time_;
            rx_count_ = other.rx_count_;
            frame_error_count_ = other.frame_error_count_;
            active_buffer_ = other.active_buffer_;
            memcpy(&data_, &other.data_, sizeof(data_));
            memcpy(rx_buffers_, other.rx_buffers_, sizeof(rx_buffers_));
            other.fb_topic_ = nullptr;
            other.rx_count_ = 0;
            
            DT7_Remote_Registry<>::update_instance(USART3, this);
        }
        return *this;
    }

    bool on_init() override {
        DT7_Remote_Registry<>::register_instance(USART1, this);
        
        __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
        HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&huart1, rx_buffers_[0], FRAME_SIZE);
        if (status != HAL_OK) {
            LOG_E("DMA receive failed with status: %d", status);
            return false;
        }
        LOG_I("DMA receive started successfully");
        return true;
    }

    void on_update() override {
        if (!isConnected()) {
            publish_feedback();
        }
    }

    void on_error(uint32_t code) override {
        LOG_E("Error 0x%08X", code);
        HAL_UART_DMAStop(&huart1);
        __HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
    }
    
    void on_stop() override {
        HAL_UART_DMAStop(&huart1);
        __HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
        LOG_I("UART DMA stopped");
    }
    
    bool on_resume() override {
        __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
        HAL_StatusTypeDef status = HAL_UART_Receive_DMA(&huart1, rx_buffers_[active_buffer_], FRAME_SIZE);
        if (status != HAL_OK) {
            LOG_E("Failed to restart DMA: %d", status);
            return false;
        }
        LOG_I("UART DMA resumed");
        return true;
    }

    void on_idle_isr() override {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
        
        HAL_UART_DMAStop(&huart1);
        
        size_t len = FRAME_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
        
        if (len == FRAME_SIZE) {
            uint8_t completed = active_buffer_;
            parseData(rx_buffers_[completed], FRAME_SIZE);
            
            active_buffer_ = 1 - completed;
            HAL_UART_Receive_DMA(&huart1, rx_buffers_[active_buffer_], FRAME_SIZE);
        } else {
            HAL_UART_Receive_DMA(&huart1, rx_buffers_[active_buffer_], FRAME_SIZE);
        }
    }

    uint8_t* getRxBuffer() override { return rx_buffers_[active_buffer_]; }

    void parseData(const uint8_t* data, size_t len) {
        if (data == nullptr) return;
        
        if (len != FRAME_SIZE) {
            frame_error_count_++;
            return;
        }
        
        uint16_t ch0 = extractBits(data, 0, 11);
        uint16_t ch1 = extractBits(data, 11, 11);
        uint16_t ch2 = extractBits(data, 22, 11);
        uint16_t ch3 = extractBits(data, 33, 11);
        
        if (!validateChannelValue(ch0) || !validateChannelValue(ch1) ||
            !validateChannelValue(ch2) || !validateChannelValue(ch3)) {
            frame_error_count_++;
            return;
        }
        
        uint8_t s1 = extractBits(data, 46, 2);
        uint8_t s2 = extractBits(data, 44, 2);
        
        if (s1 > 3 || s2 > 3) {
            frame_error_count_++;
            return;
        }

        data_.ch0 = mapChannelValue(ch0);
        data_.ch1 = mapChannelValue(ch1);
        data_.ch2 = mapChannelValue(ch2);
        data_.ch3 = mapChannelValue(ch3);
        data_.scroll = extract16Bits(data[16], data[17]);
        data_.s1 = s1;
        data_.s2 = s2;

        data_.mouse_x = extract16Bits(data[6], data[7]);
        data_.mouse_y = extract16Bits(data[8], data[9]);
        data_.mouse_z = extract16Bits(data[10], data[11]);
        data_.mouse_left = data[12] != 0;
        data_.mouse_right = data[13] != 0;

        data_.keyboard = extract16Bits(data[14], data[15]);

        last_rx_time_ = HAL_GetTick();
        rx_count_++;

        publish_feedback();
    }

    bool isConnected() const {
        return (HAL_GetTick() - last_rx_time_) < 100;
    }

    uint32_t getRxCount() const { return rx_count_; }
    uint32_t getFrameErrorCount() const { return frame_error_count_; }

    int16_t getCh0() const { return data_.ch0; }
    int16_t getCh1() const { return data_.ch1; }
    int16_t getCh2() const { return data_.ch2; }
    int16_t getCh3() const { return data_.ch3; }
    uint8_t getS1() const { return data_.s1; }
    uint8_t getS2() const { return data_.s2; }
    int16_t getScroll() const { return data_.scroll; }
    int16_t getMouseX() const { return data_.mouse_x; }
    int16_t getMouseY() const { return data_.mouse_y; }
    int16_t getMouseZ() const { return data_.mouse_z; }
    bool getMouseLeft() const { return data_.mouse_left; }
    bool getMouseRight() const { return data_.mouse_right; }
    uint16_t getKeyboard() const { return data_.keyboard; }

    constexpr uint32_t get_frequency() const { return 50; }

private:
    void publish_feedback() {
        if (!fb_topic_) return;
        
        RemoteData fb;
        
        if (!isConnected()) {
            fb.ch0 = CHANNEL_VALUE_MID;
            fb.ch1 = CHANNEL_VALUE_MID;
            fb.ch2 = CHANNEL_VALUE_MID;
            fb.ch3 = CHANNEL_VALUE_MID;
            fb.scroll = 0;
            fb.s1 = 0;
            fb.s2 = 0;
            fb.mouse_x = 0;
            fb.mouse_y = 0;
            fb.mouse_z = 0;
            fb.mouse_left = false;
            fb.mouse_right = false;
            fb.keyboard = 0;
            fb.left_x = 0.0f;
            fb.left_y = 0.0f;
            fb.right_x = 0.0f;
            fb.right_y = 0.0f;
            fb.timestamp = HAL_GetTick();
            
            static uint32_t disconnect_log_counter = 0;
            disconnect_log_counter++;
            if (disconnect_log_counter >= 50) {
                disconnect_log_counter = 0;
                LOG_E("Remote disconnected! Publishing s1=0, s2=0 for emergency stop");
            }
        } else {
            fb.ch0 = data_.ch0;
            fb.ch1 = data_.ch1;
            fb.ch2 = data_.ch2;
            fb.ch3 = data_.ch3;
            fb.scroll = data_.scroll;
            fb.s1 = data_.s1;
            fb.s2 = data_.s2;
            fb.mouse_x = data_.mouse_x;
            fb.mouse_y = data_.mouse_y;
            fb.mouse_z = data_.mouse_z;
            fb.mouse_left = data_.mouse_left;
            fb.mouse_right = data_.mouse_right;
            fb.keyboard = data_.keyboard;
            fb.left_x = static_cast<float>(data_.ch0 - CHANNEL_VALUE_MID) / static_cast<float>(CHANNEL_VALUE_RANGE);
            fb.left_y = static_cast<float>(data_.ch1 - CHANNEL_VALUE_MID) / static_cast<float>(CHANNEL_VALUE_RANGE);
            fb.right_x = static_cast<float>(data_.ch2 - CHANNEL_VALUE_MID) / static_cast<float>(CHANNEL_VALUE_RANGE);
            fb.right_y = static_cast<float>(data_.ch3 - CHANNEL_VALUE_MID) / static_cast<float>(CHANNEL_VALUE_RANGE);
            fb.timestamp = HAL_GetTick();
        }
        
        fb_topic_->publish(fb);
    }

    struct InternalData {
        int16_t ch0, ch1, ch2, ch3;
        int16_t scroll;
        uint8_t s1, s2;
        int16_t mouse_x, mouse_y, mouse_z;
        bool mouse_left, mouse_right;
        uint16_t keyboard;
    };

    bool validateChannelValue(uint16_t value) const {
        return value >= (CHANNEL_VALUE_MIN - 50) && value <= (CHANNEL_VALUE_MAX + 50);
    }

    InternalData data_;
    uint8_t rx_buffers_[2][FRAME_SIZE];
    FastTopic<RemoteData>* fb_topic_;
    uint32_t last_rx_time_;
    uint32_t rx_count_;
    uint32_t frame_error_count_;
    uint8_t active_buffer_;

    uint16_t extractBits(const uint8_t* data, uint32_t startBit, uint8_t length) const {
        uint16_t result = 0;
        uint32_t currentByte = startBit / 8;
        uint8_t bitOffset = startBit % 8;

        for (uint8_t i = 0; i < length; i++) {
            uint8_t currentBit = (data[currentByte] >> bitOffset) & 0x01;
            result |= (currentBit << i);

            bitOffset++;
            if (bitOffset == 8) {
                bitOffset = 0;
                currentByte++;
            }
        }

        return result;
    }

    int16_t extract16Bits(const uint8_t low_byte, const uint8_t high_byte) const {
        return static_cast<int16_t>(low_byte | (high_byte << 8));
    }

    int16_t mapChannelValue(uint16_t value) const {
        if (value < CHANNEL_VALUE_MIN) return CHANNEL_VALUE_MIN;
        if (value > CHANNEL_VALUE_MAX) return CHANNEL_VALUE_MAX;
        return static_cast<int16_t>(value);
    }
};

}
}
