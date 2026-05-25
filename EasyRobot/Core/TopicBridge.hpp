#pragma once

#undef LOG_TAG
#define LOG_TAG "Bridge"

#include "../Core/FastTopic.hpp"
#include "../Core/CANBus.hpp"
#include "../Core/CANDevice.hpp"
#include "../Core/EasyLog.hpp"
#include "FrameworkConfig.hpp"
#include <cstring>
#include <cstddef>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Bridge {

namespace CAN_MFP {

static constexpr uint8_t MAGIC = ER_BRIDGE_MAGIC;
static constexpr size_t HEADER_PAYLOAD = ER_BRIDGE_HEADER_PAYLOAD;
static constexpr size_t FRAME_PAYLOAD = ER_BRIDGE_FRAME_PAYLOAD;

template<size_t DATA_SIZE>
constexpr size_t calc_data_frame_count() {
    static_assert(DATA_SIZE > 8, "Single frame data should not use multi-frame protocol");
    return (DATA_SIZE - HEADER_PAYLOAD + FRAME_PAYLOAD - 1) / FRAME_PAYLOAD;
}

}

template<typename T>
class CAN_TopicExporter {
    static_assert(std::is_trivially_copyable<T>::value, "CAN Exporter requires trivially copyable type");

    static constexpr size_t DATA_SIZE = sizeof(T);
    static constexpr bool IS_MULTI_FRAME = (DATA_SIZE > 8);

public:
    CAN_TopicExporter(FastTopic<T>* topic, CAN_Bus* bus, uint32_t can_id, uint32_t interval_ms = 10, uint32_t initial_delay_ms = 0)
        : topic_(topic)
        , bus_(bus)
        , export_can_id_(can_id)
        , last_publish_count_(0)
        , sending_(false)
        , next_frame_(0)
        , interval_ms_(interval_ms)
        , initial_delay_ms_(initial_delay_ms)
        , last_send_time_(0)
        , initialized_(false)
    {}

    void tick() {
        if (!topic_ || !bus_) return;
        
        uint32_t now = HAL_GetTick();
        
        if (!initialized_) {
            last_send_time_ = now + initial_delay_ms_;
            initialized_ = true;
        }
        
        if (sending_) {
            tick_multi_frame();
            return;
        }
        
        if (now < last_send_time_ || (now - last_send_time_ < interval_ms_)) {
            return;
        }

        if constexpr (!IS_MULTI_FRAME) {
            T data = topic_->read();
            uint8_t payload[8] = {0};
            memcpy(payload, &data, DATA_SIZE);
            if (bus_->send_no_wait(export_can_id_, payload, 8)) {
                last_publish_count_++;
                last_send_time_ = HAL_GetTick();
            }
        } else {
            tick_multi_frame();
        }
    }

    uint32_t get_can_id() const { return export_can_id_; }
    CAN_Bus* get_bus() const { return bus_; }
    uint32_t get_publish_count() const { return last_publish_count_; }

private:
    void tick_multi_frame() {
        if (!sending_) {
            current_data_ = topic_->read();
            memcpy(raw_bytes_, &current_data_, DATA_SIZE);
            sending_ = true;
            next_frame_ = 0;
        }

        if (next_frame_ == 0) {
            uint8_t frame[8];
            frame[0] = CAN_MFP::MAGIC;
            frame[1] = static_cast<uint8_t>(DATA_SIZE);
            frame[2] = static_cast<uint8_t>(CAN_MFP::calc_data_frame_count<DATA_SIZE>());
            memcpy(&frame[3], raw_bytes_, CAN_MFP::HEADER_PAYLOAD);
            if (bus_->send_no_wait(export_can_id_, frame, 8)) {
                next_frame_ = 1;
            }
        } else {
            size_t i = next_frame_ - 1;
            size_t offset = CAN_MFP::HEADER_PAYLOAD + i * CAN_MFP::FRAME_PAYLOAD;
            size_t remaining = DATA_SIZE - offset;
            size_t copy_len = remaining < CAN_MFP::FRAME_PAYLOAD ? remaining : CAN_MFP::FRAME_PAYLOAD;

            uint8_t frame[8] = {0};
            frame[0] = static_cast<uint8_t>(next_frame_);
            memcpy(&frame[1], &raw_bytes_[offset], copy_len);

            if (bus_->send_no_wait(export_can_id_, frame, 8)) {
                next_frame_++;
                if (next_frame_ > CAN_MFP::calc_data_frame_count<DATA_SIZE>()) {
                    sending_ = false;
                    last_publish_count_++;
                    last_send_time_ = HAL_GetTick();
                }
            }
        }
    }

    FastTopic<T>* topic_;
    CAN_Bus* bus_;
    uint32_t export_can_id_;
    uint32_t last_publish_count_;

    T current_data_;
    uint8_t raw_bytes_[IS_MULTI_FRAME ? DATA_SIZE : 1];
    bool sending_;
    size_t next_frame_;
    uint32_t interval_ms_;
    uint32_t initial_delay_ms_;
    uint32_t last_send_time_;
    bool initialized_;
};

template<typename T>
class CAN_TopicImporter : public CAN_Device {
    static_assert(std::is_trivially_copyable<T>::value, "CAN Importer requires trivially copyable type");

    static constexpr size_t DATA_SIZE = sizeof(T);
    static constexpr bool IS_MULTI_FRAME = (DATA_SIZE > 8);

public:
    CAN_TopicImporter(FastTopic<T>* topic, CAN_Bus* bus, uint32_t can_id)
        : CAN_Device(bus, can_id)
        , topic_(topic)
        , last_rx_time_(0)
        , rx_count_(0)
        , expected_frames_(0)
        , received_frames_(0)
    {
        if (bus) {
            bus->attach_device(can_id, this);
        }
    }

    void on_can_rx(uint8_t* data, uint32_t len) override {
        if (!topic_ || len < 1) return;

        if constexpr (!IS_MULTI_FRAME) {
            if (len < DATA_SIZE) return;
            T received;
            memcpy(&received, data, DATA_SIZE);
            received.timestamp = HAL_GetTick();
            topic_->publish(received);
            last_rx_time_ = HAL_GetTick();
            rx_count_++;
        } else {
            handle_multi_frame_rx(data, len);
        }
    }

    bool is_online(uint32_t timeout_ms = 500) const {
        if (last_rx_time_ == 0) return false;
        return (HAL_GetTick() - last_rx_time_) < timeout_ms;
    }

    uint32_t get_rx_count() const { return rx_count_; }

private:
    void handle_multi_frame_rx(uint8_t* data, uint32_t len) {
        if (data[0] == CAN_MFP::MAGIC) {
            if (len < 3) return;

            uint8_t total_size = data[1];
            expected_frames_ = data[2];
            received_frames_ = 0;

            size_t copy_len = CAN_MFP::HEADER_PAYLOAD < total_size
                              ? CAN_MFP::HEADER_PAYLOAD : total_size;
            if (len < 3 + copy_len) return;

            memset(rx_buffer_, 0, DATA_SIZE);
            memcpy(rx_buffer_, &data[3], copy_len);
            last_rx_time_ = HAL_GetTick();
            
            static uint32_t header_log_counter = 0;
            header_log_counter++;
            if (header_log_counter % 100 == 0) {
                LOG_D("[CAN_IMP] ID:0x%03X header: size=%d frames=%d",
                    CAN_Device::get_can_id(), total_size, expected_frames_);
            }
        } else if (expected_frames_ > 0 && data[0] >= 1 && data[0] <= expected_frames_) {
            uint8_t frame_idx = data[0];
            size_t expected_offset = CAN_MFP::HEADER_PAYLOAD + (frame_idx - 1) * CAN_MFP::FRAME_PAYLOAD;
            size_t remaining = DATA_SIZE - expected_offset;
            size_t copy_len = remaining < CAN_MFP::FRAME_PAYLOAD ? remaining : CAN_MFP::FRAME_PAYLOAD;

            if (len < 1 + copy_len) return;
            if (expected_offset + copy_len > DATA_SIZE) return;

            memcpy(&rx_buffer_[expected_offset], &data[1], copy_len);
            received_frames_++;
            last_rx_time_ = HAL_GetTick();

            if (received_frames_ == expected_frames_) {
                T result;
                memcpy(&result, rx_buffer_, DATA_SIZE);
                result.timestamp = HAL_GetTick();
                topic_->publish(result);
                rx_count_++;
                expected_frames_ = 0;
                received_frames_ = 0;
            }
        }
    }

    FastTopic<T>* topic_;
    uint32_t last_rx_time_;
    uint32_t rx_count_;

    uint8_t rx_buffer_[IS_MULTI_FRAME ? DATA_SIZE : 1];
    uint8_t expected_frames_;
    uint8_t received_frames_;
};

}
}
