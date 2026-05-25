#pragma once

#undef LOG_TAG
#define LOG_TAG "CAN_Bus"

#include "HardwareRegistry.hpp"
#include "CANDevice.hpp"
#include "Types.hpp"
#include "FrameworkConfig.hpp"
#include "EasyLog.hpp"
#include <cstdint>
#include <cstddef>
#include <atomic>

extern "C" {
#include "stm32f4xx_hal.h"
#include "can.h"
}

namespace ER {

struct CANFrame {
    uint32_t id;
    uint8_t data[8];
    uint32_t len;
    uint32_t timestamp;
};

class CAN_Bus : public HardwareRegistry<CAN_HandleTypeDef*, CAN_Bus, ER_CAN_BUS_MAX_INSTANCES> {
public:
    static constexpr size_t MAX_DEVICES = ER_CAN_MAX_DEVICES;
    static constexpr size_t RX_QUEUE_SIZE = ER_CAN_RX_QUEUE_SIZE;
    
    CAN_Bus(CAN_HandleTypeDef* hcan, const char* name)
        : hcan_(hcan)
        , name_(name)
        , device_count_(0)
        , rx_head_(0)
        , rx_tail_(0)
    {
        LOG_D("Constructor called for %s", name);
        
        LOG_D("Registering instance...");
        register_instance(hcan, this);
        LOG_D("Instance registered");
        
        LOG_D("Starting CAN...");
        
        if (hcan->State == HAL_CAN_STATE_READY) {
            LOG_D("CAN already initialized, starting...");
            HAL_StatusTypeDef status = HAL_CAN_Start(hcan);
            if (status != HAL_OK) {
                LOG_E("HAL_CAN_Start failed: %d", status);
                return;
            }
        } else if (hcan->State == HAL_CAN_STATE_LISTENING) {
            LOG_D("CAN already started");
        } else {
            LOG_E("CAN state: %d, cannot start", hcan->State);
            return;
        }
        
        LOG_D("CAN started successfully");
        
        LOG_D("Activating notifications...");
        HAL_StatusTypeDef status = HAL_CAN_ActivateNotification(hcan, 
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING);
        if (status != HAL_OK) {
            LOG_E("HAL_CAN_ActivateNotification failed: %d", status);
            return;
        }
        LOG_D("Notifications activated successfully");
        
        LOG_I("%s initialized successfully", name);
    }
    
    void attach_device(uint32_t rx_id, CAN_Device* device) {
        if (device_count_ < MAX_DEVICES) {
            rx_ids_[device_count_] = rx_id;
            devices_[device_count_] = device;
            device_count_++;
        }
    }
    
    bool send(uint32_t std_id, const uint8_t* data, uint32_t len) {
        CAN_TxHeaderTypeDef tx_header;
        tx_header.StdId = std_id;
        tx_header.ExtId = 0;
        tx_header.IDE = CAN_ID_STD;
        tx_header.RTR = CAN_RTR_DATA;
        tx_header.DLC = len;
        tx_header.TransmitGlobalTime = DISABLE;
        
        uint32_t mailbox;
        return HAL_CAN_AddTxMessage(hcan_, &tx_header, 
                                     const_cast<uint8_t*>(data), &mailbox) == HAL_OK;
    }
    
    bool send_ext(uint32_t ext_id, const uint8_t* data, uint32_t len) {
        CAN_TxHeaderTypeDef tx_header;
        tx_header.StdId = 0;
        tx_header.ExtId = ext_id;
        tx_header.IDE = CAN_ID_EXT;
        tx_header.RTR = CAN_RTR_DATA;
        tx_header.DLC = len;
        tx_header.TransmitGlobalTime = DISABLE;
        
        uint32_t mailbox;
        return HAL_CAN_AddTxMessage(hcan_, &tx_header, 
                                     const_cast<uint8_t*>(data), &mailbox) == HAL_OK;
    }
    
    bool send_no_wait(uint32_t std_id, const uint8_t* data, uint32_t len) {
        CAN_TxHeaderTypeDef tx_header;
        tx_header.StdId = std_id;
        tx_header.ExtId = 0;
        tx_header.IDE = CAN_ID_STD;
        tx_header.RTR = CAN_RTR_DATA;
        tx_header.DLC = len;
        tx_header.TransmitGlobalTime = DISABLE;
        
        uint32_t mailbox;
        return HAL_CAN_AddTxMessage(hcan_, &tx_header, 
                                     const_cast<uint8_t*>(data), &mailbox) == HAL_OK;
    }
    
    void aggregate_set(uint32_t can_id, uint8_t index, int16_t value) {
        AggregateBuffer* buf = get_aggregate_buffer(can_id);
        if (buf) {
            ISRSafeCriticalSection critical;
            buf->data[index] = value & 0xFF;
            buf->data[index + 1] = (value >> 8) & 0xFF;
            buf->dirty = true;
        }
    }
    
    void flush_aggregate(uint32_t can_id) {
        AggregateBuffer* buf = get_aggregate_buffer(can_id);
        if (buf && buf->dirty) {
            ISRSafeCriticalSection critical;
            send_no_wait(can_id, buf->data, 8);
            buf->dirty = false;
        }
    }
    
    void on_rx_fifo0_isr() {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        
        while (HAL_CAN_GetRxFifoFillLevel(hcan_, CAN_RX_FIFO0) > 0) {
            if (HAL_CAN_GetRxMessage(hcan_, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
                push_rx_frame(rx_header.StdId, rx_data, rx_header.DLC);
            }
        }
    }
    
    void on_rx_fifo1_isr() {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        
        while (HAL_CAN_GetRxFifoFillLevel(hcan_, CAN_RX_FIFO1) > 0) {
            if (HAL_CAN_GetRxMessage(hcan_, CAN_RX_FIFO1, &rx_header, rx_data) == HAL_OK) {
                push_rx_frame(rx_header.StdId, rx_data, rx_header.DLC);
            }
        }
    }
    
    void process_rx_queue() {
        CANFrame frame;
        while (pop_rx_frame(frame)) {
            for (uint32_t i = 0; i < device_count_; i++) {
                if (rx_ids_[i] == frame.id) {
                    if (devices_[i]) {
                        devices_[i]->on_can_rx(frame.data, frame.len);
                    }
                    break;
                }
            }
        }
    }
    
    const char* get_name() const { return name_; }
    CAN_HandleTypeDef* get_handle() const { return hcan_; }
    
private:
    struct AggregateBuffer {
        uint8_t data[8] = {0};
        bool dirty = false;
    };
    
    void push_rx_frame(uint32_t id, const uint8_t* data, uint32_t len) {
        uint32_t current_head = rx_head_.load(std::memory_order_relaxed);
        uint32_t next_head = (current_head + 1) % RX_QUEUE_SIZE;
        uint32_t current_tail = rx_tail_.load(std::memory_order_acquire);
        
        if (next_head != current_tail) {
            rx_queue_[current_head].id = id;
            rx_queue_[current_head].len = len > 8 ? 8 : len;
            for (uint32_t i = 0; i < rx_queue_[current_head].len; i++) {
                rx_queue_[current_head].data[i] = data[i];
            }
            rx_queue_[current_head].timestamp = HAL_GetTick();
            rx_head_.store(next_head, std::memory_order_release);
        }
    }
    
    bool pop_rx_frame(CANFrame& frame) {
        uint32_t current_tail = rx_tail_.load(std::memory_order_relaxed);
        uint32_t current_head = rx_head_.load(std::memory_order_acquire);
        
        if (current_head == current_tail) {
            return false;
        }
        frame = rx_queue_[current_tail];
        rx_tail_.store((current_tail + 1) % RX_QUEUE_SIZE, std::memory_order_release);
        return true;
    }
    
    AggregateBuffer* get_aggregate_buffer(uint32_t can_id) {
        if (can_id == 0x200) return &buffer_0x200_;
        if (can_id == 0x1FF) return &buffer_0x1FF_;
        if (can_id == 0x2FF) return &buffer_0x2FF_;
        
        return nullptr;
    }
    
    CAN_HandleTypeDef* hcan_;
    const char* name_;
    uint32_t device_count_;
    CAN_Device* devices_[MAX_DEVICES];
    uint32_t rx_ids_[MAX_DEVICES];
    
    CANFrame rx_queue_[RX_QUEUE_SIZE];
    std::atomic<uint32_t> rx_head_;
    std::atomic<uint32_t> rx_tail_;
    
    AggregateBuffer buffer_0x200_;
    AggregateBuffer buffer_0x1FF_;
    AggregateBuffer buffer_0x2FF_;
};

}
