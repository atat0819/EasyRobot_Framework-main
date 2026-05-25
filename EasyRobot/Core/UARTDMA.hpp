#pragma once

#include "HardwareRegistry.hpp"
#include "EventTypes.hpp"
#include "LockFreeEventQueue.hpp"
#include "DWT.hpp"
#include "Types.hpp"
#include "FrameworkConfig.hpp"
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <atomic>

extern "C" {
#include "stm32f4xx_hal.h"
#include "usart.h"
}

namespace ER {

class UART_DMA_Node : public HardwareRegistry<UART_HandleTypeDef*, UART_DMA_Node, ER_UART_DMA_MAX_INSTANCES> {
public:
    static constexpr size_t RX_BUF_SIZE = ER_UART_RX_BUF_SIZE;
    static constexpr size_t RX_QUEUE_SIZE = ER_UART_RX_QUEUE_SIZE;
    
    struct RxPacket {
        uint8_t data[RX_BUF_SIZE];
        size_t len;
    };
    
    using RxCallback = void(*)(const uint8_t* data, size_t len);
    
    UART_DMA_Node(UART_HandleTypeDef* huart, const char* name)
        : huart_(huart)
        , name_(name)
        , rx_len_(0)
        , callback_(nullptr)
        , event_type_(EventType::NONE)
        , active_buffer_(0)
        , rx_queue_head_(0)
        , rx_queue_tail_(0)
    {
        register_instance(huart, this);
    }
    
    void start_receive() {
        __HAL_UART_ENABLE_IT(huart_, UART_IT_IDLE);
        active_buffer_.store(0, std::memory_order_release);
        HAL_UART_Receive_DMA(huart_, rx_buffers_[0], RX_BUF_SIZE);
    }
    
    void set_callback(RxCallback cb) {
        callback_ = cb;
    }
    
    void set_event_type(EventType type) {
        event_type_ = type;
    }
    
    void on_idle_isr() {
        __HAL_UART_CLEAR_IDLEFLAG(huart_);
        
        HAL_UART_DMAStop(huart_);
        
        size_t len = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart_->hdmarx);
        
        if (len > 0 && len <= RX_BUF_SIZE) {
            rx_len_ = len;
            
            uint8_t completed = active_buffer_.load(std::memory_order_acquire);
            
            uint32_t current_head = rx_queue_head_.load(std::memory_order_relaxed);
            uint32_t next_head = (current_head + 1) % RX_QUEUE_SIZE;
            uint32_t current_tail = rx_queue_tail_.load(std::memory_order_acquire);
            
            if (next_head != current_tail) {
                memcpy(rx_queue_[current_head].data, rx_buffers_[completed], len);
                rx_queue_[current_head].len = len;
                rx_queue_head_.store(next_head, std::memory_order_release);
            }
            
            uint8_t next_buffer = 1 - completed;
            active_buffer_.store(next_buffer, std::memory_order_release);
            HAL_UART_Receive_DMA(huart_, rx_buffers_[next_buffer], RX_BUF_SIZE);
            
            if (event_type_ != EventType::NONE) {
                emit_uart_event();
            }
        } else {
            uint8_t cur = active_buffer_.load(std::memory_order_acquire);
            HAL_UART_Receive_DMA(huart_, rx_buffers_[cur], RX_BUF_SIZE);
        }
    }
    
    void process_rx_queue() {
        while (true) {
            uint32_t current_tail = rx_queue_tail_.load(std::memory_order_relaxed);
            uint32_t current_head = rx_queue_head_.load(std::memory_order_acquire);
            
            if (current_head == current_tail) {
                break;
            }
            
            if (callback_) {
                callback_(rx_queue_[current_tail].data, rx_queue_[current_tail].len);
            }
            
            uint32_t next_tail = (current_tail + 1) % RX_QUEUE_SIZE;
            rx_queue_tail_.store(next_tail, std::memory_order_release);
        }
    }
    
    bool send_dma(const uint8_t* data, size_t len) {
        uint32_t timeout = HAL_GetTick() + 5;
        while (huart_->gState != HAL_UART_STATE_READY) {
            if (HAL_GetTick() > timeout) {
                return false;
            }
        }
        HAL_UART_Transmit_DMA(huart_, const_cast<uint8_t*>(data), len);
        
        uint32_t wait_timeout = HAL_GetTick() + 10;
        while (huart_->gState != HAL_UART_STATE_READY) {
            if (HAL_GetTick() > wait_timeout) {
                return false;
            }
        }
        return true;
    }
    
    bool is_tx_ready() const {
        return huart_->gState == HAL_UART_STATE_READY;
    }
    
    bool send_blocking(const uint8_t* data, size_t len, uint32_t timeout_ms = 100) {
        HAL_StatusTypeDef status = HAL_UART_Transmit(huart_, 
            const_cast<uint8_t*>(data), len, timeout_ms);
        return status == HAL_OK;
    }
    
    UART_HandleTypeDef* get_handle() const { return huart_; }
    const char* get_name() const { return name_; }
    size_t get_rx_len() const { return rx_len_; }

private:
    void emit_uart_event() {
        EventPacket pkt;
        pkt.type = event_type_;
        pkt.timestamp = DWTCounter::get_us();
        get_event_queue().push_from_isr(pkt);
    }
    
    UART_HandleTypeDef* huart_;
    const char* name_;
    
    uint8_t rx_buffers_[2][RX_BUF_SIZE];
    size_t rx_len_;
    
    RxCallback callback_;
    EventType event_type_;
    std::atomic<uint8_t> active_buffer_;
    
    RxPacket rx_queue_[RX_QUEUE_SIZE];
    std::atomic<uint32_t> rx_queue_head_;
    std::atomic<uint32_t> rx_queue_tail_;
};

}
