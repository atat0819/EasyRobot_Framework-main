#ifndef HI12_IMU_TEST_HPP
#define HI12_IMU_TEST_HPP

#include "HI12_IMU.hpp"
#include "topics.hpp"

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "dma.h"
#undef LOG_TAG
#define LOG_TAG "HI12_Test"
#include "../Core/EasyLog.hpp"

}

namespace ER {
namespace Tests {

class HI12_IMU_Test {
private:
    Drivers::HI12_IMU* imu_;
    uint8_t rx_buffer_[82];
    osTimerId_t timer_handle_;
    uint32_t loop_count_;
    
    HI12_IMU_Test() : imu_(nullptr), timer_handle_(nullptr), loop_count_(0) {
        memset(rx_buffer_, 0, sizeof(rx_buffer_));
    }
    
    HI12_IMU_Test(const HI12_IMU_Test&) = delete;
    HI12_IMU_Test& operator=(const HI12_IMU_Test&) = delete;
    
    static void timerCallback(void* arg) {
        auto* test = static_cast<HI12_IMU_Test*>(arg);
        test->run();
    }
    
    void run() {
        loop_count_++;
        
        if (loop_count_ % 100 == 0) {
            if (imu_ && imu_->isConnected()) {
                LOG_I("[HI12] Connected");
            } else {
                LOG_W("[HI12] Not connected");
            }
        }
    }

public:
    static HI12_IMU_Test& instance() {
        static HI12_IMU_Test inst;
        return inst;
    }
    
    void init() {
        static Drivers::HI12_IMU imu_instance("HI12", Frequency::Freq_1000Hz, TopicId::INVALID);
        imu_ = &imu_instance;
        imu_->on_init();
        
        LOG_I("[HI12_TEST] Initializing USART1 with DMA...");
        
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer_, sizeof(rx_buffer_));
        
        LOG_I("[HI12_TEST] USART1 DMA receive started");
        
        osTimerAttr_t timer_attr = {
            .name = "HI12_Timer"
        };
        
        timer_handle_ = osTimerNew(timerCallback, osTimerPeriodic, this, &timer_attr);
        if (timer_handle_) {
            osTimerStart(timer_handle_, 10);
            LOG_I("[HI12_TEST] 100Hz timer started");
        }
    }
    
    void onDataReceived(uint16_t size) {
        if (imu_ != nullptr) {
            imu_->parseData(rx_buffer_, sizeof(rx_buffer_));
        }
        
        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer_, sizeof(rx_buffer_));
    }
    
    uint8_t* getRxBuffer() { return rx_buffer_; }
    Drivers::HI12_IMU* getIMU() { return imu_; }
};

}
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
    if (huart->Instance == USART1) {
        ER::Tests::HI12_IMU_Test::instance().onDataReceived(size);
    }
}

#endif
