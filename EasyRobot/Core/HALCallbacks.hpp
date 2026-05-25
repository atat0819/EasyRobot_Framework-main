#pragma once

#include "CANBus.hpp"
#include "UARTDMA.hpp"
#include "HardwareRegistry.hpp"
#include "FrameworkConfig.hpp"

namespace ER {

class DT7_Remote_Base {
public:
    virtual ~DT7_Remote_Base() = default;
    virtual void on_idle_isr() = 0;
    virtual uint8_t* getRxBuffer() = 0;
};

template<size_t MaxInstances = ER_REMOTE_MAX_INSTANCES>
using DT7_Remote_Registry = HardwareRegistry<USART_TypeDef*, DT7_Remote_Base, MaxInstances>;

class HI12_IMU_Base {
public:
    virtual ~HI12_IMU_Base() = default;
    virtual void on_idle_isr() = 0;
    virtual uint8_t* getRxBuffer() = 0;
};

template<size_t MaxInstances = ER_IMU_MAX_INSTANCES>
using HI12_IMU_Registry = HardwareRegistry<USART_TypeDef*, HI12_IMU_Base, MaxInstances>;

class HI14_IMU_Base {
public:
    virtual ~HI14_IMU_Base() = default;
    virtual void on_rx_complete_isr() = 0;
    virtual void on_idle_isr() = 0;
    virtual uint8_t* getRxBuffer() = 0;
};

template<size_t MaxInstances = ER_IMU_MAX_INSTANCES>
using HI14_IMU_Registry = HardwareRegistry<USART_TypeDef*, HI14_IMU_Base, MaxInstances>;

namespace HALBridge {

inline void can_rx_fifo0_callback(CAN_HandleTypeDef *hcan) {
    CAN_Bus* bus = CAN_Bus::get_instance(hcan);
    if (bus) {
        bus->on_rx_fifo0_isr();
    }
}

inline void can_rx_fifo1_callback(CAN_HandleTypeDef *hcan) {
    CAN_Bus* bus = CAN_Bus::get_instance(hcan);
    if (bus) {
        bus->on_rx_fifo1_isr();
    }
}

inline void uart_idle_check(UART_HandleTypeDef *huart) {
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        
        UART_DMA_Node* node = UART_DMA_Node::get_instance(huart);
        if (node) {
            node->on_idle_isr();
        }
        
        DT7_Remote_Base* dt7 = DT7_Remote_Registry<>::get_instance(huart->Instance);
        if (dt7) {
            dt7->on_idle_isr();
        }
        
        HI12_IMU_Base* imu12 = HI12_IMU_Registry<>::get_instance(huart->Instance);
        if (imu12) {
            imu12->on_idle_isr();
        }
    }
}

inline void uart_rx_complete(UART_HandleTypeDef *huart) {
    HI14_IMU_Base* imu14 = HI14_IMU_Registry<>::get_instance(huart->Instance);
    if (imu14) {
        imu14->on_rx_complete_isr();
    }
}

}
}

extern "C" {

void er_uart_idle_check(UART_HandleTypeDef *huart);
void er_uart_rx_complete(UART_HandleTypeDef *huart);
void er_can_rx_fifo0_callback(CAN_HandleTypeDef *hcan);
void er_can_rx_fifo1_callback(CAN_HandleTypeDef *hcan);
void er_print_motor_angles(void);
void er_print_remote_data(void);
void er_print_imu_data(void);

}
