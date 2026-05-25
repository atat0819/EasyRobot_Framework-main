#pragma once

#include "EasyLog.hpp"
#include "FrameworkConfig.hpp"

#ifdef CMSIS_RTOS_V2
#include "cmsis_os2.h"
#else
#include "cmsis_os.h"
#endif

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "stm32f4xx_hal.h"
#include "usart.h"
}

namespace ER {

class LogTask {
public:
    static LogTask& instance() {
        static LogTask inst;
        return inst;
    }
    
    void init() {
        initialized_ = true;
        tx_busy_ = false;
    }
    
    void start() {
        if (!initialized_) return;
        
#ifdef CMSIS_RTOS_V2
        osThreadId_t tid = osThreadNew(log_task_func, this, &task_attrs_);
#else
        osThreadId tid = osThreadCreate(&thread_def_, this);
#endif
        if (tid == nullptr) {
            return;
        }
    }
    
    void process() {
        if (!initialized_) return;
        
        LogPacket pkt;
        while (EasyLog::instance().pop(pkt)) {
            char buf[256];
            EasyLog::instance().format_and_send(pkt, buf, sizeof(buf));
            send_uart(buf);
        }
    }
    
    uint32_t get_processed_count() const {
        return processed_count_;
    }
    
    void on_tx_complete() {
        tx_busy_ = false;
    }
    
    static constexpr size_t TASK_STACK_SIZE = ER_LOG_TASK_STACK_SIZE;

private:
    LogTask() : initialized_(false), processed_count_(0), tx_busy_(false) {
#ifdef CMSIS_RTOS_V2
        task_attrs_.name = "LogTask";
        task_attrs_.stack_size = TASK_STACK_SIZE;
        task_attrs_.priority = osPriorityBelowNormal;
#else
        thread_def_.name = const_cast<char*>("LogTask");
        thread_def_.stacksize = TASK_STACK_SIZE;
        thread_def_.tpriority = osPriorityBelowNormal;
        thread_def_.pthread = reinterpret_cast<os_pthread>(log_task_func);
#endif
    }
    
#ifdef CMSIS_RTOS_V2
    static void log_task_func(void* arg) {
#else
    static void log_task_func(void const* arg) {
#endif
        LogTask* self = static_cast<LogTask*>(const_cast<void*>(arg));
        
        while (true) {
            self->process();
            osDelay(5);
        }
    }
    
    void send_uart(const char* buf) {
        size_t len = 0;
        while (buf[len] != '\0' && len < 256) {
            len++;
        }
        
        if (len > 0) {
            if (tx_busy_) {
                HAL_UART_Transmit(&huart1, reinterpret_cast<const uint8_t*>(buf), len, 10);
            } else {
                tx_busy_ = true;
                HAL_UART_Transmit_DMA(&huart1, reinterpret_cast<const uint8_t*>(buf), len);
            }
            processed_count_++;
        }
    }
    
    bool initialized_;
    uint32_t processed_count_;
    volatile bool tx_busy_;
#ifdef CMSIS_RTOS_V2
    osThreadAttr_t task_attrs_{};
#else
    osThreadDef_t thread_def_;
#endif
};

inline void init_log_task() {
    LogTask::instance().init();
}

inline void start_log_task() {
    LogTask::instance().start();
}

inline void process_log() {
    LogTask::instance().process();
}

}
