#include "Scheduler.hpp"
#include "DWT.hpp"
#include "ModuleLifecycle.hpp"
#include "Watchdog.hpp"
#include "CANBus.hpp"
#include "robot_factory.hpp"
#include "hardware_pool.hpp"
#include <cstring>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {

Scheduler& Scheduler::get_instance() {
    static Scheduler instance;
    return instance;
}

}

extern "C" void er_scheduler_1khz_isr(void) {
    ER::Scheduler::get_instance().run_1khz_from_isr();
}

namespace ER {

void Scheduler::init() {
    for (size_t i = 0; i < NUM_FREQUENCY_GROUPS; ++i) {
        groups_[i].count = 0;
        groups_[i].frequency = static_cast<Frequency>(i);
    }
    
    DWTCounter::init();
}

void Scheduler::start() {
    init_modules();
    
    run_rtos_tasks();
}

void Scheduler::register_module(BaseModule* module) {
    if (!module) return;
    
    ISRSafeCriticalSection critical;
    
    const Frequency freq = module->get_info().frequency;
    const size_t group_idx = static_cast<size_t>(freq);
    
    if (group_idx >= NUM_FREQUENCY_GROUPS) return;
    
    ModuleGroup& group = groups_[group_idx];
    if (group.count < MAX_MODULES_PER_GROUP) {
        group.modules[group.count++] = module;
    }
}

void Scheduler::report_error(const ErrorInfo& error) {
    ISRSafeCriticalSection critical;
    
    size_t idx = error_write_idx_.load(std::memory_order_relaxed) % MAX_ERROR_HISTORY;
    error_history_[idx] = error;
    error_write_idx_.store((idx + 1) % MAX_ERROR_HISTORY, std::memory_order_relaxed);
    
    size_t cur = error_count_.load(std::memory_order_relaxed);
    if (cur < MAX_ERROR_HISTORY) {
        error_count_.store(cur + 1, std::memory_order_relaxed);
    }
    
    if (error.error_code != 0) {
        enter_safe_mode();
    }
}

uint32_t Scheduler::get_tick() const {
    return tick_.load(std::memory_order_relaxed);
}

void Scheduler::enter_safe_mode() {
    safe_mode_.store(true, std::memory_order_release);
}

void Scheduler::exit_safe_mode() {
    safe_mode_.store(false, std::memory_order_release);
    safe_mode_stopped_ = false;
}

void Scheduler::run_1khz_from_isr() {
    run_1khz_loop();
    Generated::run_1khz();
}

void Scheduler::stop_all_modules_local() {
    for (size_t i = 0; i < NUM_FREQUENCY_GROUPS; ++i) {
        ModuleGroup& group = groups_[i];
        for (size_t j = 0; j < group.count; ++j) {
            if (group.modules[j] && group.modules[j]->is_running()) {
                group.modules[j]->transition_to(ModuleState::STOPPED);
                group.modules[j]->on_stop();
            }
        }
    }
}

void Scheduler::init_modules() {
    for (size_t i = 0; i < NUM_FREQUENCY_GROUPS; ++i) {
        ModuleGroup& group = groups_[i];
        for (size_t j = 0; j < group.count; ++j) {
            if (group.modules[j]) {
                bool success = group.modules[j]->on_init();
                if (success) {
                    group.modules[j]->transition_to(ModuleState::RUNNING);
                } else {
                    group.modules[j]->transition_to(ModuleState::ERROR);
                }
            }
        }
    }
}

void Scheduler::run_1khz_loop() {
    tick_.fetch_add(1, std::memory_order_relaxed);
    
    if (safe_mode_.load(std::memory_order_acquire)) {
        if (!safe_mode_stopped_) {
            stop_all_modules_local();
            safe_mode_stopped_ = true;
        }
        return;
    }
    
    if (pre_update_hook_) {
        pre_update_hook_();
    }
    
    ModuleGroup& group = groups_[static_cast<size_t>(Frequency::Freq_1000Hz)];
    for (size_t i = 0; i < group.count; ++i) {
        BaseModule* module = group.modules[i];
        if (module && module->is_running()) {
            CycleTimer timer;
            
            module->on_update();
            
            uint32_t timeout_cycles = SystemCoreClock / 1000;
            if (timer.elapsed_cycles() > timeout_cycles) {
                module->report_error(0x01, "1kHz loop timeout");
            }
        }
    }
    
    if (post_update_hook_) {
        post_update_hook_();
    }
    
    HardwarePool::flush_all_can();
    
    Generated::tick_telemetry();
    
    extern CAN_HandleTypeDef hcan1;
    extern CAN_HandleTypeDef hcan2;
    if (auto* can1 = CAN_Bus::get_instance(&::hcan1)) {
        can1->process_rx_queue();
    }
    if (auto* can2 = CAN_Bus::get_instance(&::hcan2)) {
        can2->process_rx_queue();
    }

    Generated::tick_can_bridge();
    
    UART_DMA_Node::for_each([](UART_DMA_Node* uart) {
        uart->process_rx_queue();
    });
}

void Scheduler::run_rtos_tasks() {

    xTaskCreate(
        task_500hz,
        "ER_500Hz",
        STACK_500HZ,
        this,
        5,
        &task_500hz_handle_
    );

    xTaskCreate(
        task_100hz,
        "ER_100Hz",
        STACK_100HZ,
        this,
        4,
        &task_100hz_handle_
    );

    xTaskCreate(
        task_50hz,
        "ER_50Hz",
        STACK_50HZ,
        this,
        3,
        &task_50hz_handle_
    );

    xTaskCreate(
        task_10hz,
        "ER_10Hz",
        STACK_10HZ,
        this,
        2,
        &task_10hz_handle_
    );

    xTaskCreate(
        task_1hz,
        "ER_1Hz",
        STACK_1HZ,
        this,
        1,
        &task_1hz_handle_
    );
}

void Scheduler::task_500hz(void* arg) {
    Scheduler* sched = static_cast<Scheduler*>(arg);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(2));

        if (sched->is_safe_mode()) continue;

        ModuleGroup& group = sched->groups_[static_cast<size_t>(Frequency::Freq_500Hz)];
        for (size_t i = 0; i < group.count; ++i) {
            BaseModule* module = group.modules[i];
            if (module && module->is_running()) {
                CycleTimer timer;

                module->on_update();

                uint32_t timeout_cycles = SystemCoreClock / 500;
                if (timer.elapsed_cycles() > timeout_cycles) {
                    module->report_error(0x04, "500Hz loop timeout");
                }
            }
        }

        // 更新Generated模块（GM6020等，频率500Hz）
        Generated::run_500hz();
    }
}

void Scheduler::task_100hz(void* arg) {
    Scheduler* sched = static_cast<Scheduler*>(arg);
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (true) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(10));
        
        if (sched->is_safe_mode()) continue;

        ModuleGroup& group = sched->groups_[static_cast<size_t>(Frequency::Freq_100Hz)];
        for (size_t i = 0; i < group.count; ++i) {
            BaseModule* module = group.modules[i];
            if (module && module->is_running()) {
                CycleTimer timer;
                
                module->on_update();
                
                uint32_t timeout_cycles = SystemCoreClock / 100;
                if (timer.elapsed_cycles() > timeout_cycles) {
                    module->report_error(0x02, "100Hz loop timeout");
                }
            }
        }
        
        Generated::tick_uart_bridge();
    }
}

void Scheduler::task_50hz(void* arg) {
    Scheduler* sched = static_cast<Scheduler*>(arg);
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (true) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(20));
        
        if (sched->is_safe_mode()) continue;

        ModuleGroup& group = sched->groups_[static_cast<size_t>(Frequency::Freq_50Hz)];
        for (size_t i = 0; i < group.count; ++i) {
            BaseModule* module = group.modules[i];
            if (module && module->is_running()) {
                CycleTimer timer;
                
                module->on_update();
                
                uint32_t timeout_cycles = SystemCoreClock / 50;
                if (timer.elapsed_cycles() > timeout_cycles) {
                    module->report_error(0x05, "50Hz loop timeout");
                }
            }
        }
        
        Generated::run_50hz();
    }
}

void Scheduler::task_10hz(void* arg) {
    Scheduler* sched = static_cast<Scheduler*>(arg);
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (true) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(100));
        
        if (sched->is_safe_mode()) {
            feed_watchdog();
            continue;
        }

        ModuleGroup& group = sched->groups_[static_cast<size_t>(Frequency::Freq_10Hz)];
        for (size_t i = 0; i < group.count; ++i) {
            BaseModule* module = group.modules[i];
            if (module && module->is_running()) {
                CycleTimer timer;
                
                module->on_update();
                
                uint32_t timeout_cycles = SystemCoreClock / 10;
                if (timer.elapsed_cycles() > timeout_cycles) {
                    module->report_error(0x03, "10Hz loop timeout");
                }
            }
        }
        
        feed_watchdog();
    }
}

void Scheduler::task_1hz(void* arg) {
    Scheduler* sched = static_cast<Scheduler*>(arg);
    TickType_t last_wake_time = xTaskGetTickCount();
    
    while (true) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(1000));
        
        if (sched->is_safe_mode()) continue;

        ModuleGroup& group = sched->groups_[static_cast<size_t>(Frequency::Freq_1Hz)];
        for (size_t i = 0; i < group.count; ++i) {
            BaseModule* module = group.modules[i];
            if (module && module->is_running()) {
                CycleTimer timer;
                
                module->on_update();
                
                uint32_t timeout_cycles = SystemCoreClock / 1;
                if (timer.elapsed_cycles() > timeout_cycles) {
                    module->report_error(0x06, "1Hz loop timeout");
                }
            }
        }
    }
}

}
