#pragma once

#include "Types.hpp"
#include "BaseModule.hpp"
#include "FastTopic.hpp"
#include "DWT.hpp"
#include "FrameworkConfig.hpp"
#include <array>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
}

namespace ER {

class Scheduler {
public:
    static Scheduler& get_instance();

    void init();
    void start();
    void register_module(BaseModule* module);
    void report_error(const ErrorInfo& error);
    void run_1khz_from_isr();

    uint32_t get_tick() const;
    bool is_safe_mode() const { return safe_mode_.load(std::memory_order_acquire); }
    void enter_safe_mode();
    void exit_safe_mode();
    
    const ErrorInfo* get_error_history(size_t& count) const {
        count = error_count_.load(std::memory_order_acquire);
        return error_history_;
    }

    using HookFunction = void(*)();
    void set_pre_update_hook(HookFunction hook) { pre_update_hook_ = hook; }
    void set_post_update_hook(HookFunction hook) { post_update_hook_ = hook; }

    static constexpr size_t MAX_MODULES_PER_GROUP = ER_SCHEDULER_MAX_MODULES_PER_GROUP;
    static constexpr size_t NUM_FREQUENCY_GROUPS = ER_SCHEDULER_NUM_FREQUENCY_GROUPS;
    
    static constexpr size_t STACK_500HZ = ER_TASK_STACK_500HZ;
    static constexpr size_t STACK_100HZ = ER_TASK_STACK_100HZ;
    static constexpr size_t STACK_50HZ = ER_TASK_STACK_50HZ;
    static constexpr size_t STACK_10HZ = ER_TASK_STACK_10HZ;
    static constexpr size_t STACK_1HZ = ER_TASK_STACK_1HZ;

private:
    Scheduler() = default;
    ~Scheduler() = default;

    void init_modules();
    void run_1khz_loop();
    void run_rtos_tasks();
    void stop_all_modules_local();
    
    static void task_500hz(void* arg);
    static void task_100hz(void* arg);
    static void task_50hz(void* arg);
    static void task_10hz(void* arg);
    static void task_1hz(void* arg);

    struct ModuleGroup {
        BaseModule* modules[MAX_MODULES_PER_GROUP];
        size_t count = 0;
        Frequency frequency;
    };

    std::array<ModuleGroup, NUM_FREQUENCY_GROUPS> groups_;
    std::atomic<bool> safe_mode_{false};
    bool safe_mode_stopped_ = false;
    std::atomic<uint32_t> tick_{0};
    
    HookFunction pre_update_hook_ = nullptr;
    HookFunction post_update_hook_ = nullptr;

    TaskHandle_t task_500hz_handle_;
    TaskHandle_t task_100hz_handle_;
    TaskHandle_t task_50hz_handle_;
    TaskHandle_t task_10hz_handle_;
    TaskHandle_t task_1hz_handle_;

    static constexpr size_t MAX_ERROR_HISTORY = ER_SCHEDULER_MAX_ERROR_HISTORY;
    ErrorInfo error_history_[MAX_ERROR_HISTORY];
    std::atomic<size_t> error_count_{0};
    std::atomic<size_t> error_write_idx_{0};
};

}
