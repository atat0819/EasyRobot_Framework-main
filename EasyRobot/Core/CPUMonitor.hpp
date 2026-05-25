#pragma once

#undef LOG_TAG
#define LOG_TAG "CPU"

#include "Types.hpp"
#include "BaseModule.hpp"
#include "DWT.hpp"
#include "EasyLog.hpp"
#include <atomic>
#include <cstdint>
#include <cmath>

extern "C" {
#include "FreeRTOS.h"
#include "task.h"
}

namespace ER {

struct WCETStats {
    uint32_t min_cycles;
    uint32_t max_cycles;
    uint32_t total_cycles;
    uint32_t sample_count;
    uint32_t avg_cycles;
    
    void reset() {
        min_cycles = 0xFFFFFFFF;
        max_cycles = 0;
        total_cycles = 0;
        sample_count = 0;
        avg_cycles = 0;
    }
    
    void update(uint32_t cycles) {
        if (cycles < min_cycles) min_cycles = cycles;
        if (cycles > max_cycles) max_cycles = cycles;
        total_cycles += cycles;
        sample_count++;
        if (sample_count > 0) {
            avg_cycles = total_cycles / sample_count;
        }
    }
};

class CPUMonitor {
public:
    static CPUMonitor& instance() {
        static CPUMonitor monitor;
        return monitor;
    }
    
    void init() {
        idle_cycles_ = 0;
        total_cycles_ = 0;
        last_report_time_ = 0;
        cpu_usage_percent_ = 0;
        idle_percent_ = 0;
        
        for (int i = 0; i < 6; i++) {
            wcet_stats_[i].reset();
        }
    }
    
    void record_task_execution(int freq_group, uint32_t cycles) {
        if (freq_group >= 0 && freq_group < 6) {
            wcet_stats_[freq_group].update(cycles);
        }
    }
    
    void on_idle_tick() {
        uint32_t current = idle_cycles_.load(std::memory_order_relaxed);
        if (current < 0xF0000000) {
            idle_cycles_.fetch_add(1, std::memory_order_relaxed);
        }
    }
    
    void update_total_cycles() {
        uint32_t current = total_cycles_.load(std::memory_order_relaxed);
        if (current < 0xF0000000) {
            total_cycles_.fetch_add(1, std::memory_order_relaxed);
        }
    }
    
    void calculate_cpu_usage() {
        uint32_t idle = idle_cycles_.load(std::memory_order_relaxed);
        uint32_t total = total_cycles_.load(std::memory_order_relaxed);
        
        if (total > 0) {
            idle_percent_ = (idle * 100) / total;
            cpu_usage_percent_ = 100 - idle_percent_;
        }
        
        idle_cycles_.store(0, std::memory_order_relaxed);
        total_cycles_.store(0, std::memory_order_relaxed);
    }
    
    uint32_t get_cpu_usage() const { return cpu_usage_percent_; }
    uint32_t get_idle_percent() const { return idle_percent_; }
    
    const WCETStats& get_wcet_stats(int freq_group) const {
        return wcet_stats_[freq_group];
    }
    
    void report() {
        LOG_I("========== CPU MONITOR REPORT ==========");
        
        LOG_I("[WCET Statistics]");
        LOG_I("Freq Group  | Min(cyc) | Max(cyc) | Avg(cyc)");
        LOG_I("------------|----------|----------|----------");
        
        const char* freq_names[] = {"1kHz", "500Hz", "100Hz", "50Hz", "10Hz", "1Hz"};
        for (int i = 0; i < 6; i++) {
            if (wcet_stats_[i].sample_count > 0) {
                LOG_D("  %-8s  | %8lu | %8lu | %8lu",
                    freq_names[i],
                    (unsigned long)wcet_stats_[i].min_cycles,
                    (unsigned long)wcet_stats_[i].max_cycles,
                    (unsigned long)wcet_stats_[i].avg_cycles);
            }
        }
        
        LOG_I("[CPU Usage]");
        LOG_D("CPU Usage:  %lu%%", (unsigned long)cpu_usage_percent_);
        LOG_D("Idle:       %lu%%", (unsigned long)idle_percent_);
        
        if (idle_percent_ < 30) {
            LOG_W("CPU overload! Idle < 30%%");
        } else {
            LOG_I("Sufficient CPU headroom");
        }
        
        LOG_I("========================================");
    }

private:
    CPUMonitor() = default;
    
    std::atomic<uint32_t> idle_cycles_{0};
    std::atomic<uint32_t> total_cycles_{0};
    uint32_t last_report_time_{0};
    uint32_t cpu_usage_percent_{0};
    uint32_t idle_percent_{0};
    
    WCETStats wcet_stats_[6];
};

class LoadTestModule : public BaseModule {
public:
    LoadTestModule(const char* name, Frequency freq, uint32_t compute_iterations = 100)
        : BaseModule(name, freq)
        , compute_iterations_(compute_iterations)
        , wcet_cycles_(0)
        , max_wcet_cycles_(0)
    {}
    
    bool on_init() override {
        LOG_D("%s initialized, iterations: %lu",
            get_info().name, (unsigned long)compute_iterations_);
        transition_to(ModuleState::RUNNING);
        return true;
    }
    
    void on_update() override {
        uint32_t start = DWTCounter::get_cycle_count();
        
        volatile float result = 0.0f;
        for (uint32_t i = 0; i < compute_iterations_; i++) {
            result += sinf(i * 0.001f);
            result += cosf(i * 0.001f);
        }
        sink_ = result;
        
        uint32_t end = DWTCounter::get_cycle_count();
        wcet_cycles_ = end - start;
        
        if (wcet_cycles_ > max_wcet_cycles_) {
            max_wcet_cycles_ = wcet_cycles_;
        }
        
        int freq_group = static_cast<int>(get_info().frequency);
        CPUMonitor::instance().record_task_execution(freq_group, wcet_cycles_);
    }
    
    uint32_t get_wcet() const { return wcet_cycles_; }
    uint32_t get_max_wcet() const { return max_wcet_cycles_; }
    
    void set_compute_iterations(uint32_t iterations) {
        compute_iterations_ = iterations;
    }

private:
    uint32_t compute_iterations_;
    uint32_t wcet_cycles_;
    uint32_t max_wcet_cycles_;
    volatile float sink_{0};
};

}

extern "C" {
    void cpu_monitor_on_idle(void);
}
