#pragma once

#include "Types.hpp"
#include "ModuleLifecycle.hpp"
#include <atomic>

namespace ER {

class BaseModule : public ER_Module {
public:
    BaseModule(const char* name, Frequency freq);
    virtual ~BaseModule() = default;

    BaseModule(BaseModule&& other) noexcept
        : ER_Module(std::move(other))
        , info_(other.info_)
    {}
    BaseModule& operator=(BaseModule&& other) noexcept {
        if (this != &other) {
            ER_Module::operator=(std::move(other));
            info_ = other.info_;
        }
        return *this;
    }
    BaseModule(const BaseModule&) = delete;
    BaseModule& operator=(const BaseModule&) = delete;

    virtual bool on_init() = 0;
    virtual void on_update() = 0;
    virtual void on_error(uint32_t error_code);
    virtual void on_stop() {}
    virtual bool on_resume() { return true; }

    const ModuleInfo& get_info() const { return info_; }
    
    constexpr uint32_t get_frequency() const { return FreqToHz(info_.frequency); }
    
    void report_error(uint32_t error_code, const char* message);

protected:
    ModuleInfo info_;
};

}
