#pragma once

#include <cstdint>
#include <type_traits>
#include <atomic>

namespace ER {

enum class ModuleState : uint8_t {
    UNINIT = 0,
    RUNNING,
    ERROR,
    STOPPED
};

constexpr const char* state_to_string(ModuleState state) {
    switch (state) {
        case ModuleState::UNINIT:   return "UNINIT";
        case ModuleState::RUNNING:  return "RUNNING";
        case ModuleState::ERROR:    return "ERROR";
        case ModuleState::STOPPED:  return "STOPPED";
        default:                    return "UNKNOWN";
    }
}

class ER_Module {
public:
    std::atomic<ModuleState> state{ModuleState::UNINIT};
    std::atomic<uint32_t> error_code{0};
    const char* name = "Unknown";

    ER_Module() = default;
    ER_Module(ER_Module&& other) noexcept
        : state(other.state.load(std::memory_order_relaxed))
        , error_code(other.error_code.load(std::memory_order_relaxed))
        , name(other.name)
    {
        other.state.store(ModuleState::UNINIT, std::memory_order_relaxed);
        other.error_code.store(0, std::memory_order_relaxed);
        other.name = "Moved";
    }
    ER_Module& operator=(ER_Module&& other) noexcept {
        if (this != &other) {
            state.store(other.state.load(std::memory_order_relaxed), std::memory_order_relaxed);
            error_code.store(other.error_code.load(std::memory_order_relaxed), std::memory_order_relaxed);
            name = other.name;
            other.state.store(ModuleState::UNINIT, std::memory_order_relaxed);
            other.error_code.store(0, std::memory_order_relaxed);
            other.name = "Moved";
        }
        return *this;
    }
    ER_Module(const ER_Module&) = delete;
    ER_Module& operator=(const ER_Module&) = delete;
    
    void transition_to(ModuleState new_state) {
        state.store(new_state, std::memory_order_release);
    }
    
    ModuleState get_state() const {
        return state.load(std::memory_order_acquire);
    }
    
    void set_error(uint32_t code) {
        error_code.store(code, std::memory_order_release);
        state.store(ModuleState::ERROR, std::memory_order_release);
    }
    
    void clear_error() {
        error_code.store(0, std::memory_order_release);
        state.store(ModuleState::UNINIT, std::memory_order_release);
    }
    
    bool is_running() const {
        return state.load(std::memory_order_acquire) == ModuleState::RUNNING;
    }
    
    bool has_error() const {
        return state.load(std::memory_order_acquire) == ModuleState::ERROR;
    }
    
    bool is_stopped() const {
        return state.load(std::memory_order_acquire) == ModuleState::STOPPED;
    }
};

namespace detail {

template<typename T, typename = void>
struct has_on_init : std::false_type {};

template<typename T>
struct has_on_init<T, std::void_t<decltype(std::declval<T>().on_init())>> 
    : std::is_same<decltype(std::declval<T>().on_init()), bool> {};

template<typename T, typename = void>
struct has_on_update : std::false_type {};

template<typename T>
struct has_on_update<T, std::void_t<decltype(std::declval<T>().on_update())>> 
    : std::is_same<decltype(std::declval<T>().on_update()), void> {};

template<typename T, typename = void>
struct has_on_error : std::false_type {};

template<typename T>
struct has_on_error<T, std::void_t<decltype(std::declval<T>().on_error(std::declval<uint32_t>()))>> 
    : std::is_same<decltype(std::declval<T>().on_error(std::declval<uint32_t>())), void> {};

template<typename T, typename = void>
struct has_on_stop : std::false_type {};

template<typename T>
struct has_on_stop<T, std::void_t<decltype(std::declval<T>().on_stop())>> 
    : std::is_same<decltype(std::declval<T>().on_stop()), void> {};

template<typename T, typename = void>
struct has_on_resume : std::false_type {};

template<typename T>
struct has_on_resume<T, std::void_t<decltype(std::declval<T>().on_resume())>> 
    : std::is_same<decltype(std::declval<T>().on_resume()), bool> {};

template<typename T>
constexpr bool has_on_init_v = has_on_init<T>::value;

template<typename T>
constexpr bool has_on_update_v = has_on_update<T>::value;

template<typename T>
constexpr bool has_on_error_v = has_on_error<T>::value;

template<typename T>
constexpr bool has_on_stop_v = has_on_stop<T>::value;

template<typename T>
constexpr bool has_on_resume_v = has_on_resume<T>::value;

}

}
