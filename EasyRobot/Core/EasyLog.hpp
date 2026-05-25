#pragma once

#include "LogTypes.hpp"
#include "LockFreeQueue.hpp"
#include <cstddef>
#include <cstdio>
#include <cstring>

extern "C" {
#include "stm32f4xx_hal.h"
#ifdef EASY_LOG_USE_RTT
#include "SEGGER_RTT.h"
#endif
}

namespace ER {

#ifndef EASY_LOG_LEVEL
#define EASY_LOG_LEVEL 0
#endif

#ifndef EASY_LOG_OUTPUT
#define EASY_LOG_OUTPUT 1
#endif

#ifndef LOG_TAG
#define LOG_TAG "App"
#endif

#define LOG_COLOR_RESET   "\x1B[0m"
#define LOG_COLOR_RED     "\x1B[31m"
#define LOG_COLOR_GREEN   "\x1B[32m"
#define LOG_COLOR_YELLOW  "\x1B[33m"
#define LOG_COLOR_CYAN    "\x1B[36m"
#define LOG_COLOR_GRAY    "\x1B[90m"

inline const char* level_to_color(LogLevel level) {
    switch (level) {
        case LogLevel::Debug: return LOG_COLOR_GRAY;
        case LogLevel::Info:  return LOG_COLOR_GREEN;
        case LogLevel::Warn:  return LOG_COLOR_YELLOW;
        case LogLevel::Error: return LOG_COLOR_RED;
        case LogLevel::Fatal: return LOG_COLOR_RED;
        default: return LOG_COLOR_RESET;
    }
}

class EasyLog {
public:
    using LogQueue = SPSCQueue<LogPacket, LOG_QUEUE_SIZE>;
    
    static EasyLog& instance() {
        static EasyLog inst;
        return inst;
    }
    
    static LogQueue& queue() {
        return instance().queue_;
    }
    
    template<typename... Args>
    void log(LogLevel level, const char* tag, const char* fmt, Args... args) {
#if EASY_LOG_OUTPUT == 0
        log_rtt(level, tag, fmt, args...);
#else
        log_uart(level, tag, fmt, args...);
#endif
    }
    
    template<typename... Args>
    void log_from_isr(LogLevel level, const char* tag, const char* fmt, Args... args) {
#if EASY_LOG_OUTPUT == 0
        log_rtt(level, tag, fmt, args...);
#else
        log_uart_from_isr(level, tag, fmt, args...);
#endif
    }
    
    bool pop(LogPacket& pkt) {
        return queue_.pop(pkt);
    }
    
    bool empty() const {
        return queue_.empty();
    }
    
    size_t size() const {
        return queue_.size();
    }
    
    void format_and_send(const LogPacket& pkt, char* buf, size_t buf_size);

private:
    EasyLog() = default;
    
    static uint32_t get_tick() {
        return HAL_GetTick();
    }
    
#ifdef EASY_LOG_USE_RTT
    template<typename... Args>
    void log_rtt(LogLevel level, const char* tag, const char* fmt, Args... args) {
        const char* color = level_to_color(level);
        const char* level_str = level_to_string(level);
        
        char buf[256];
        int written = snprintf(buf, sizeof(buf), "%s[%08lu]%s [%s] ",
                              color, get_tick(), level_str, tag);
        
        if (written > 0 && written < static_cast<int>(sizeof(buf))) {
            snprintf(buf + written, sizeof(buf) - written, fmt, args...);
            size_t len = strlen(buf);
            if (len < sizeof(buf) - 4) {
                buf[len] = '\r';
                buf[len + 1] = '\n';
                buf[len + 2] = '\0';
            }
            SEGGER_RTT_WriteString(0, buf);
        }
    }
#endif
    
    template<typename... Args>
    void log_uart(LogLevel level, const char* tag, const char* fmt, Args... args) {
        LogPacket pkt{};
        pkt.timestamp = get_tick();
        pkt.fmt_ptr = fmt;
        pkt.tag_ptr = tag;
        pkt.level = level;
        pkt.arg_count = sizeof...(Args);
        
        size_t offset = 0;
        size_t size_idx = 0;
        
        pack_args(pkt, offset, size_idx, args...);
        
        queue_.push(pkt);
    }
    
    template<typename... Args>
    void log_uart_from_isr(LogLevel level, const char* tag, const char* fmt, Args... args) {
        LogPacket pkt{};
        pkt.timestamp = get_tick();
        pkt.fmt_ptr = fmt;
        pkt.tag_ptr = tag;
        pkt.level = level;
        pkt.arg_count = sizeof...(Args);
        
        size_t offset = 0;
        size_t size_idx = 0;
        
        pack_args(pkt, offset, size_idx, args...);
        
        queue_.push_from_isr(pkt);
    }
    
    template<typename T>
    static constexpr size_t aligned_size() {
        size_t sz = sizeof(T);
        return (sz + 7) & ~7;
    }
    
    template<typename First>
    void pack_args(LogPacket& pkt, size_t& offset, size_t& size_idx, First first) {
        if (offset + sizeof(First) > LOG_PAYLOAD_SIZE) return;
        if (size_idx >= LOG_MAX_ARGS) return;
        
        std::memcpy(pkt.payload + offset, &first, sizeof(First));
        pkt.arg_sizes[size_idx] = static_cast<uint8_t>(sizeof(First));
        offset += aligned_size<First>();
        size_idx++;
    }
    
    template<typename First, typename... Rest>
    void pack_args(LogPacket& pkt, size_t& offset, size_t& size_idx, First first, Rest... rest) {
        if (offset + sizeof(First) > LOG_PAYLOAD_SIZE) {
            pack_args(pkt, offset, size_idx, rest...);
            return;
        }
        if (size_idx >= LOG_MAX_ARGS) return;
        
        std::memcpy(pkt.payload + offset, &first, sizeof(First));
        pkt.arg_sizes[size_idx] = static_cast<uint8_t>(sizeof(First));
        offset += aligned_size<First>();
        size_idx++;
        
        pack_args(pkt, offset, size_idx, rest...);
    }
    
    void pack_args(LogPacket&, size_t&, size_t&) {}
    
    LogQueue queue_;
};

inline void EasyLog::format_and_send(const LogPacket& pkt, char* buf, size_t buf_size) {
    const char* color = level_to_color(pkt.level);
    const char* level_str = level_to_string(pkt.level);
    
    int written = snprintf(buf, buf_size, "%s[%08lu]%s [%s] ", 
                           color,
                           static_cast<unsigned long>(pkt.timestamp),
                           level_str,
                           pkt.tag_ptr ? pkt.tag_ptr : "App");
    
    if (written < 0 || static_cast<size_t>(written) >= buf_size) {
        return;
    }
    
    size_t remaining = buf_size - static_cast<size_t>(written);
    char* content_buf = buf + written;
    
    uint64_t args[LOG_MAX_ARGS] = {0};
    size_t offset = 0;
    for (int i = 0; i < pkt.arg_count && i < static_cast<int>(LOG_MAX_ARGS); ++i) {
        size_t arg_size = pkt.arg_sizes[i];
        if (arg_size <= 8 && offset + arg_size <= LOG_PAYLOAD_SIZE) {
            std::memcpy(&args[i], pkt.payload + offset, arg_size);
        }
        offset += (arg_size + 7) & ~7;
    }
    
    int content_written = 0;
    switch (pkt.arg_count) {
        case 0:
            content_written = snprintf(content_buf, remaining, "%s", pkt.fmt_ptr);
            break;
        case 1:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0]);
            break;
        case 2:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0], args[1]);
            break;
        case 3:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0], args[1], args[2]);
            break;
        case 4:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0], args[1], args[2], args[3]);
            break;
        case 5:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0], args[1], args[2], args[3], args[4]);
            break;
        case 6:
        default:
            content_written = snprintf(content_buf, remaining, pkt.fmt_ptr, args[0], args[1], args[2], args[3], args[4], args[5]);
            break;
    }
    
    if (content_written < 0) {
        return;
    }
    
    size_t total_len = static_cast<size_t>(written) + static_cast<size_t>(content_written);
    if (total_len < buf_size - 4) {
        buf[total_len] = '\r';
        buf[total_len + 1] = '\n';
        buf[total_len + 2] = '\0';
    }
}

}

#if EASY_LOG_LEVEL <= 0
    #define LOG_D(fmt, ...) ER::EasyLog::instance().log(ER::LogLevel::Debug, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_D(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 1
    #define LOG_I(fmt, ...) ER::EasyLog::instance().log(ER::LogLevel::Info, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_I(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 2
    #define LOG_W(fmt, ...) ER::EasyLog::instance().log(ER::LogLevel::Warn, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_W(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 3
    #define LOG_E(fmt, ...) ER::EasyLog::instance().log(ER::LogLevel::Error, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_E(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 3
    #define LOG_F(fmt, ...) ER::EasyLog::instance().log(ER::LogLevel::Fatal, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_F(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 0
    #define LOG_D_ISR(fmt, ...) ER::EasyLog::instance().log_from_isr(ER::LogLevel::Debug, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_D_ISR(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 1
    #define LOG_I_ISR(fmt, ...) ER::EasyLog::instance().log_from_isr(ER::LogLevel::Info, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_I_ISR(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 2
    #define LOG_W_ISR(fmt, ...) ER::EasyLog::instance().log_from_isr(ER::LogLevel::Warn, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_W_ISR(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 3
    #define LOG_E_ISR(fmt, ...) ER::EasyLog::instance().log_from_isr(ER::LogLevel::Error, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_E_ISR(fmt, ...)
#endif

#if EASY_LOG_LEVEL <= 3
    #define LOG_F_ISR(fmt, ...) ER::EasyLog::instance().log_from_isr(ER::LogLevel::Fatal, LOG_TAG, fmt, ##__VA_ARGS__)
#else
    #define LOG_F_ISR(fmt, ...)
#endif

#define LOG_DEBUG(FMT, ...) LOG_D(FMT, ##__VA_ARGS__)
#define LOG_INFO(FMT, ...)  LOG_I(FMT, ##__VA_ARGS__)
#define LOG_WARN(FMT, ...)  LOG_W(FMT, ##__VA_ARGS__)
#define LOG_ERROR(FMT, ...) LOG_E(FMT, ##__VA_ARGS__)
#define LOG_FATAL(FMT, ...) LOG_F(FMT, ##__VA_ARGS__)

#define LOG_DEBUG_ISR(FMT, ...) LOG_D_ISR(FMT, ##__VA_ARGS__)
#define LOG_INFO_ISR(FMT, ...)  LOG_I_ISR(FMT, ##__VA_ARGS__)
#define LOG_WARN_ISR(FMT, ...)  LOG_W_ISR(FMT, ##__VA_ARGS__)
#define LOG_ERROR_ISR(FMT, ...) LOG_E_ISR(FMT, ##__VA_ARGS__)
#define LOG_FATAL_ISR(FMT, ...) LOG_F_ISR(FMT, ##__VA_ARGS__)
