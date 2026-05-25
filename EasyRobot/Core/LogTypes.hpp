#pragma once

#include <cstddef>
#include <cstdint>
#include <atomic>

namespace ER {

enum class LogLevel : uint8_t {
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3,
    Fatal = 4
};

constexpr size_t LOG_PAYLOAD_SIZE = 64;
constexpr size_t LOG_MAX_ARGS = 6;
constexpr size_t LOG_QUEUE_SIZE = 64;

#pragma pack(push, 1)
struct LogPacket {
    uint32_t timestamp;
    const char* fmt_ptr;
    const char* tag_ptr;
    LogLevel level;
    uint8_t arg_count;
    uint8_t arg_sizes[LOG_MAX_ARGS];
    uint8_t payload[LOG_PAYLOAD_SIZE];
};
#pragma pack(pop)

inline const char* level_to_string(LogLevel level) {
    switch (level) {
        case LogLevel::Debug: return "[DBG]";
        case LogLevel::Info:  return "[INF]";
        case LogLevel::Warn:  return "[WRN]";
        case LogLevel::Error: return "[ERR]";
        case LogLevel::Fatal: return "[FTL]";
        default: return "[???]";
    }
}

}
