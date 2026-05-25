#pragma once

#include <cstdint>
#include <cstddef>

namespace ER {

enum class TelemetryMode : uint8_t {
    UART = 0,
    RTT = 1
};

#pragma pack(push, 1)

struct TelemetryNode {
    const char* name;
    const void* data_ptr;
    size_t data_size;
    uint8_t type_id;
};

struct ModuleHealthInfo {
    uint8_t state;
    uint8_t reserved[3];
    uint32_t error_code;
    char name[16];
};

struct SystemHealthPacket {
    uint8_t header[2];
    uint8_t module_count;
    uint8_t reserved;
    uint16_t checksum;
    ModuleHealthInfo modules[16];

    static constexpr uint8_t HEADER_0 = 0xAA;
    static constexpr uint8_t HEADER_1 = 0x55;
};

struct TelemetryPacket {
    uint8_t header[2];
    uint8_t node_count;
    uint8_t reserved;
    uint16_t sequence;
    uint16_t checksum;
    uint8_t data[256];

    static constexpr uint8_t HEADER_0 = 0xBB;
    static constexpr uint8_t HEADER_1 = 0x66;
};

struct TelemetryHeader {
    uint8_t header[2];
    uint8_t node_index;
    uint8_t name_len;
    uint8_t data_size;
    uint8_t reserved[3];
    char name[16];

    static constexpr uint8_t HEADER_0 = 0xCC;
    static constexpr uint8_t HEADER_1 = 0x77;
};

struct StreamFrameHeader {
    uint8_t header[2];
    uint8_t stream_id;
    uint16_t sequence;
    uint16_t payload_length;

    static constexpr uint8_t HEADER_0 = 0xAA;
    static constexpr uint8_t HEADER_1 = 0x55;
};

struct StreamFrameTail {
    uint16_t crc16;
    uint8_t tail[2];

    static constexpr uint8_t TAIL_0 = 0x0D;
    static constexpr uint8_t TAIL_1 = 0x0A;
};

#pragma pack(pop)

static_assert(offsetof(SystemHealthPacket, checksum) == 4,
              "SystemHealthPacket checksum offset mismatch");
static_assert(offsetof(TelemetryPacket, checksum) == 6,
              "TelemetryPacket checksum offset mismatch");
static_assert(sizeof(StreamFrameHeader) == 7,
              "StreamFrameHeader size mismatch");
static_assert(sizeof(StreamFrameTail) == 4,
              "StreamFrameTail size mismatch");

}
