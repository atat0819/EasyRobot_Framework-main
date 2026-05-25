#pragma once

#include "TelemetryTypes.hpp"
#include "ModuleLifecycle.hpp"
#include "DWT.hpp"
#include "FrameworkConfig.hpp"
#include "EasyLog.hpp"
#include <cstring>
#include <cstdio>
#include <cstdarg>
#include <tuple>
#include <atomic>

extern "C" {
#include "SEGGER_RTT.h"
#include "usart.h"
}

namespace ER {

struct TelemetryResult {
    bool success;
    uint8_t nodes_sent;
    uint8_t nodes_truncated;
    bool buffer_overflow;
};

class TelemetryRegistry {
public:
    static constexpr size_t MAX_NODES = ER_TELEMETRY_MAX_NODES;
    
    static TelemetryRegistry& instance() {
        static TelemetryRegistry registry;
        return registry;
    }
    
    bool register_node(const char* name, const void* data_ptr, size_t size, uint8_t type_id = 0) {
        if (node_count_ >= MAX_NODES) {
            return false;
        }
        
        nodes_[node_count_].name = name;
        nodes_[node_count_].data_ptr = data_ptr;
        nodes_[node_count_].data_size = size;
        nodes_[node_count_].type_id = type_id;
        node_count_++;
        
        return true;
    }
    
    const TelemetryNode* get_nodes() const { return nodes_; }
    size_t get_node_count() const { return node_count_; }
    
    const TelemetryNode* get_node_safe(size_t index) const {
        if (index >= node_count_) {
            return nullptr;
        }
        return &nodes_[index];
    }
    
    const TelemetryNode& get_node(size_t index) const {
        return nodes_[index < node_count_ ? index : 0];
    }
    
    void clear() {
        node_count_ = 0;
    }

private:
    TelemetryRegistry() : node_count_(0) {
        for (size_t i = 0; i < MAX_NODES; i++) {
            nodes_[i] = {};
        }
    }
    
    TelemetryNode nodes_[MAX_NODES];
    size_t node_count_;
};

inline bool register_telemetry(const char* name, const void* data_ptr, size_t size, uint8_t type_id = 0) {
    return TelemetryRegistry::instance().register_node(name, data_ptr, size, type_id);
}

template<typename T>
inline bool register_telemetry(const char* name, const T* data_ptr) {
    return register_telemetry(name, static_cast<const void*>(data_ptr), sizeof(T), 0);
}

class Telemetry {
public:
    static Telemetry& instance() {
        static Telemetry inst;
        return inst;
    }
    
    void set_mode(TelemetryMode mode) {
        mode_ = mode;
    }
    
    TelemetryMode get_mode() const {
        return mode_;
    }
    
    void send_health_packet(const SystemHealthPacket& packet) {
        if (mode_ == TelemetryMode::RTT) {
            send_health_rtt(packet);
        } else {
            send_health_uart(packet);
        }
    }
    
    void send_telemetry_packet(const TelemetryPacket& packet) {
        if (mode_ == TelemetryMode::RTT) {
            send_telemetry_rtt(packet);
        } else {
            send_telemetry_uart(packet);
        }
    }
    
    void send_telemetry_header(const TelemetryHeader& header) {
        if (mode_ == TelemetryMode::RTT) {
            send_header_rtt(header);
        } else {
            send_header_uart(header);
        }
    }
    
    void send_raw_data(const void* data, size_t size) {
        if (mode_ == TelemetryMode::RTT) {
            SEGGER_RTT_Write(0, data, size);
        } else {
            send_uart_nonblocking(data, size);
        }
    }
    
    int print(const char* fmt, ...) {
        char buffer[256];
        va_list args;
        va_start(args, fmt);
        int result = vsnprintf(buffer, sizeof(buffer), fmt, args);
        va_end(args);
        
        if (mode_ == TelemetryMode::RTT) {
            LOG_I("%s", buffer);
        } else {
            send_uart_nonblocking(buffer, strlen(buffer));
        }
        
        return result;
    }
    
    bool is_uart_busy() const {
        return uart_busy_.load(std::memory_order_acquire);
    }
    
    void uart_tx_complete() {
        uart_busy_.store(false, std::memory_order_release);
    }

private:
    Telemetry() : mode_(TelemetryMode::RTT), sequence_(0), uart_busy_(false) {}
    
    void send_health_rtt(const SystemHealthPacket& packet) {
        LOG_I("#Health# Modules: %d", packet.module_count);
        
        for (uint8_t i = 0; i < packet.module_count && i < 16; ++i) {
            const char* state_str = "Unknown";
            switch (packet.modules[i].state) {
                case 0: state_str = "UNINIT"; break;
                case 1: state_str = "READY"; break;
                case 2: state_str = "RUNNING"; break;
                case 3: state_str = "STOPPED"; break;
                case 4: state_str = "ERROR"; break;
            }
            
            LOG_D("  #%d %s: %s (err: 0x%04X)",
                i, packet.modules[i].name, state_str, 
                (unsigned)packet.modules[i].error_code);
        }
    }
    
    void send_health_uart(const SystemHealthPacket& packet) {
        send_uart_nonblocking(&packet, sizeof(SystemHealthPacket));
    }
    
    void send_telemetry_rtt(const TelemetryPacket& packet) {
        LOG_I("#Telemetry# Seq: %u, Nodes: %u",
            (unsigned)packet.sequence, (unsigned)packet.node_count);
        
        for (uint8_t i = 0; i < packet.node_count && i < 8; ++i) {
            uint32_t val = 0;
            memcpy(&val, &packet.data[i * 4], 4);
            LOG_D("  #%d 0x%08X", i, (unsigned)val);
        }
    }
    
    void send_telemetry_uart(const TelemetryPacket& packet) {
        send_uart_nonblocking(&packet, 
            sizeof(TelemetryPacket) - sizeof(packet.data) + packet.node_count * 4);
    }
    
    void send_header_rtt(const TelemetryHeader& header) {
        LOG_I("#TelemetryHeader# Node: %u, Name: %s, Size: %u",
            (unsigned)header.node_index, header.name, (unsigned)header.data_size);
    }
    
    void send_header_uart(const TelemetryHeader& header) {
        send_uart_nonblocking(&header, sizeof(TelemetryHeader));
    }
    
    void send_uart_nonblocking(const void* data, size_t size) {
        if (uart_busy_.load(std::memory_order_acquire)) {
            return;
        }
        
        uart_busy_.store(true, std::memory_order_release);
        
        uint32_t timeout_ms = calculate_uart_timeout(size);
        
        HAL_UART_Transmit_DMA(&huart1, (uint8_t*)data, size);
        
        (void)timeout_ms;
    }
    
    void send_uart_blocking(const void* data, size_t size) {
        uint32_t timeout_ms = calculate_uart_timeout(size);
        HAL_UART_Transmit(&huart1, (uint8_t*)data, size, timeout_ms);
    }
    
    uint32_t calculate_uart_timeout(size_t bytes) const {
        constexpr uint32_t bits_per_byte = 10;
        constexpr uint32_t baud_rate = 115200;
        constexpr uint32_t ms_per_second = 1000;
        
        uint32_t transmission_time_ms = (bytes * bits_per_byte * ms_per_second) / baud_rate;
        
        return transmission_time_ms + 10;
    }
    
    TelemetryMode mode_;
    uint16_t sequence_;
    std::atomic<bool> uart_busy_;
};

class HealthMonitor {
public:
    static HealthMonitor& instance() {
        static HealthMonitor inst;
        return inst;
    }
    
    template<typename Tuple, std::size_t... I>
    void report_health_impl(Tuple& t, std::index_sequence<I...>) {
        SystemHealthPacket packet;
        packet.header[0] = SystemHealthPacket::HEADER_0;
        packet.header[1] = SystemHealthPacket::HEADER_1;
        packet.module_count = sizeof...(I);
        packet.reserved = 0;
        packet.checksum = 0;
        
        size_t idx = 0;
        ( ... , [&]() {
            if (idx < 16) {
                auto& mod = std::get<I>(t);
                packet.modules[idx].state = static_cast<uint8_t>(mod.get_state());
                packet.modules[idx].error_code = mod.error_code.load();
                
                const char* name = mod.name;
                size_t name_len = strlen(name);
                if (name_len > 15) name_len = 15;
                memcpy(packet.modules[idx].name, name, name_len);
                packet.modules[idx].name[name_len] = '\0';
                
                idx++;
            }
        }() );
        
        packet.checksum = calculate_checksum(&packet);
        
        Telemetry::instance().send_health_packet(packet);
    }
    
    template<typename Tuple>
    void report_health(Tuple& modules) {
        report_health_impl(modules, 
            std::make_index_sequence<std::tuple_size_v<Tuple>>{});
    }

private:
    HealthMonitor() {}
    
    uint16_t calculate_checksum(const SystemHealthPacket* packet) {
        static_assert(offsetof(SystemHealthPacket, checksum) == 4,
                      "checksum must be at offset 4");
        
        uint16_t sum = 0;
        const uint8_t* data = reinterpret_cast<const uint8_t*>(packet);
        constexpr size_t checksum_offset = offsetof(SystemHealthPacket, checksum);
        for (size_t i = 0; i < checksum_offset; i++) {
            sum += data[i];
        }
        return sum;
    }
};

class TelemetryReporter {
public:
    static TelemetryReporter& instance() {
        static TelemetryReporter inst;
        return inst;
    }
    
    TelemetryResult report_all() {
        TelemetryResult result = {true, 0, 0, false};
        
        auto& registry = TelemetryRegistry::instance();
        size_t count = registry.get_node_count();
        
        if (count == 0) return result;
        
        TelemetryPacket packet;
        packet.header[0] = TelemetryPacket::HEADER_0;
        packet.header[1] = TelemetryPacket::HEADER_1;
        
        if (count > 64) {
            packet.node_count = 64;
            result.nodes_truncated = static_cast<uint8_t>(count - 64);
        } else {
            packet.node_count = static_cast<uint8_t>(count);
        }
        
        packet.reserved = 0;
        packet.sequence = sequence_++;
        packet.checksum = 0;
        
        size_t offset = 0;
        for (size_t i = 0; i < packet.node_count; i++) {
            const TelemetryNode* node_ptr = registry.get_node_safe(i);
            if (!node_ptr) continue;
            
            const TelemetryNode& node = *node_ptr;
            
            if (offset + 4 + node.data_size > sizeof(packet.data)) {
                result.buffer_overflow = true;
                break;
            }
            
            packet.data[offset++] = static_cast<uint8_t>(i);
            packet.data[offset++] = static_cast<uint8_t>(node.data_size);
            packet.data[offset++] = 0;
            packet.data[offset++] = 0;
            
            if (node.data_ptr && node.data_size > 0) {
                memcpy(&packet.data[offset], node.data_ptr, node.data_size);
                offset += node.data_size;
            }
            
            result.nodes_sent++;
        }
        
        packet.checksum = calculate_checksum(&packet, offset);
        
        Telemetry::instance().send_telemetry_packet(packet);
        
        return result;
    }
    
    bool report_node(size_t index) {
        auto& registry = TelemetryRegistry::instance();
        
        const TelemetryNode* node_ptr = registry.get_node_safe(index);
        if (!node_ptr) return false;
        
        const TelemetryNode& node = *node_ptr;
        
        TelemetryHeader header;
        header.header[0] = TelemetryHeader::HEADER_0;
        header.header[1] = TelemetryHeader::HEADER_1;
        header.node_index = static_cast<uint8_t>(index);
        header.name_len = static_cast<uint8_t>(strlen(node.name));
        if (header.name_len > 15) header.name_len = 15;
        header.data_size = static_cast<uint8_t>(node.data_size);
        header.reserved[0] = 0;
        header.reserved[1] = 0;
        header.reserved[2] = 0;
        memcpy(header.name, node.name, header.name_len);
        header.name[header.name_len] = '\0';
        
        Telemetry::instance().send_telemetry_header(header);
        
        if (node.data_ptr && node.data_size > 0) {
            Telemetry::instance().send_raw_data(node.data_ptr, node.data_size);
        }
        
        return true;
    }

private:
    TelemetryReporter() : sequence_(0) {}
    
    uint16_t calculate_checksum(const TelemetryPacket* packet, size_t data_len) {
        static_assert(offsetof(TelemetryPacket, checksum) == 6,
                      "checksum must be at offset 6");
        
        uint16_t sum = 0;
        const uint8_t* data = reinterpret_cast<const uint8_t*>(packet);
        constexpr size_t checksum_offset = offsetof(TelemetryPacket, checksum);
        size_t total = checksum_offset + sizeof(packet->checksum) + data_len;
        
        for (size_t i = 0; i < checksum_offset; i++) {
            sum += data[i];
        }
        for (size_t i = checksum_offset + sizeof(packet->checksum); i < total; i++) {
            sum += data[i];
        }
        return sum;
    }
    
    uint16_t sequence_;
};

template<typename Tuple>
void report_system_health(Tuple& modules) {
    HealthMonitor::instance().report_health(modules);
}

inline TelemetryResult report_telemetry() {
    return TelemetryReporter::instance().report_all();
}

inline void set_telemetry_mode(TelemetryMode mode) {
    Telemetry::instance().set_mode(mode);
}

}
