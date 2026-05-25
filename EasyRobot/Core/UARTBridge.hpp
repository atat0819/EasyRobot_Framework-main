#pragma once

#include "../Core/FastTopic.hpp"
#include "../Core/UARTDMA.hpp"
#include "../Core/Types.hpp"
#include "../Core/FrameworkConfig.hpp"
#include <cstring>
#include <cstddef>
#include <type_traits>

extern "C" {
#include "stm32f4xx_hal.h"
}

namespace ER {
namespace Bridge {

namespace detail {
template<typename T, typename = void>
struct has_timestamp : std::false_type {};

template<typename T>
struct has_timestamp<T, std::void_t<decltype(T::timestamp)>> : std::true_type {};

template<typename T>
constexpr bool has_timestamp_v = has_timestamp<T>::value;
}

#pragma pack(push, 1)
struct UART_Bridge_Frame {
    uint8_t  header;
    uint16_t topic_id;
    uint8_t  payload_len;
    uint8_t  payload[64];
    uint16_t crc16;
};
#pragma pack(pop)

class COBS {
public:
    static size_t encode(const uint8_t* input, size_t len, uint8_t* output) {
        if (len == 0) return 0;

        size_t read_idx = 0;
        size_t write_idx = 1;
        size_t code_idx = 0;
        uint8_t code = 1;

        while (read_idx < len) {
            if (input[read_idx] == 0) {
                output[code_idx] = code;
                code = 1;
                code_idx = write_idx;
                write_idx++;
                read_idx++;
            } else {
                output[write_idx] = input[read_idx];
                write_idx++;
                read_idx++;
                code++;

                if (code == 0xFF) {
                    output[code_idx] = code;
                    code = 1;
                    code_idx = write_idx;
                    write_idx++;
                }
            }
        }

        output[code_idx] = code;
        output[write_idx] = 0;
        return write_idx + 1;
    }

    static int decode(const uint8_t* input, size_t len, uint8_t* output, size_t max_out) {
        if (len == 0) return -1;

        size_t read_idx = 0;
        size_t write_idx = 0;

        while (read_idx < len) {
            uint8_t code = input[read_idx];
            if (code == 0) break;

            read_idx++;

            if (read_idx + code - 1 > len) return -1;

            for (uint8_t i = 1; i < code; i++) {
                if (write_idx >= max_out) return -1;
                output[write_idx++] = input[read_idx++];
            }

            if (code != 0xFF && read_idx < len) {
                if (write_idx >= max_out) return -1;
                output[write_idx++] = 0;
            }
        }

        return static_cast<int>(write_idx);
    }
};

class CRC16 {
public:
    static uint16_t calculate(const uint8_t* data, size_t len) {
        uint16_t crc = 0xFFFF;
        for (size_t i = 0; i < len; i++) {
            crc ^= (uint16_t)data[i] << 8;
            for (int j = 0; j < 8; j++) {
                if (crc & 0x8000) {
                    crc = (crc << 1) ^ 0x1021;
                } else {
                    crc <<= 1;
                }
            }
        }
        return crc;
    }

    static bool verify(const uint8_t* data, size_t len, uint16_t expected) {
        return calculate(data, len) == expected;
    }
};

template<typename T>
class UART_TopicExporter {
    static_assert(std::is_trivially_copyable<T>::value, "UART Exporter requires trivially copyable type");
    static_assert(sizeof(T) <= 64, "UART Exporter payload must be <= 64 bytes");

public:
    UART_TopicExporter(FastTopic<T>* topic, UART_DMA_Node* uart, uint16_t topic_id)
        : topic_(topic)
        , uart_(uart)
        , topic_id_(topic_id)
        , tx_count_(0)
    {}

    void tick() {
        if (!topic_ || !uart_) {
            // static uint32_t last_null_log = 0;
            // if (HAL_GetTick() - last_null_log > 5000) {
            //     last_null_log = HAL_GetTick();
            //     LOG_W("[UART_Exporter] NULL: TopicID=0x%04X | topic=%d | uart=%d",
            //           topic_id_, topic_ ? 1 : 0, uart_ ? 1 : 0);
            // }
            return;
        }

        if (!uart_->is_tx_ready()) {
            // static uint32_t last_busy_log = 0;
            // if (HAL_GetTick() - last_busy_log > 5000) {
            //     last_busy_log = HAL_GetTick();
            //     LOG_W("[UART_Exporter] UART busy: TopicID=0x%04X", topic_id_);
            // }
            return;
        }

        T data = topic_->read();

        uint8_t cobs_input[128];
        size_t write_idx = 0;

        cobs_input[write_idx++] = 0xA5;
        cobs_input[write_idx++] = topic_id_ & 0xFF;
        cobs_input[write_idx++] = (topic_id_ >> 8) & 0xFF;
        cobs_input[write_idx++] = sizeof(T);
        memcpy(&cobs_input[write_idx], &data, sizeof(T));
        write_idx += sizeof(T);

        uint16_t crc = CRC16::calculate(cobs_input, write_idx);
        cobs_input[write_idx++] = crc & 0xFF;
        cobs_input[write_idx++] = (crc >> 8) & 0xFF;

        size_t total_len = write_idx;

        uint8_t cobs_output[140];
        size_t cobs_len = COBS::encode(cobs_input, total_len, cobs_output);

        if (!uart_->send_dma(cobs_output, cobs_len)) {
            // static uint32_t last_fail_log = 0;
            // if (HAL_GetTick() - last_fail_log > 1000) {
            //     last_fail_log = HAL_GetTick();
            //     LOG_E("[UART_Exporter] TX failed: TopicID=0x%04X | sizeof(T)=%d",
            //           topic_id_, (int)sizeof(T));
            // }
            return;
        }
        
        tx_count_++;
        
        if (tx_count_ % 100 == 0) {
            // LOG_D("[UART_Exporter] TopicID:0x%04X | sizeof(T)=%d | "
            //      "total_len=%d | COBS_len=%d | CRC=0x%04X", 
            //   topic_id_, (int)sizeof(T), (int)total_len, (int)cobs_len, crc);
        }
    }

    uint16_t get_topic_id() const { return topic_id_; }
    uint32_t get_tx_count() const { return tx_count_; }
    bool is_tx_ready() const { return uart_ ? uart_->is_tx_ready() : false; }

private:
    FastTopic<T>* topic_;
    UART_DMA_Node* uart_;
    uint16_t topic_id_;
    uint32_t tx_count_;
};

class UART_Bridge_Router {
public:
    static constexpr size_t RX_BUF_SIZE = ER_BRIDGE_RX_BUF_SIZE;
    static constexpr size_t DECODE_BUF_SIZE = ER_BRIDGE_DECODE_BUF_SIZE;
    static constexpr size_t ACCUM_BUF_SIZE = ER_BRIDGE_ACCUM_BUF_SIZE;

    struct RouteEntry {
        uint16_t topic_id;
        void* topic_ptr;
        void (*callback)(void*, const uint8_t*, size_t);
        uint32_t rx_count;
        uint32_t last_rx_time;
    };

    static constexpr size_t MAX_ROUTES = ER_BRIDGE_MAX_ROUTES;

public:
    static UART_Bridge_Router& instance() {
        static UART_Bridge_Router inst;
        return inst;
    }

    template<typename T>
    void add_route(uint16_t topic_id, FastTopic<T>* topic) {
        if (route_count_ >= MAX_ROUTES) return;

        routes_[route_count_].topic_id = topic_id;
        routes_[route_count_].topic_ptr = topic;
        routes_[route_count_].rx_count = 0;
        routes_[route_count_].last_rx_time = 0;
        routes_[route_count_].callback = [](void* ptr, const uint8_t* data, size_t len) {
            T data_struct;
            memcpy(&data_struct, data, sizeof(T));
            if constexpr (detail::has_timestamp_v<T>) {
                data_struct.timestamp = HAL_GetTick();
            }
            static_cast<FastTopic<T>*>(ptr)->publish(data_struct);
        };

        route_count_++;
    }

    void on_uart_rx(const uint8_t* raw_data, size_t len) {
        if (len == 0) return;
        
        if (accum_len_ + len > ACCUM_BUF_SIZE) {
            // LOG_E("[UART_Bridge] Buffer overflow: accum_len=%d, new_len=%d", 
            //       (int)accum_len_, (int)len);
            accum_len_ = 0;
            return;
        }
        
        memcpy(accum_buf_ + accum_len_, raw_data, len);
        accum_len_ += len;
        
        while (true) {
            size_t packet_end = 0;
            for (size_t i = 0; i < accum_len_; i++) {
                if (accum_buf_[i] == 0x00) {
                    packet_end = i;
                    break;
                }
            }
            
            if (packet_end == 0) {
                break;
            }
            
            if (packet_end < 5) {
                memmove(accum_buf_, accum_buf_ + packet_end + 1, accum_len_ - packet_end - 1);
                accum_len_ -= (packet_end + 1);
                continue;
            }
            
            int decoded_len = COBS::decode(accum_buf_, packet_end, decode_buf_, DECODE_BUF_SIZE);
            
            memmove(accum_buf_, accum_buf_ + packet_end + 1, accum_len_ - packet_end - 1);
            accum_len_ -= (packet_end + 1);
            
            if (decoded_len < (int)(1 + 2 + 1 + 2)) {
                // LOG_W("[UART_Bridge] Decode failed: decoded_len=%d", decoded_len);
                continue;
            }

            if (decode_buf_[0] != 0xA5) {
                // LOG_W("[UART_Bridge] Invalid header: 0x%02X", decode_buf_[0]);
                continue;
            }

            uint16_t topic_id = static_cast<uint16_t>(decode_buf_[1]) |
                               (static_cast<uint16_t>(decode_buf_[2]) << 8);
            uint8_t payload_len = decode_buf_[3];

            if (payload_len > 64) {
                // LOG_W("[UART_Bridge] Invalid payload_len: %d", payload_len);
                continue;
            }

            size_t header_len = 1 + 2 + 1;
            size_t data_len = header_len + payload_len;
            size_t total_with_crc = data_len + 2;

            if (decoded_len < (int)total_with_crc) {
                // LOG_W("[UART_Bridge] Short frame: decoded_len=%d, expected=%d",
                //       decoded_len, (int)total_with_crc);
                continue;
            }

            uint16_t received_crc = static_cast<uint16_t>(decode_buf_[data_len]) |
                                   (static_cast<uint16_t>(decode_buf_[data_len + 1]) << 8);

            if (!CRC16::verify(decode_buf_, data_len, received_crc)) {
                // uint16_t calculated_crc = CRC16::calculate(decode_buf_, data_len);
                // LOG_E("[UART_Bridge] CRC failed: TopicID=0x%04X | "
                //      "payload_len=%d | recv_crc=0x%04X | calc_crc=0x%04X",
                //   topic_id, payload_len, received_crc, calculated_crc);
                continue;
            }

            for (size_t i = 0; i < route_count_; i++) {
                if (routes_[i].topic_id == topic_id) {
                    routes_[i].callback(routes_[i].topic_ptr, decode_buf_ + header_len, payload_len);
                    routes_[i].rx_count++;
                    routes_[i].last_rx_time = HAL_GetTick();
                    

                    break;
                }
            }
        }
    }

    void bind_to_uart(UART_DMA_Node* uart) {
        if (!uart) return;
        bound_uart_ = uart;
        uart->set_callback(uart_rx_callback);
        uart->start_receive();
    }

    static void uart_rx_callback(const uint8_t* data, size_t len) {
        instance().on_uart_rx(data, len);
    }

    RouteEntry* get_routes() { return routes_; }
    size_t get_route_count() const { return route_count_; }

private:
    UART_Bridge_Router() : route_count_(0), bound_uart_(nullptr), accum_len_(0) {}

    RouteEntry routes_[MAX_ROUTES];
    size_t route_count_;
    UART_DMA_Node* bound_uart_;
    uint8_t decode_buf_[DECODE_BUF_SIZE];
    uint8_t accum_buf_[ACCUM_BUF_SIZE];
    size_t accum_len_;
};

}
}
