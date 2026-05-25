#pragma once

#include "TelemetryTypes.hpp"
#include "FastTopic.hpp"
#include "Types.hpp"
#include "FrameworkConfig.hpp"
#include <cstring>

extern "C" {
#include "SEGGER_RTT.h"
extern uint32_t HAL_GetTick(void);
}

namespace ER {

class TelemetryStream {
public:
    static constexpr size_t MAX_SOURCES = ER_TELEMETRY_MAX_SOURCES;
    static constexpr size_t MAX_PAYLOAD = ER_TELEMETRY_MAX_PAYLOAD;

    typedef const uint8_t* (*SubscribeFn)(const void*);

    struct SourceInfo {
        const void* topic_ptr;
        size_t data_size;
        SubscribeFn subscribe_fn;
        bool valid;
    };

    TelemetryStream(const char* name, uint8_t stream_id,
                    Frequency freq, TelemetryMode mode)
        : name_(name)
        , stream_id_(stream_id)
        , frequency_(freq)
        , mode_(mode)
        , sequence_(0)
        , source_count_(0)
        , payload_size_(0)
        , tick_interval_ms_(1000 / FreqToHz(freq))
        , last_tick_time_(0)
    {
        for (size_t i = 0; i < MAX_SOURCES; i++) {
            sources_[i] = {};
        }
    }

    template<typename T>
    void add_source(FastTopic<T>* topic) {
        if (source_count_ >= MAX_SOURCES) return;
        sources_[source_count_].topic_ptr = static_cast<const void*>(topic);
        sources_[source_count_].data_size = sizeof(T);
        sources_[source_count_].subscribe_fn = [](const void* ptr) -> const uint8_t* {
            const FastTopic<T>* t = static_cast<const FastTopic<T>*>(ptr);
            const T* data = t->subscribe();
            return reinterpret_cast<const uint8_t*>(data);
        };
        sources_[source_count_].valid = true;
        payload_size_ += sizeof(T);
        source_count_++;
    }

    void tick() {
        uint32_t now = HAL_GetTick();
        if (last_tick_time_ != 0 &&
            (now - last_tick_time_) < static_cast<uint32_t>(tick_interval_ms_)) {
            return;
        }
        last_tick_time_ = now;

        if (payload_size_ > MAX_PAYLOAD || source_count_ == 0) return;

        uint8_t payload[MAX_PAYLOAD];
        size_t offset = 0;

        for (size_t i = 0; i < source_count_; i++) {
            if (!sources_[i].valid || !sources_[i].topic_ptr) continue;

            const uint8_t* data = sources_[i].subscribe_fn(sources_[i].topic_ptr);
            if (!data) continue;

            size_t data_size = sources_[i].data_size;
            if (offset + data_size > MAX_PAYLOAD) break;

            memcpy(&payload[offset], data, data_size);
            offset += data_size;
        }

        if (offset == 0) return;

        send_frame(payload, offset);
        sequence_++;
    }

    const char* get_name() const { return name_; }
    uint8_t get_stream_id() const { return stream_id_; }
    size_t get_source_count() const { return source_count_; }
    size_t get_payload_size() const { return payload_size_; }

private:
    void send_frame(const uint8_t* payload, size_t payload_len) {
        uint8_t frame[7 + MAX_PAYLOAD + 4];
        size_t frame_len = 0;

        StreamFrameHeader hdr;
        hdr.header[0] = StreamFrameHeader::HEADER_0;
        hdr.header[1] = StreamFrameHeader::HEADER_1;
        hdr.stream_id = stream_id_;
        hdr.sequence = sequence_;
        hdr.payload_length = static_cast<uint16_t>(payload_len);

        memcpy(&frame[frame_len], &hdr, sizeof(hdr));
        frame_len += sizeof(hdr);

        memcpy(&frame[frame_len], payload, payload_len);
        frame_len += payload_len;

        uint16_t crc = crc16(frame, frame_len);

        StreamFrameTail tail;
        tail.crc16 = crc;
        tail.tail[0] = StreamFrameTail::TAIL_0;
        tail.tail[1] = StreamFrameTail::TAIL_1;

        memcpy(&frame[frame_len], &tail, sizeof(tail));
        frame_len += sizeof(tail);

        if (mode_ == TelemetryMode::RTT) {
            SEGGER_RTT_Write(0, frame, frame_len);
        }
    }

    static uint16_t crc16(const uint8_t* data, size_t len) {
        uint16_t crc = 0xFFFF;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (int j = 0; j < 8; j++) {
                if (crc & 1) {
                    crc = (crc >> 1) ^ 0xA001;
                } else {
                    crc >>= 1;
                }
            }
        }
        return crc;
    }

    const char* name_;
    uint8_t stream_id_;
    Frequency frequency_;
    TelemetryMode mode_;
    uint16_t sequence_;
    size_t source_count_;
    size_t payload_size_;
    uint32_t tick_interval_ms_;
    uint32_t last_tick_time_;
    SourceInfo sources_[MAX_SOURCES];
};

class TelemetryStreamManager {
public:
    static constexpr size_t MAX_STREAMS = ER_TELEMETRY_MAX_STREAMS;

    static TelemetryStreamManager& instance() {
        static TelemetryStreamManager inst;
        return inst;
    }

    bool register_stream(TelemetryStream* stream) {
        if (stream_count_ >= MAX_STREAMS) return false;
        streams_[stream_count_] = stream;
        stream_count_++;
        return true;
    }

    void tick_all() {
        for (size_t i = 0; i < stream_count_; i++) {
            if (streams_[i]) {
                streams_[i]->tick();
            }
        }
    }

    size_t get_stream_count() const { return stream_count_; }

    TelemetryStream* get_stream(size_t index) {
        if (index >= stream_count_) return nullptr;
        return streams_[index];
    }

private:
    TelemetryStreamManager() : stream_count_(0) {
        for (size_t i = 0; i < MAX_STREAMS; i++) {
            streams_[i] = nullptr;
        }
    }

    TelemetryStream* streams_[MAX_STREAMS];
    size_t stream_count_;
};

}
