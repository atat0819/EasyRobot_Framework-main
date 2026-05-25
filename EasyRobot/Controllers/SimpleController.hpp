#pragma once

#undef LOG_TAG
#define LOG_TAG "Controller"

#include "../Core/IController.hpp"
#include "../Core/InputProvider.hpp"
#include "../Core/OutputTarget.hpp"
#include "../Core/EasyLog.hpp"
#include <vector>
#include <cstring>

namespace ER {
namespace Controllers {

struct ChannelMapping {
    size_t input_channel;
    size_t output_index;
    float scale;
    float offset;
};

class SimpleController : public Core::IController {
public:
    SimpleController(const char* name, Frequency freq)
        : Core::IController(name, freq)
        , input_provider_(nullptr)
    {}

    void set_input_provider(Core::IInputProvider* provider) override {
        input_provider_ = provider;
    }

    void add_output_target(Core::IOutputTarget* target) override {
        if (target) {
            output_targets_.push_back(target);
        }
    }

    void remove_output_target(Core::IOutputTarget* target) override {
        for (auto it = output_targets_.begin(); it != output_targets_.end(); ++it) {
            if (*it == target) {
                output_targets_.erase(it);
                break;
            }
        }
    }

    void set_input_channel_mapping(
        size_t input_channel, 
        size_t output_index,
        float scale = 1.0f,
        float offset = 0.0f) override 
    {
        ChannelMapping mapping;
        mapping.input_channel = input_channel;
        mapping.output_index = output_index;
        mapping.scale = scale;
        mapping.offset = offset;
        
        mappings_.push_back(mapping);
    }

    bool on_init() override {
        if (!input_provider_) {
            LOG_E("No input provider set!");
            return false;
        }
        return true;
    }

    void on_update() override {
        if (!input_provider_ || output_targets_.empty()) {
            return;
        }

        Core::InputCommand input = input_provider_->get_input();
        if (!input.valid) {
            return;
        }

        Core::OutputCommand output;
        output.timestamp = input.timestamp;
        output.valid = true;

        for (const auto& mapping : mappings_) {
            if (mapping.input_channel < 6 && mapping.output_index < 8) {
                output[mapping.output_index] = 
                    input.channels[mapping.input_channel] * mapping.scale + mapping.offset;
            }
        }

        for (auto* target : output_targets_) {
            target->apply_output(output);
        }
    }

private:
    Core::IInputProvider* input_provider_;
    std::vector<Core::IOutputTarget*> output_targets_;
    std::vector<ChannelMapping> mappings_;
};

}
}
