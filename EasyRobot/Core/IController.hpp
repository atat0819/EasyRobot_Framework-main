#pragma once

#include "InputProvider.hpp"
#include "OutputTarget.hpp"
#include "BaseModule.hpp"
#include <cstdint>

namespace ER {
namespace Core {

class IController : public BaseModule {
public:
    IController(const char* name, Frequency freq) 
        : BaseModule(name, freq) {}
    
    virtual ~IController() = default;
    
    virtual void set_input_provider(IInputProvider* provider) = 0;
    virtual void add_output_target(IOutputTarget* target) = 0;
    virtual void remove_output_target(IOutputTarget* target) = 0;
    
    virtual void set_input_channel_mapping(
        size_t input_channel, 
        size_t output_index,
        float scale = 1.0f,
        float offset = 0.0f) = 0;
};

}
}
