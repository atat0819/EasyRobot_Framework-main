#pragma once

#include "../Core/Types.hpp"
#include <cstdint>

namespace ER {
namespace Core {

struct InputCommand {
    float channels[6] = {0.0f};
    uint8_t switches[2] = {0};
    uint32_t timestamp = 0;
    bool valid = false;
    
    float& vx() { return channels[0]; }
    float& vy() { return channels[1]; }
    float& vw() { return channels[2]; }
    float& channel4() { return channels[3]; }
    float& channel5() { return channels[4]; }
    float& channel6() { return channels[5]; }
    
    const float& vx() const { return channels[0]; }
    const float& vy() const { return channels[1]; }
    const float& vw() const { return channels[2]; }
    const float& channel4() const { return channels[3]; }
    const float& channel5() const { return channels[4]; }
    const float& channel6() const { return channels[5]; }
    
    uint8_t& s1() { return switches[0]; }
    uint8_t& s2() { return switches[1]; }
    const uint8_t& s1() const { return switches[0]; }
    const uint8_t& s2() const { return switches[1]; }
};

class IInputProvider {
public:
    virtual ~IInputProvider() = default;
    
    virtual InputCommand get_input() = 0;
    virtual bool is_valid() const = 0;
    virtual const char* get_name() const = 0;
};

}
}
