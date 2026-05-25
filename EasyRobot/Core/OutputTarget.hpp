#pragma once

#include "../Core/Types.hpp"
#include <cstdint>

namespace ER {
namespace Core {

struct OutputCommand {
    float values[8] = {0.0f};
    uint32_t timestamp = 0;
    bool valid = false;
    
    float& operator[](size_t idx) { return values[idx]; }
    const float& operator[](size_t idx) const { return values[idx]; }
};

class IOutputTarget {
public:
    virtual ~IOutputTarget() = default;
    
    virtual void apply_output(const OutputCommand& cmd) = 0;
    virtual size_t get_output_count() const = 0;
    virtual const char* get_name() const = 0;
};

}
}
