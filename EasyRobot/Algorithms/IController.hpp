#pragma once

#include <cstdint>

namespace ER {
namespace Algorithms {

class IController {
public:
    virtual ~IController() = default;

    virtual float update(float target, float feedback, float dt) = 0;
    virtual void reset() = 0;
};

}
}
