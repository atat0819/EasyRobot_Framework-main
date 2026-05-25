#pragma once

#include <cstdint>

namespace ER {
namespace Algorithms {

class IFeedforward {
public:
    virtual ~IFeedforward() = default;

    virtual float compute(float target) = 0;
    virtual void reset() = 0;
};

}
}
