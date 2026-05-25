#pragma once

#include <cmath>

namespace ER {
namespace Algorithms {

class SlopePlanning {
public:
    SlopePlanning(float increase_value = 0.0f, float decrease_value = 0.0f)
        : Increase_Value(increase_value), Decrease_Value(decrease_value),
          Now_Planning(0.0f), Now_Real(0.0f), Target(0.0f), Out(0.0f) {}

    void update(float target, float feedback) {
        Target = target;
        Now_Real = feedback;

        if ((Target >= Now_Real && Now_Real >= Now_Planning) ||
            (Target <= Now_Real && Now_Real <= Now_Planning)) {
            Out = Now_Real;
        }

        float diff = Target - Now_Planning;
        float abs_diff = fabsf(diff);
        float step = (diff > 0.0f) ? Increase_Value : Decrease_Value;

        if (abs_diff > step) {
            Out += (diff > 0.0f) ? step : -step;
        } else {
            Out = Target;
        }

        Now_Planning = Out;
    }

    float GetOut() const { return Out; }
    float GetNowPlanning() const { return Now_Planning; }
    float GetTarget() const { return Target; }

    void SetNowReal(float now_real) { Now_Real = now_real; }
    void SetIncreaseValue(float value) { Increase_Value = value; }
    void SetDecreaseValue(float value) { Decrease_Value = value; }
    void SetTarget(float target) { Target = target; }

private:
    float Increase_Value, Decrease_Value, Now_Planning, Now_Real, Target, Out;
};

}
}
