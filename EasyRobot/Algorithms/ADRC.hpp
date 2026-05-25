#pragma once

#include "IController.hpp"
#include <algorithm>
#include <cmath>

namespace ER {
namespace Algorithms {

class AdrcBase {
public:
    AdrcBase() : H(0.0f), wc(0.0f), w0(0.0f), b0(0.0f), min_val(0.0f), max_val(0.0f) {}
    ~AdrcBase() = default;

    float GetH() const { return H; }
    float GetWc() const { return wc; }
    float GetW0() const { return w0; }
    float GetB0() const { return b0; }
    float GetMin() const { return min_val; }
    float GetMax() const { return max_val; }

    void Set_WcW0B0H(float wc_, float w0_, float b0_, float h_) {
        wc = wc_;
        w0 = w0_;
        b0 = b0_;
        H = h_;
    }

    void SetMinMax(float min, float max) {
        min_val = min;
        max_val = max;
    }

protected:
    float H;
    float wc;
    float w0;
    float b0;
    float min_val;
    float max_val;
};

class FirstLADRC : public AdrcBase, public IController {
public:
    FirstLADRC(float wc_, float w0_, float b0_, float h_, float max)
        : KP(0), Beta1(0), Beta2(0), U0(0), U(0), E(0), Z1(0), Z2(0)
    {
        SetMinMax(-max, max);
        Set_WcW0B0H(wc_, w0_, b0_, h_);
    }

    float update(float input, float feedback) {
        leso_1(feedback);
        lsef_1(input);
        U = std::clamp(U, GetMin(), GetMax());
        return U;
    }

    float update(float target, float feedback, float dt) override {
        if (dt > 0.0f && std::abs(dt - H) > 0.0001f) {
            H = dt;
        }
        return update(target, feedback);
    }

    void reset() override {
        Z1 = 0.0f;
        Z2 = 0.0f;
        U = 0.0f;
    }

    float GetZ1() const { return Z1; }
    float GetZ2() const { return Z2; }
    float GetU() const { return U; }

private:
    void lsef_1(float target) {
        KP = GetWc();
        U0 = KP * (target - Z1);
        float b0 = GetB0();
        if (std::abs(b0) < 1e-6f) {
            b0 = 1e-6f;
        }
        U = (U0 - Z2) / b0;
    }

    void leso_1(float feedback) {
        Beta1 = 2.0f * GetW0();
        Beta2 = GetW0() * GetW0();
        E = feedback - Z1;
        Z1 += GetH() * (Beta1 * E + Z2 + GetB0() * U);
        Z2 += GetH() * (Beta2 * E);
    }

    float KP, Beta1, Beta2, U0, U, E, Z1, Z2;
};

class SecondLADRC : public AdrcBase, public IController {
public:
    SecondLADRC(float wc_, float w0_, float b0_, float h_, float r_, float max)
        : KP(0), KD(0), Beta1(0), Beta2(0), Beta3(0),
          U0(0), U(0), E(0), Z1(0), Z2(0), Z3(0), V1(0), V2(0), R(r_)
    {
        SetMinMax(-max, max);
        Set_WcW0B0H(wc_, w0_, b0_, h_);
    }

    float update(float input, float feedback) {
        td_2(input);
        leso_2(feedback);
        lsef_2();
        U = std::clamp(U, GetMin(), GetMax());
        return U;
    }

    float update(float target, float feedback, float dt) override {
        if (dt > 0.0f && std::abs(dt - H) > 0.0001f) {
            H = dt;
        }
        return update(target, feedback);
    }

    void reset() override {
        Z1 = 0.0f; Z2 = 0.0f; Z3 = 0.0f;
        V1 = 0.0f; V2 = 0.0f;
        U = 0.0f;
    }

    float GetZ1() const { return Z1; }
    float GetZ2() const { return Z2; }
    float GetZ3() const { return Z3; }
    float GetV1() const { return V1; }
    float GetV2() const { return V2; }
    float GetU() const { return U; }

    void SetR(float r_) { R = r_; }

private:
    void lsef_2() {
        KP = GetWc() * GetWc();
        KD = 2.0f * GetWc();
        U0 = KP * (V1 - Z1) + KD * (V2 - Z2);
        float b0 = GetB0();
        if (std::abs(b0) < 1e-6f) {
            b0 = 1e-6f;
        }
        U = (U0 - Z3) / b0;
    }

    void leso_2(float feedback) {
        Beta1 = 3.0f * GetW0();
        Beta2 = 3.0f * GetW0() * GetW0();
        Beta3 = GetW0() * GetW0() * GetW0();
        E = feedback - Z1;
        Z1 += GetH() * (Z2 + Beta1 * E);
        Z2 += GetH() * (Z3 + GetB0() * U + Beta2 * E);
        Z3 += GetH() * (Beta3 * E);
    }

    void td_2(float input) {
        float fh = -R * R * (V1 - input) - 2 * R * V2;
        V1 += V2 * GetH();
        V2 += fh * GetH();
    }

    float KP, KD, Beta1, Beta2, Beta3, U0, U, E;
    float Z1, Z2, Z3, V1, V2, R;
};

}
}
