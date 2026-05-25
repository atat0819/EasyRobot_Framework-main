#pragma once

#include <cmath>

namespace ER {
namespace Algorithms {

class KalmanFilter {
public:
    KalmanFilter(float T_Q = 0.0001f, float T_R = 0.0001f)
        : X_last(0.0f), X_mid(0.0f), X_now(0.0f),
          P_mid(0.0f), P_now(0.0f), P_last(1000.0f),
          kg(0.0f), A(1.0f), Q(T_Q), R(T_R), H(1.0f)
    {}

    float filter(float dat) {
        X_mid = A * X_last;
        P_mid = A * P_last + Q;
        kg = P_mid / (P_mid + R);
        X_now = X_mid + kg * (dat - X_mid);
        P_now = (1 - kg) * P_mid;
        P_last = P_now;
        X_last = X_now;
        return X_now;
    }

    void reinit(float T_Q, float T_R) {
        Q = T_Q;
        R = T_R;
        X_last = 0.0f;
        P_last = 1000.0f;
    }

    float getState() const { return X_now; }
    float getPrediction() const { return X_mid; }
    float getGain() const { return kg; }

private:
    float X_last, X_mid, X_now;
    float P_mid, P_now, P_last;
    float kg, A, Q, R, H;
};

class TDFilter {
public:
    TDFilter(float init_R = 100.0f, float init_H = 0.01f)
        : v1(0.0f), v2(0.0f), R(init_R), H(init_H)
    {}

    float filter(float Input) {
        float fh = -R * R * (v1 - Input) - 2 * R * v2;
        v1 += v2 * H;
        v2 += fh * H;
        return v1;
    }

    void setParams(float new_R, float new_H) {
        R = new_R;
        H = new_H;
    }

    float getDerivative() const { return v2; }
    float getTracking() const { return v1; }

private:
    float v1, v2, R, H;
};

class LPFFilter {
public:
    LPFFilter(float ratio = 0.5f)
        : Last_Out(0.0f), Ratio(ratio)
    {}

    float filter(float Input) {
        float Out = Ratio * Input + (1 - Ratio) * Last_Out;
        Last_Out = Out;
        return Out;
    }

    void setRatio(float ratio) {
        Ratio = (ratio >= 0.0f && ratio <= 1.0f) ? ratio : 0.5f;
    }

    float getOutput() const { return Last_Out; }
    float getRatio() const { return Ratio; }

private:
    float Last_Out, Ratio;
};

class LMFFilter {
public:
    LMFFilter(float limit_ratio = 1.0f)
        : Last_Out(0.0f), Limit_Ratio(limit_ratio)
    {}

    float filter(float Input) {
        float Error = fabsf(Input - Last_Out);
        if (Error > Limit_Ratio) {
            Input = Last_Out;
        }
        Last_Out = Input;
        return Input;
    }

    void setLimit(float limit_ratio) {
        Limit_Ratio = limit_ratio;
    }

    float getOutput() const { return Last_Out; }
    float getLimitRatio() const { return Limit_Ratio; }

private:
    float Last_Out, Limit_Ratio;
};

}
}
