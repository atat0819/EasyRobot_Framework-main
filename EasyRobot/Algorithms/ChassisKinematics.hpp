#pragma once

#include "IKinematics.hpp"
#include <cmath>

namespace ER {
namespace Algorithms {

class ForwardKinematicsBase {
public:
    ForwardKinematicsBase() {
        for (int i = 0; i < 4; i++) w[i] = 0.0f;
    }
    virtual ~ForwardKinematicsBase() = default;

    void Set_w0w1w2w3(float w0, float w1, float w2, float w3) {
        w[0] = w0; w[1] = w1; w[2] = w2; w[3] = w3;
    }

    float Get_w(int index) const {
        if (index >= 0 && index < 4) return w[index];
        return 0.0f;
    }

protected:
    float w[4];
};

class InverseDynamicsBase {
public:
    InverseDynamicsBase() : Fx(0.0f), Fy(0.0f), Torque(0.0f) {}
    virtual ~InverseDynamicsBase() = default;

    float GetFx() const { return Fx; }
    float GetFy() const { return Fy; }
    float GetTorque() const { return Torque; }

    void Set_FxFyTor(float fx, float fy, float torque) {
        Fx = fx; Fy = fy; Torque = torque;
    }

protected:
    float Fx, Fy, Torque;
};

class InverseKinematicsBase {
public:
    InverseKinematicsBase()
        : Signal_x(0.0f), Signal_y(0.0f), Signal_w(0.0f),
          Phase(0.0f), SpeedGain(1.0f), RotationalGain(1.0f) {}
    virtual ~InverseKinematicsBase() = default;

    void SetSignal_xyw(float x, float y, float w_) {
        Signal_x = x; Signal_y = y; Signal_w = w_;
    }
    void SetPhase(float phase) { Phase = phase; }
    void SetSpeedGain(float gain) { SpeedGain = gain; }
    void SetRotationalGain(float gain) { RotationalGain = gain; }

    float GetSignal_x() const { return Signal_x; }
    float GetSignal_y() const { return Signal_y; }
    float GetSignal_w() const { return Signal_w; }
    float GetPhase() const { return Phase; }
    float GetSpeedGain() const { return SpeedGain; }
    float GetRotationalGain() const { return RotationalGain; }

protected:
    float Signal_x, Signal_y, Signal_w;
    float Phase, SpeedGain, RotationalGain;
};

class Omni_FK : public ForwardKinematicsBase {
public:
    Omni_FK(float r, float s, float n, float wheel_azimuth[4], float wheel_direction[4])
        : R(r), S(s), N(n), ChassisVx(0.0f), ChassisVy(0.0f), ChassisVw(0.0f)
    {
        for (int i = 0; i < 4; i++) {
            WheelAzimuth[i] = wheel_azimuth[i];
            WheelDirection[i] = wheel_direction[i];
        }
    }

    void ForKinematics() {
        float wheel_vx = 0.0f, wheel_vy = 0.0f;
        ChassisVx = 0.0f; ChassisVy = 0.0f; ChassisVw = 0.0f;

        for (int i = 0; i < 4; i++) {
            wheel_vx = S * Get_w(i) * cosf(WheelAzimuth[i]);
            wheel_vy = S * Get_w(i) * sinf(WheelAzimuth[i]);
            ChassisVx += wheel_vx;
            ChassisVy += wheel_vy;
            float delta_angle = WheelAzimuth[i] - WheelDirection[i];
            ChassisVw += (Get_w(i) * S * sinf(delta_angle)) / R;
        }
        ChassisVx /= (N / 2);
        ChassisVy /= (N / 2);
        ChassisVw /= N;
    }

    void OmniForKinematics(float w0, float w1, float w2, float w3) {
        Set_w0w1w2w3(w0, w1, w2, w3);
        ForKinematics();
    }

    float GetChassisVx() const { return ChassisVx; }
    float GetChassisVy() const { return ChassisVy; }
    float GetChassisVw() const { return ChassisVw; }
    float GetWheelAzimuth(int index) { return WheelAzimuth[index]; }
    float GetWheelDirection(int index) { return WheelDirection[index]; }

private:
    float R, S, N;
    float ChassisVx, ChassisVy, ChassisVw;
    float WheelAzimuth[4], WheelDirection[4];
};

class Omni_ID : public InverseDynamicsBase {
public:
    Omni_ID(float r, float s, float n, float wheel_azimuth[4], float wheel_direction[4])
        : R(r), S(s), N(n)
    {
        for (int i = 0; i < 4; i++) {
            MotorTorque[i] = 0.0f;
            WheelAzimuth[i] = wheel_azimuth[i];
            WheelDirection[i] = wheel_direction[i];
        }
    }

    void InverseDynamics() {
        for (int i = 0; i < 4; i++) {
            MotorTorque[i] = (cosf(WheelAzimuth[i]) / (N / 2) * GetFx() +
                              sinf(WheelAzimuth[i]) / (N / 2) * GetFy() +
                              (R * sinf(WheelAzimuth[i] - WheelDirection[i])) / N * GetTorque()) * S;
        }
    }

    void OmniInvDynamics(float fx, float fy, float torque) {
        Set_FxFyTor(fx, fy, torque);
        InverseDynamics();
    }

    float GetMotorTorque(int index) const {
        if (index >= 0 && index < 4) return MotorTorque[index];
        return 0.0f;
    }

private:
    float R, S, N;
    float MotorTorque[4];
    float WheelAzimuth[4], WheelDirection[4];
};

class Omni_IK : public InverseKinematicsBase, public IKinematics {
public:
    Omni_IK(float r, float s, const float wheel_azimuth[4], const float wheel_direction[4])
        : R(r), S(s), Vx(0.0f), Vy(0.0f), Vw(0.0f)
    {
        for (int i = 0; i < 4; i++) {
            Motor[i] = 0.0f;
            WheelAzimuth[i] = wheel_azimuth[i];
            WheelDirection[i] = wheel_direction[i];
        }
    }

    void CalculateVelocities() {
        Vx = GetSpeedGain() * GetSignal_x();
        Vy = GetSpeedGain() * GetSignal_y();
        Vw = GetRotationalGain() * GetSignal_w();
    }

    void InvKinematics() {
        for (int i = 0; i < 4; i++) {
            Motor[i] = (cosf(WheelAzimuth[i]) * Vx +
                        sinf(WheelAzimuth[i]) * Vy +
                        Vw * R * sinf(WheelAzimuth[i] - WheelDirection[i])) / S;
        }
    }

    void OmniInvKinematics(float vx, float vy, float vw, float phase,
                           float speed_gain, float rotate_gain) {
        SetPhase(phase);
        SetSpeedGain(speed_gain);
        SetRotationalGain(rotate_gain);
        SetSignal_xyw(vx, vy, vw);
        CalculateVelocities();
        InvKinematics();
    }

    void inverse_kinematics(float vx, float vy, float vw, WheelOutput out[4]) override {
        OmniInvKinematics(vx, vy, vw, 0.0f, 1.0f, 1.0f);
        for (int i = 0; i < 4; i++) {
            out[i].speed = Motor[i];
            out[i].angle = 0.0f;
        }
    }

    float GetMotor(int index) const {
        if (index >= 0 && index < 4) return Motor[index];
        return 0.0f;
    }

    float GetVx() const { return Vx; }
    float GetVy() const { return Vy; }
    float GetVw() const { return Vw; }

private:
    float R, S, Vx, Vy, Vw;
    float Motor[4];
    float WheelAzimuth[4], WheelDirection[4];
};

}
}
