#pragma once

#include "ChassisKinematics.hpp"
#include "Common/Utils.hpp"
#include <cmath>
#include <cstdint>

namespace ER {
namespace Algorithms {

using namespace ER::Utils::Constants;

class StringForwardKinematics : public ForwardKinematicsBase {
private:
    float R;
    float S;
    float ChassisVx = 0.0f;
    float ChassisVy = 0.0f;
    float ChassisVw = 0.0f;
    float current_steer_angles[4] = {0};
    float Wheel_Azimuth[4];
    float Phase[4];

public:
    StringForwardKinematics(float r, float s, float wheel_azimuth[4], float phase[4])
        : R(r), S(s) {
        for (int i = 0; i < 4; i++) {
            Wheel_Azimuth[i] = wheel_azimuth[i];
            current_steer_angles[i] = 0.0f;
            Phase[i] = phase[i];
        }
    }

    void forwardKinematics() {
        float wheel_vx = 0.0f, wheel_vy = 0.0f;
        int validWheels = 0;

        ChassisVx = 0.0f;
        ChassisVy = 0.0f;
        ChassisVw = 0.0f;

        for (int i = 0; i < 4; i++) {
            wheel_vx = Get_w(i) * S * cosf(current_steer_angles[i] - Phase[i]);
            wheel_vy = Get_w(i) * S * sinf(current_steer_angles[i] - Phase[i]);

            ChassisVx += wheel_vx;
            ChassisVy += wheel_vy;
            validWheels++;

            ChassisVw += (Get_w(i) * S * sinf((current_steer_angles[i] - Phase[i]) - Wheel_Azimuth[i])) / R;
        }

        if (validWheels > 0) {
            ChassisVx /= validWheels;
            ChassisVy /= validWheels;
            ChassisVw /= validWheels;
        } else {
            ChassisVx = 0;
            ChassisVy = 0;
            ChassisVw = 0;
        }
    }

    void stringForwardKinematics(float w0, float w1, float w2, float w3) {
        Set_w0w1w2w3(w0, w1, w2, w3);
        forwardKinematics();
    }

    void setCurrentSteerAngles(float angle, int index) {
        if (index >= 0 && index < 4) {
            current_steer_angles[index] = angle;
        }
    }

    float getRadius() const { return R; }
    float getScaling() const { return S; }
    float getChassisVx() const { return ChassisVx; }
    float getChassisVy() const { return ChassisVy; }
    float getChassisVw() const { return ChassisVw; }
    float getWheelAzimuth(int index) const { return (index >= 0 && index < 4) ? Wheel_Azimuth[index] : 0.0f; }
};

class StringInverseDynamics : public InverseDynamicsBase {
private:
    float R;
    float S;
    float MotorTorque[4] = {0};
    float Wheel_Azimuth[4];
    float current_steer_angles[4] = {0};
    float Phase[4];

public:
    StringInverseDynamics(float r, float s, float wheel_azimuth[4], float phase[4])
        : R(r), S(s) {
        for (int i = 0; i < 4; i++) {
            MotorTorque[i] = 0.0f;
            Wheel_Azimuth[i] = wheel_azimuth[i];
            current_steer_angles[i] = 0.0f;
            Phase[i] = phase[i];
        }
    }

    void inverseDynamics() {
        for (int i = 0; i < 4; i++) {
            MotorTorque[i] = (GetFx() / 4.0f) * cosf(current_steer_angles[i] - Phase[i]) 
                           + (GetFy() / 4.0f) * sinf(current_steer_angles[i] - Phase[i]) 
                           - (GetTorque() / 4.0f) / R * S * sinf(Wheel_Azimuth[i] - (current_steer_angles[i] - Phase[i]));
        }
    }

    void stringInverseDynamics(float fx, float fy, float torque) {
        Set_FxFyTor(fx, fy, torque);
        inverseDynamics();
    }

    void setCurrentSteerAngles(float angle, int index) {
        if (index >= 0 && index < 4) {
            current_steer_angles[index] = angle;
        }
    }

    float getMotorTorque(int index) const {
        if (index >= 0 && index < 4) return MotorTorque[index];
        return 0.0f;
    }

    float getCurrentSteerAngles(int index) const { return (index >= 0 && index < 4) ? current_steer_angles[index] : 0.0f; }
    float getWheelAzimuth(int index) const { return (index >= 0 && index < 4) ? Wheel_Azimuth[index] : 0.0f; }
};

class StringInverseKinematics : public InverseKinematicsBase {
private:
    float Vx = 0.0f;
    float Vy = 0.0f;
    float Vw = 0.0f;
    float R;
    float S;
    float Motor_wheel[4] = {0};
    float Motor_direction[4] = {0};
    float Wheel_Azimuth[4];
    float current_steer_angles[4] = {0};
    float Phase[4];

    float normalizeAngle(float angle, float tar_angle) {
        return ER::Utils::normalize_angle(angle);
    }

    void steerMotorKinematicsNearestTransposition() {
        for (int i = 0; i < 4; i++) {
            float tmp_delta_angle = ER::Utils::normalize_angle(Motor_direction[i] - current_steer_angles[i]);

            if (-HALF_PI <= tmp_delta_angle && tmp_delta_angle <= HALF_PI) {
                Motor_direction[i] = tmp_delta_angle + current_steer_angles[i];
            } else {
                Motor_direction[i] = ER::Utils::normalize_angle(tmp_delta_angle + PI) + current_steer_angles[i];
                Motor_wheel[i] *= -1.0f;
            }
        }
    }

    void calculateVelocities() {
        Vx = GetSpeedGain() * GetSignal_x();
        Vy = GetSpeedGain() * GetSignal_y();
        Vw = GetRotationalGain() * GetSignal_w();
    }

public:
    StringInverseKinematics(float r, float s, float wheel_azimuth[4], float phase[4])
        : R(r), S(s) {
        for (int i = 0; i < 4; i++) {
            Motor_wheel[i] = 0.0f;
            Motor_direction[i] = 0.0f;
            Wheel_Azimuth[i] = wheel_azimuth[i];
            Phase[i] = phase[i];
        }
    }

    void inverseKinematics() {
        for (int i = 0; i < 4; i++) {
            float tmp_velocity_x, tmp_velocity_y, tmp_velocity_modulus;

            tmp_velocity_x = Vx - Vw * R * sinf(Wheel_Azimuth[i]);
            tmp_velocity_y = Vy + Vw * R * cosf(Wheel_Azimuth[i]);
            
            tmp_velocity_modulus = sqrtf(tmp_velocity_x * tmp_velocity_x + tmp_velocity_y * tmp_velocity_y) / S;

            Motor_wheel[i] = tmp_velocity_modulus * RAD_PER_SEC_TO_RPM;

            if (tmp_velocity_modulus < 0.05f) {
                Motor_direction[i] = current_steer_angles[i];
                Motor_wheel[i] = 0.0f;
            } else {
                Motor_direction[i] = atan2f(tmp_velocity_y, tmp_velocity_x) + Phase[i];
            }
        }
        steerMotorKinematicsNearestTransposition();
    }

    void stringInverseKinematics(float vx, float vy, float vw, float phase, float speed_gain, float rotate_gain) {
        SetPhase(phase);
        SetSpeedGain(speed_gain);
        SetRotationalGain(rotate_gain);
        SetSignal_xyw(vx, vy, vw);
        calculateVelocities();
        inverseKinematics();
    }

    void setCurrentSteerAngles(float angle, int index) {
        if (index >= 0 && index < 4) {
            current_steer_angles[index] = angle;
        }
    }

    float getMotorWheel(int index) const {
        if (index >= 0 && index < 4) return Motor_wheel[index];
        return 0.0f;
    }

    float getMotorDirection(int index) const {
        if (index >= 0 && index < 4) return Motor_direction[index];
        return 0.0f;
    }

    float getVx() const { return Vx; }
    float getVy() const { return Vy; }
    float getVw() const { return Vw; }
    float getWheelAzimuth(int index) const { return (index >= 0 && index < 4) ? Wheel_Azimuth[index] : 0.0f; }
    float getCurrentSteerAngles(int index) const { return (index >= 0 && index < 4) ? current_steer_angles[index] : 0.0f; }
};

}
}
