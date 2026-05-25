#pragma once

#include "IFeedforward.hpp"
#include "Common/Utils.hpp"
#include <cmath>

namespace ER {
namespace Algorithms {

using namespace ER::Utils::Constants;

class UphillFeedforward {
public:
    UphillFeedforward(double m, const double coeffs[4][4], float s)
        : m_(m), slope_(0.0), slope_rad_(0.0), total_force(0.0), S(s), sqrt2(sqrtf(2.0f))
    {
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                p[i][j] = coeffs[i][j];
            }
            Gain[i] = 0.0;
            force[i] = 0.0;
            torque[i] = 0.0f;
        }
    }

    void update(double slope) {
        slope_ = slope;
        slope_rad_ = ER::Utils::deg_to_rad(slope_);
        total_force = m_ * G * sin(slope_rad_);

        for (int i = 0; i < 4; i++) {
            Gain[i] = calculate_gain(slope_, p[i]);
            force[i] = Gain[i] * total_force;
        }
    }

    double calculate_gain(double slope_deg, double* coeffs) {
        return coeffs[0] * slope_deg * slope_deg * slope_deg +
               coeffs[1] * slope_deg * slope_deg +
               coeffs[2] * slope_deg +
               coeffs[3];
    }

    void Omni_ForceToTorque() {
        torque[0] = -sqrt2 * force[0] * S;
        torque[1] = sqrt2 * force[1] * S;
        torque[2] = sqrt2 * force[2] * S;
        torque[3] = -sqrt2 * force[3] * S;
    }

    void Mecanum_ForceToTorque() {
        torque[0] = -force[0] * S;
        torque[1] = -force[1] * S;
        torque[2] = force[2] * S;
        torque[3] = force[3] * S;
    }

    double GetForce(int index) const { return force[index]; }
    double GetGain(int index) const { return Gain[index]; }
    double GetTotalForce() const { return total_force; }
    float GetTorque(int index) const {
        if (index >= 0 && index < 4) return torque[index];
        return 0.0f;
    }

private:
    double m_, slope_, slope_rad_, total_force;
    double Gain[4], p[4][4], force[4];
    float torque[4], S, sqrt2;
};

class AccelerationFeedforward : public IFeedforward {
public:
    AccelerationFeedforward(float k_acc, float dt)
        : last_target_speed(0.0f), acc_ff(0.0f), control_dt(dt), k_acc_(k_acc), feedforward_(0.0f) {}

    float compute(float target) override {
        acc_ff = (target - last_target_speed) / control_dt;
        feedforward_ = k_acc_ * acc_ff;
        last_target_speed = target;
        return feedforward_;
    }

    void reset() override {
        last_target_speed = 0.0f;
        acc_ff = 0.0f;
        feedforward_ = 0.0f;
    }

    float getFeedforward() const { return feedforward_; }

private:
    float last_target_speed, acc_ff, control_dt, k_acc_, feedforward_;
};

class VelocityFeedforward : public IFeedforward {
public:
    VelocityFeedforward(float k_vel, float dt)
        : last_target_angle(0.0f), ff_velocity(0.0f), control_dt(dt), k_vel_(k_vel), feedforward_(0.0f) {}

    float compute(float target) override {
        ff_velocity = (target - last_target_angle) / control_dt;
        feedforward_ = k_vel_ * ff_velocity;
        last_target_angle = target;
        return feedforward_;
    }

    void reset() override {
        last_target_angle = 0.0f;
        ff_velocity = 0.0f;
        feedforward_ = 0.0f;
    }

    float getFeedforward() const { return feedforward_; }

private:
    float last_target_angle, ff_velocity, control_dt, k_vel_, feedforward_;
};

class GravityFeedforward : public IFeedforward {
public:
    GravityFeedforward(float k_gravity, float phi)
        : k_gravity_(k_gravity), phi_(phi), feedforward_(0.0f) {}

    float compute(float theta) override {
        feedforward_ = k_gravity_ * cosf(ER::Utils::deg_to_rad(theta + phi_));
        return feedforward_;
    }

    void reset() override {
        feedforward_ = 0.0f;
    }

    float getFeedforward() const { return feedforward_; }

private:
    float k_gravity_, phi_, feedforward_;
};

class FrictionFeedforward : public IFeedforward {
public:
    FrictionFeedforward(float friction_value)
        : friction_value_(friction_value), feedforward_(0.0f) {}

    float compute(float target) override {
        if (target > 0.0f) feedforward_ = friction_value_;
        else if (target < 0.0f) feedforward_ = -friction_value_;
        else feedforward_ = 0.0f;
        return feedforward_;
    }

    void reset() override {
        feedforward_ = 0.0f;
    }

    float getFeedforward() const { return feedforward_; }

private:
    float friction_value_, feedforward_;
};

class GimbalFullCompensation {
public:
    GimbalFullCompensation(float kJ = 0.0f, float dt = 0.001f,
                            float viscous = 0.0f, float coulomb = 0.0f)
        : k_J(kJ), control_dt(dt), torque(0.0f), friction(0.0f),
          acc_feedforward(0.0f), last_ref_velocity(0.0f), filtered_acc(0.0f),
          ViscousFriction(viscous), CoulombFriction(coulomb) {}

    void update(float feedback_velocity, float ref_velocity) {
        float deadzone = 3.0f;
        float sgn;
        if (feedback_velocity > deadzone) sgn = 1.0f;
        else if (feedback_velocity < -deadzone) sgn = -1.0f;
        else sgn = feedback_velocity / deadzone;

        friction = ViscousFriction * feedback_velocity + sgn * CoulombFriction;

        float ref_acc_raw = (ref_velocity - last_ref_velocity) / control_dt;
        last_ref_velocity = ref_velocity;

        float alpha = 0.15f;
        filtered_acc = filtered_acc * (1.0f - alpha) + ref_acc_raw * alpha;
        acc_feedforward = k_J * filtered_acc;

        torque = friction + acc_feedforward;
    }

    float getTorque() const { return torque; }
    float getFriction() const { return friction; }
    float getAccFeedforward() const { return acc_feedforward; }
    void setKJ(float kJ) { k_J = kJ; }

private:
    float k_J, control_dt, torque, friction, acc_feedforward;
    float last_ref_velocity, filtered_acc, ViscousFriction, CoulombFriction;
};

class UDE {
public:
    UDE(float a, float b) : Output(0.0f), X_dot(0.0f), a_(a), b_(b), Input(0.0f), Feedback(0.0f) {}

    void ResetState() { Output = X_dot = Input = Feedback = 0.0f; }

    void update(float input, float x_dot) {
        Input = input;
        X_dot = x_dot;
        Output = 1.0f / b_ * (X_dot - a_ * Feedback - b_ * Input);
    }

    float getOutput() const { return Output; }

private:
    float Output, X_dot, a_, b_, Input, Feedback;
};

}
}
