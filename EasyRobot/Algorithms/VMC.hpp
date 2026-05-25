#pragma once

#include <cmath>

namespace ER {
namespace Algorithms {

class VMC {
public:
    VMC(float l1, float l2, float kx, float kz, float bx, float bz)
        : L1(l1), L2(l2), Kx(kx), Kz(kz), Bx(bx), Bz(bz) {
        x = 0;
        z = 0;
        L = sqrtf(L1 * L1 + L2 * L2);
        float denom = 2.0f * L1 * L2;
        if (denom < 1e-6f) {
            gama = 0.0f;
        } else {
            float cos_gama = (L1 * L1 + L2 * L2 - L * L) / denom;
            if (cos_gama > 1.0f) cos_gama = 1.0f;
            if (cos_gama < -1.0f) cos_gama = -1.0f;
            gama = acosf(cos_gama);
        }
    }

    void FK();
    void Jacobian();
    void fictitiousForce(float target_pitch2, float target_pitch1);
    void vmcUpdate(float target_pitch2, float target_pitch1);

    void setTheta(float theta1_, float theta2_) {
        theta1 = theta1_ * 3.14159265f / 180.0f;
        theta2 = theta2_ * 3.14159265f / 180.0f;
    }

    void setThetaDot(float velocity1, float velocity2) {
        theta1_dot = velocity1;
        theta2_dot = velocity2;
    }

    float getT1() const { return T1; }
    float getT2() const { return T2; }

private:
    float x, x_dot;
    float z, z_dot;
    float L1, L2;
    float theta1, theta2;
    float J00, J01, J10, J11;
    float Kx, Kz;
    float Bx, Bz;
    float target_x, target_z;
    float theta1_dot, theta2_dot;
    float Fx, Fz;
    float T1, T2;
    float L, gama, target_theta;
};

inline void VMC::FK() {
    x = L1 * cosf(theta1) + L2 * cosf(theta1 + theta2);
    z = L1 * sinf(theta1) + L2 * sinf(theta1 + theta2);
}

inline void VMC::Jacobian() {
    J00 = -L1 * sinf(theta1) - L2 * sinf(theta1 + theta2);
    J01 = -L2 * sinf(theta1 + theta2);
    J10 = L1 * cosf(theta1) + L2 * cosf(theta1 + theta2);
    J11 = L2 * cosf(theta1 + theta2);
}

inline void VMC::fictitiousForce(float target_pitch2, float target_pitch1) {
    float target_theta1 = target_pitch1 * 3.14159265f / 180.0f;
    float target_theta2 = target_pitch2 * 3.14159265f / 180.0f;
    
    target_x = L1 * cosf(target_theta1) + L2 * cosf(target_theta1 + target_theta2);
    target_z = L1 * sinf(target_theta1) + L2 * sinf(target_theta1 + target_theta2);
    
    float x_error = target_x - x;
    float z_error = target_z - z;
    
    Fx = Kx * x_error - Bx * x_dot;
    Fz = Kz * z_error - Bz * z_dot;
}

inline void VMC::vmcUpdate(float target_pitch2, float target_pitch1) {
    FK();
    Jacobian();
    fictitiousForce(target_pitch2, target_pitch1);
    
    float det_J = J00 * J11 - J01 * J10;
    if (fabsf(det_J) < 1e-6f) {
        T1 = 0;
        T2 = 0;
        return;
    }
    
    T1 = (J11 * Fx - J01 * Fz) / det_J;
    T2 = (-J10 * Fx + J00 * Fz) / det_J;
}

}
}
