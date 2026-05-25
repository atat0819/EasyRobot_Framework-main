#pragma once

#include <cmath>
#include <algorithm>
#include <cstdint>



namespace ER {
namespace Algorithms {

template<uint8_t N>
class PowerControlBase {
public:
    void SetMotorParameters(uint8_t index, float current, float velocity, float* coeffs) {
        if (index >= N) return;
        params_[index].current = current;
        params_[index].velocity = velocity;
        for (int i = 0; i < 6; i++) {
            params_[index].coeffs[i] = coeffs[i];
        }
        params_[index].power = coeffs[0] +
            current * coeffs[1] +
            velocity * coeffs[2] +
            current * velocity * coeffs[3] +
            current * current * coeffs[4] +
            velocity * velocity * coeffs[5];
    }

    float GetPower(uint8_t index) const {
        if (index >= N) return 0.0f;
        return params_[index].power;
    }

    float GetCurrent(uint8_t index) const {
        if (index >= N) return 0.0f;
        return params_[index].current;
    }

    float GetVelocity(uint8_t index) const {
        if (index >= N) return 0.0f;
        return params_[index].velocity;
    }

protected:
    struct MotorParams {
        float current = 0.0f;
        float velocity = 0.0f;
        float power = 0.0f;
        float coeffs[6] = {0};
    };
    MotorParams params_[N];
};

template<uint8_t N>
class PowerControl : public PowerControlBase<N> {
public:
    PowerControl() {
        for (int i = 0; i < N; i++) {
            Current[i] = 0.0f;
            a[i] = b[i] = c[i] = delta[i] = 0.0f;
        }
        GenerateElectricity = PowerConsumption = PowerTotal = PowerMax = 0.0f;
        rho = eta = A = B = C = Delta = 0.0f;
    }

    void AttenuatedPower(float* I, float* V, float* K, float CorrectionConstant, float PowerMax_) {
        GenerateElectricity = PowerConsumption = PowerTotal = 0.0f;

        for (uint8_t i = 0; i < N; i++) {
            this->SetMotorParameters(i, I[i], V[i], K);
            float power = this->GetPower(i);
            if (power < 0) GenerateElectricity += power;
            else PowerConsumption += power;
            PowerTotal += power;
        }
        PowerTotal += CorrectionConstant;

        if (PowerTotal < PowerMax_) {
            for (uint8_t i = 0; i < N; i++) Current[i] = I[i];
        } else {
            if (PowerConsumption > 1e-4f) {
                rho = ((PowerMax_ - CorrectionConstant) - GenerateElectricity) / PowerConsumption;
            } else {
                rho = 1.0f;
            }
            rho = std::clamp(rho, 0.0f, 1.0f);

            for (int i = 0; i < N; i++) {
                a[i] = K[4];
                b[i] = K[1] + K[3] * V[i];
                c[i] = (-rho) * this->GetPower(i) + K[0] + K[2] * V[i] + K[5] * V[i] * V[i];
                delta[i] = b[i] * b[i] - 4 * a[i] * c[i];

                if (fabsf(a[i]) < 1e-6f) {
                    Current[i] = 0.0f;
                } else if (delta[i] < 0) {
                    Current[i] = 0.0f;
                } else if (delta[i] == 0) {
                    Current[i] = -b[i] / (2 * a[i]);
                } else {
                    float X1 = (-b[i] + sqrtf(delta[i])) / (2 * a[i]);
                    float X2 = (-b[i] - sqrtf(delta[i])) / (2 * a[i]);
                    Current[i] = (fabsf(I[i] - X1) < fabsf(I[i] - X2)) ? X1 : X2;
                }
            }
        }
    }

    void DecayingCurrent(float* I, float* V, float* K, float* I_other,
                         float CorrectionConstant, float PowerMax_) {
        GenerateElectricity = PowerConsumption = PowerTotal = 0.0f;
        A = B = C = 0.0f;

        for (uint8_t i = 0; i < N; i++) {
            this->SetMotorParameters(i, I[i], V[i], K);
            float power = this->GetPower(i);
            if (power < 0) GenerateElectricity += power;
            else PowerConsumption += power;
            PowerTotal += power;
        }
        PowerTotal += CorrectionConstant;

        if (PowerTotal < PowerMax_) {
            for (uint8_t i = 0; i < N; i++) Current[i] = I[i];
        } else {
            for (int i = 0; i < N; i++) {
                A += K[4] * (I[i] + I_other[i]) * (I[i] + I_other[i]);
                B += K[1] * (I[i] + I_other[i]) + K[3] * V[i] * (I[i] + I_other[i]);
                C += K[0] + K[2] * V[i] + K[5] * V[i] * V[i];
            }
            C = C - (PowerMax_ + CorrectionConstant);
            Delta = B * B - 4 * A * C;

            if (fabsf(A) < 1e-6f) {
                eta = 0.0f;
            } else if (Delta < 0) {
                eta = 0.0f;
            } else {
                float X1 = (-B + sqrtf(Delta)) / (2 * A);
                float X2 = (-B - sqrtf(Delta)) / (2 * A);
                bool X1_ok = (X1 >= 0.0f && X1 <= 1.0f);
                bool X2_ok = (X2 >= 0.0f && X2 <= 1.0f);
                if (X1_ok && X2_ok) eta = std::max(X1, X2);
                else if (X1_ok) eta = X1;
                else if (X2_ok) eta = X2;
                else eta = 0.0f;
            }

            for (int i = 0; i < N; i++) Current[i] = eta * I[i];
        }
    }

    float getCurrent(uint8_t i) const {
        if (i >= N) return 0.0f;
        return Current[i];
    }

    float getPowerTotal() const { return PowerTotal; }

private:
    float GenerateElectricity, PowerConsumption, PowerTotal, PowerMax;
    float rho, eta;
    float Current[N];
    float a[N], b[N], c[N], delta[N];
    float A, B, C, Delta;
};

class EnergyRing {
public:
    EnergyRing(float abundanceline, float povertyline, float pmin_restriction)
        : AbundanceLine(abundanceline), PovertyLine(povertyline),
          Pmin_restriction(pmin_restriction), PowerMax(0.0f) {}

    void update(float AbundanceOut, float PovertyOut, float P_referee,
                float CurrentEnergy, bool isShift, bool isPower) {
        if (isPower) {
            PowerMax = 0.8f * P_referee;
        } else {
            float PowerMax_abundance = P_referee - AbundanceOut;
            float PowerMax_poverty = P_referee - PovertyOut;

            if (CurrentEnergy < PovertyLine) {
                PowerMax = 0.8f * P_referee;
            } else if (isShift) {
                PowerMax = PowerMax_poverty;
            } else {
                if (CurrentEnergy >= AbundanceLine) {
                    PowerMax = PowerMax_abundance;
                } else {
                    PowerMax = P_referee;
                }
            }

            Pmin_restriction = 0.7f * P_referee;
            if (PowerMax < Pmin_restriction) PowerMax = Pmin_restriction;
        }
    }

    float GetPowerMax() const { return PowerMax; }
    float GetAbundanceLine() const { return AbundanceLine; }
    float GetPovertyLine() const { return PovertyLine; }

private:
    float AbundanceLine, PovertyLine, Pmin_restriction, PowerMax;
};

class PowerControlStrategy {
public:
    PowerControlStrategy(float abundanceline)
        : last_valid_limit(60.0f), input_limit(60.0f),
          input_energy(0.0f), AbundanceLine(abundanceline) {}

    void Update(bool isSupercapOnline, bool isRefereeOnline,
                float referee_limit, float referee_buffer, float supercap_energy) {
        if (isRefereeOnline) last_valid_limit = referee_limit;

        if (isSupercapOnline && !isRefereeOnline) {
            input_limit = last_valid_limit;
            input_energy = supercap_energy;
        } else if (!isSupercapOnline && isRefereeOnline) {
            if (referee_buffer > 55.0f) {
                input_limit = last_valid_limit;
                input_energy = AbundanceLine;
            } else {
                input_limit = last_valid_limit;
                input_energy = 0.0f;
            }
        } else if (!isSupercapOnline && !isRefereeOnline) {
            input_limit = last_valid_limit;
            input_energy = 0.0f;
        } else {
            input_limit = referee_limit;
            input_energy = supercap_energy;
        }
    }

    float GetInputLimit() const { return input_limit; }
    float GetInputEnergy() const { return input_energy; }

private:
    float last_valid_limit, input_limit, input_energy, AbundanceLine;
};

}
}
