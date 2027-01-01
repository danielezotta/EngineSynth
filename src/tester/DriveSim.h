// Minimal car + drivetrain model so the tester can be "driven" with the keyboard:
// engine inertia, torque curve, rev limiter, slipping clutch, sequential box, drag and brakes.
#pragma once
#include "../core/Preset.h"

#include <algorithm>
#include <cmath>

namespace es {

class DriveSim {
public:
    float throttle = 0, brake = 0, clutchPedal = 0;  // inputs 0..1

    void reset(const Preset& p)
    {
        p_ = p;
        we_ = p.idleRpm * kRpmToRad;
        v_ = 0;
        gear_ = 1;
        pending_ = 1;
        shiftTimer_ = 0;
        limiterCut_ = 0;
    }
    // A reload keeps the car moving; a gear the new box doesn't have becomes its top gear, and so does a shift
    // pending into one.
    void setPreset(const Preset& p)
    {
        p_ = p;
        const int top = 1 + (int)p_.simGearRatios.size();
        gear_ = std::min(gear_, top);
        pending_ = std::min(pending_, top);
    }

    void shiftUp()   { requestGear(std::min(gear_ + 1, 1 + (int)p_.simGearRatios.size())); }
    void shiftDown() { requestGear(std::max(gear_ - 1, 0)); }

    void step(float dt)
    {
        if (shiftTimer_ > 0) {
            shiftTimer_ -= dt;
            if (shiftTimer_ <= 0) gear_ = pending_;
        }

        float rpm = we_ / kRpmToRad;
        float thr = throttle;
        const float band = p_.dieselIdleFuel > 0 ? 25.0f : 150.0f;   // a diesel governor holds its idle closely
        float idleOpen = std::clamp((p_.idleRpm + band - rpm) / (2.0f * band), 0.0f, 1.0f) * 0.35f;
        thr = std::max(thr, idleOpen);
        if (rpm >= p_.limiterRpm) limiterCut_ = 0.012f;
        if (limiterCut_ > 0) { thr = 0; limiterCut_ -= dt; }

        const float big = std::max(1.0f, p_.simMaxTorque / 600.0f);   // a truck's engine: its clutch and its drag grow with it
        float te = p_.simMaxTorque * p_.torqueAt(rpm) * thr;
        float tf = big * (12.0f + 0.02f * we_ + (1.0f - thr) * 0.045f * we_);

        float ratio = 0;
        if (gear_ == 0) ratio = -p_.simReverseRatio;
        else if (gear_ >= 2 && gear_ - 2 < (int)p_.simGearRatios.size()) ratio = p_.simGearRatios[gear_ - 2];
        bool engaged = ratio != 0 && shiftTimer_ <= 0;

        float tc = 0;
        float overall = ratio * p_.finalDriveRatio;
        if (engaged) {
            float ww = v_ / p_.wheelRadius * overall;
            float cap = 900.0f * big * (1.0f - clutchPedal);
            tc = std::clamp(200.0f * (we_ - ww), -cap, cap);
        }
        we_ = std::max(0.0f, we_ + (te - tf - tc) / p_.simEngineInertia * dt);

        float fDrive = engaged ? tc * overall * 0.9f / p_.wheelRadius : 0.0f;
        float sign = v_ > 0 ? 1.0f : (v_ < 0 ? -1.0f : 0.0f);
        float fRes = 0.5f * 1.2f * 0.75f * v_ * std::fabs(v_) + sign * (0.015f * p_.simMass * 9.81f + brake * std::max(14000.0f, 6.0f * p_.simMass));
        float nv = v_ + (fDrive - fRes) / p_.simMass * dt;
        if (sign != 0 && nv * v_ < 0 && std::fabs(fDrive) < std::fabs(fRes)) nv = 0;  // brakes stop, never reverse
        v_ = nv;
    }

    float rpm() const { return we_ / kRpmToRad; }
    float speedKph() const { return std::fabs(v_) * 3.6f; }
    int gear() const { return gear_; }   // RBR convention: 0=R, 1=N, 2=1st...

private:
    static constexpr float kRpmToRad = 6.28318530718f / 60.0f;

    void requestGear(int g)
    {
        if (g == gear_ || shiftTimer_ > 0) return;
        pending_ = g;
        shiftTimer_ = 0.06f;
    }

    Preset p_;
    float we_ = 0, v_ = 0, limiterCut_ = 0, shiftTimer_ = 0;
    int gear_ = 1, pending_ = 1;
};

}
