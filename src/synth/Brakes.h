// Brakes: what the installer's muting of the game's car sound took away with the engine.
//
//  - Pad grind: friction noise, 1-6 kHz, its power with the friction power (pedal x road speed). On its own it is noise
//    among the road's and the wind's, so it is not what tells the ear "brakes".
//  - Whirr: the pads over the disc's slots, a buzz at slots x wheel revolutions (166 Hz at 100 km/h with 12 slots) that
//    rings the caliper and upright around 1 and 2.3 kHz and falls in pitch as the car slows. The two wheels of an axle
//    turn a little apart, so it beats. This is the sound of slotted competition discs under braking.
//  - Squeal: the pad-disc system locks into a mode at a few kHz on some applications; it grows, holds and dies with the
//    conditions. Two partials a percent apart beat. Fresh brakes do it at low speed and moderate pressure, more often on
//    cold discs; worn-in ones (glazed pads, scored discs) on more applications, up to high speed and under a hard pedal.
//  - Groan: stick-slip just before the car stops, a 15-60 Hz train of pulses ringing the uprights at 140 / 260 Hz;
//    mostly through the structure, into the cabin.
//  - The caliper's knock on a sharp apply, the handbrake lever's thunk, and ticks from hot discs at a standstill.
//
// Wear: the brakes wear in with the braking done. Each axle counts its friction work as metres on the brakes (pedal x
// distance); brakeWearKm stage kilometres at rally pace (a tenth of the distance braked) take wear from 0 to 1. With the
// stage clock (BrakeInput::raceTime) a run that starts again starts on fresh brakes, and an engine built in the middle of
// a stage (a replay seek, a preset reload) starts with the wear and the heat that far into it.
//
// Levels: airborne pressure at 1 m from each axle's brakes, Pa (front, rear); and structure-borne pressure in the cabin, Pa.
// The disc temperature is modelled (heat from the friction power, cooled by the air flow) unless telemetry gives it.
#pragma once
#include "../core/Acoustics.h"
#include "../core/Preset.h"

#include <cmath>

namespace syn {

struct BrakeInput {
    float brake = 0;        // pedal 0..1
    float conf = 1;         // 1 the driver's pedal (live, a recorded replay pedal), < 1 inferred from the motion
    float speedMs = 0;
    float handbrake = 0;
    float discC[2] = {-1000, -1000};   // front, rear disc temperature from telemetry; < -100 = not known
    float raceTime = -1;    // s on the stage's clock (live: the race time, replay: the replay clock); < 0 = not known
};

class Brakes {
public:
    // Rally pace, for the wear: the share of the distance spent on the brakes (pedal-weighted), and the mean speed.
    static constexpr float kBrakedShare = 0.1f, kPaceMs = 25.0f;

    void Build(const es::Preset& P, float fs, uint32_t seed)
    {
        fs_ = fs; dt_ = 1.0f / fs;
        grindPa_ = std::max(P.brakePa, 0.0f); squealPa_ = std::max(P.brakeSquealPa, 0.0f);
        cabinPa_ = std::max(P.brakeCabinPa, 0.0f);
        squealHz_ = std::min(std::max(P.brakeSquealHz, 500.0f), 0.4f * fs);
        squealProb_ = std::min(std::max(P.brakeSquealProb, 0.0f), 1.0f);
        grooves_ = std::max(P.brakeGrooves, 0.0f);
        whirr_ = std::max(P.brakeWhirr, 0.0f);
        wearKm_ = std::max(P.brakeWearKm, 0.0f);
        wear0_ = std::min(std::max(P.brakeWear, 0.0f), 1.0f);
        share_[0] = std::min(std::max(P.brakeBias, 0.0f), 1.0f); share_[1] = 1.0f - share_[0];
        radius_ = std::max(P.wheelRadius, 0.15f);
        rng_.s = seed ? seed : 0x2545F491u;
        nLo_ = Unit(1600, 0.8f); nHi_ = Unit(4200, 1.2f); nMid_ = Unit(850, 0.9f);   // unit rms out of unit-rms white noise
        for (int a = 0; a < 2; ++a) {
            grindLo_[a].Set(1600, 0.8f, fs); grindHi_[a].Set(4200, 1.2f, fs); grindMid_[a].Set(850, 0.9f, fs);
            tickRes_[a].Set(6500.0f + 900.0f * a, 25.0f, fs);
            // The whirr's two resonances; the rear's sit a little higher (smaller calipers).
            slotRes_[a][0].Set(1000.0f * (1.0f + 0.12f * a), 2.5f, fs); slotRes_[a][1].Set(2300.0f * (1.0f + 0.12f * a), 3.0f, fs);
            slotNorm_[a][0] = Unit(1000.0f * (1.0f + 0.12f * a), 2.5f); slotNorm_[a][1] = Unit(2300.0f * (1.0f + 0.12f * a), 3.0f);
            env_[a] = 0; grind_[a] = 0; gTarget_[a] = 0; tickRate_[a] = 0;
            for (int w = 0; w < 2; ++w) { slotPh_[a][w] = 0.37f * (float)(a * 2 + w); slotCarry_[a][w] = 0; }
        }
        Res(groan_[0], 140, 10, fs); Res(groan_[1], 260, 8, fs);
        Res(knock_[0], 900, 6, fs); Res(knock_[1], 2300, 5, fs);
        Res(thunk_[0], 110, 5, fs); Res(thunk_[1], 3100, 8, fs);
        tickNorm_ = 1.0f / std::max(tickRes_[0].b0, 1e-6f);
        aEnv_ = es::ac::Smoothing(0.02f, fs);
        clockSeen_ = false; lastRace_ = -1;
        Fresh();
    }

    // Per control block.
    void Control(const BrakeInput& in, float dtb)
    {
        // The stage clock: a run that starts again is on fresh brakes; a first reading well into a stage (this engine was
        // built in the middle of it) starts with the wear and the heat that far in.
        if (in.raceTime >= 0 && std::isfinite(in.raceTime)) {
            if (!clockSeen_) { clockSeen_ = true; if (in.raceTime > 5.0f) Prefill(in.raceTime, in.discC); }
            else if (in.raceTime < lastRace_ - 1.0f) Fresh();
            lastRace_ = in.raceTime;
        }
        const float raw = std::min(std::max(in.brake, 0.0f), 1.0f);
        const float b = raw * std::min(std::max(in.conf, 0.0f) / 0.5f, 1.0f);
        const float v = std::max(in.speedMs, 0.0f);
        v_ = v;
        for (int a = 0; a < 2; ++a) {
            // Disc temperature: heat ~ friction power (the axle's share), cooling by the air flow over the disc.
            if (in.discC[a] > -100) T_[a] += (in.discC[a] - T_[a]) * std::min(dtb / 0.2f, 1.0f);
            else T_[a] += (6.0f * share_[a] * b * v - (T_[a] - 25.0f) * (0.01f + 0.0015f * v)) * dtb;
            T_[a] = std::min(std::max(T_[a], -20.0f), 900.0f);
            // Wear: metres on the brakes; the axle that does more of the braking wears faster.
            if (wearKm_ > 0)
                wear_[a] = std::min(wear_[a] + 2.0f * share_[a] * b * v * dtb / (kBrakedShare * wearKm_ * 1000.0f), 1.0f);
            // Grind: amplitude ~ sqrt of the friction power, nothing on a stopped wheel; worn brakes are rougher.
            const float moving = std::min(v / 0.5f, 1.0f);
            gTarget_[a] = std::sqrt(share_[a] * b * std::min(v / 30.0f, 1.6f)) * moving * (1.0f + 0.6f * wear_[a]);
        }
        // Squeal: decided on each application (the pedal past 0.08), more readily on cold discs and on worn brakes. From
        // the driver's pedal, or from an inferred one only where the car is clearly being braked.
        const bool applied = b > 0.08f;
        if (applied && !wasApplied_) {
            squealAxle_ = rng_.Uni() < 0.7f ? 0 : 1;
            const float cold = T_[squealAxle_] < 150.0f ? 1.5f : 1.0f;
            squealing_ = rng_.Uni() < std::min(squealProb_ * cold * (1.0f + 2.0f * wear_[squealAxle_]), 0.95f) || squealProb_ >= 1.0f;
            sqHz_ = squealHz_ * (0.94f + 0.12f * rng_.Uni());
            // Caliper knock: pistons and pads taking up the clearance; louder the sharper the apply.
            knockKick_ += std::min(std::max((b - bPrev_) / std::max(dtb, 1e-4f) / 20.0f, 0.15f), 1.0f);
        }
        if (!applied) squealing_ = false;
        wasApplied_ = applied;
        sqTarget_ = 0;
        if (squealing_ && (in.conf >= 1.0f || raw > 0.35f)) {
            const float w = wear_[squealAxle_];
            const float vHi = 12.0f + 30.0f * w;   // fresh brakes squeal up to ~45 km/h, worn ones up to ~150
            const float speed = std::min(std::max((v - 0.4f) / 1.1f, 0.0f), 1.0f) * std::min(std::max((1.5f * vHi - v) / (0.5f * vHi), 0.0f), 1.0f);
            // A hard pedal damps a fresh pad's squeal; a glazed one keeps most of it.
            const float pedal = b <= 0.7f ? 1.0f : 1.0f - (b - 0.7f) / 0.3f * (0.75f - 0.5f * w);
            sqTarget_ = speed * pedal * (1.0f + 0.2f * w);
        }
        bPrev_ = b;
        // Groan: stick-slip in the last couple of m/s before a stop, firmly on the pedal.
        groanOn_ = v > 0.15f && v < 2.0f && b > 0.15f;
        groanRate_ = 12.0f + 25.0f * v;
        // Handbrake lever.
        const bool hb = in.handbrake > 0.5f;
        if (hb && !hbWas_) thunkKick_ += 1.0f;
        else if (!hb && hbWas_) thunkKick_ += 0.35f;
        hbWas_ = hb;
        // Hot discs ticking as they cool, standing still.
        for (int a = 0; a < 2; ++a) tickRate_[a] = v < 1.0f && T_[a] > 200.0f ? 0.6f * (T_[a] - 200.0f) / 100.0f : 0.0f;
        // The wheel's groove-passing rate, and each slot's kick for a unit-rms whirr at that rate (the rate's floor keeps
        // the last slots of a stop from growing into knocks).
        grooveHz_ = grooves_ * v / (2.0f * es::ac::kPi * radius_);
        slotKick_ = std::sqrt(fs_ / std::max(grooveHz_, 25.0f));
    }

    // Per sample: airborne Pa at 1 m from the front and rear brakes, structure-borne Pa in the cabin.
    void Run(float& front, float& rear, float& cabin)
    {
        float air[2] = {0, 0}, st = 0;
        for (int a = 0; a < 2; ++a) {
            grind_[a] += (gTarget_[a] - grind_[a]) * aEnv_;
            if (grind_[a] <= 1e-5f) continue;
            const float w = wear_[a];
            // Grind: friction noise; a worn pad's is lower and rougher.
            const float n = rng_.Gauss();
            float x = 0.8f * nLo_ * grindLo_[a].Run(n) + 0.6f * (1.0f - 0.4f * w) * nHi_ * grindHi_[a].Run(n) + 0.9f * w * nMid_ * grindMid_[a].Run(n);
            // Whirr: each slot passing a pad kicks the caliper; the axle's two wheels 1.6% apart.
            if (whirr_ > 0 && grooveHz_ > 0) {
                float kick = 0;
                for (int wh = 0; wh < 2; ++wh) {
                    kick += slotCarry_[a][wh];
                    slotCarry_[a][wh] = 0;
                    const float inc = grooveHz_ * (wh ? 1.008f : 0.992f) * (1.0f + 0.013f * a) * dt_;
                    slotPh_[a][wh] += inc;
                    if (slotPh_[a][wh] >= 1.0f) {
                        slotPh_[a][wh] -= 1.0f;
                        // The crossing fell between two samples: split the kick over them.
                        const float late = std::min(slotPh_[a][wh] / std::max(inc, 1e-9f), 1.0f);
                        const float k = slotKick_ * (0.85f + 0.3f * rng_.Uni()) * 0.7071f;
                        kick += k * late;
                        slotCarry_[a][wh] = k * (1.0f - late);
                    }
                }
                x += whirr_ * (0.8f * slotNorm_[a][0] * slotRes_[a][0].Run(kick) + 0.6f * slotNorm_[a][1] * slotRes_[a][1].Run(kick));
            }
            x *= grind_[a];
            air[a] += grindPa_ * x;
            st += 0.5f * cabinPa_ * x;
        }
        // Squeal: grows over ~0.2 s, dies in ~0.06 s; a slow wobble of its pitch and of its level.
        sq_ += (sqTarget_ - sq_) * (sqTarget_ > sq_ ? dt_ / 0.2f : dt_ / 0.06f);
        if (sq_ > 1e-4f) {
            wob_ += 5.5f * dt_; wob_ -= std::floor(wob_);
            wob2_ += 8.7f * dt_; wob2_ -= std::floor(wob2_);
            const float f = sqHz_ * (1.0f + 0.003f * std::sin(2.0f * es::ac::kPi * wob_));
            for (int i = 0; i < 3; ++i) {
                ph_[i] += f * kSqRatio[i] * dt_;
                ph_[i] -= std::floor(ph_[i]);
            }
            const float lvl = std::min(sq_, 1.0f) * sq_ * (0.85f + 0.15f * std::sin(2.0f * es::ac::kPi * wob2_));
            const float s = lvl * (std::sin(2.0f * es::ac::kPi * ph_[0]) + 0.6f * std::sin(2.0f * es::ac::kPi * ph_[1]) +
                                   0.2f * std::sin(2.0f * es::ac::kPi * ph_[2])) * 0.85f;
            air[squealAxle_] += squealPa_ * s;
            st += 0.12f * squealPa_ * s;
        } else {
            sq_ = 0;
        }
        // Groan: a train of stick-slip releases ringing the uprights.
        float kick = 0;
        if (groanOn_) {
            grnPh_ += groanRate_ * dt_;
            if (grnPh_ >= 1.0f) { grnPh_ -= 1.0f + 0.3f * (rng_.Uni() - 0.5f); kick = 0.7f + 0.6f * rng_.Uni(); }
        }
        const float groan = Ring(groan_[0], kick) + 0.6f * Ring(groan_[1], kick);
        st += 3.0f * cabinPa_ * groan;
        air[0] += 0.3f * grindPa_ * groan;
        // Caliper knock and the handbrake lever (one-shot kicks from Control).
        const float kn = knockKick_; knockKick_ = 0;
        const float knock = Ring(knock_[0], kn) + 0.5f * Ring(knock_[1], kn);
        air[0] += 0.8f * grindPa_ * knock;
        st += 1.5f * cabinPa_ * knock;
        const float th = thunkKick_; thunkKick_ = 0;
        st += 3.0f * cabinPa_ * (Ring(thunk_[0], th) + 0.4f * Ring(thunk_[1], th));
        // Ticks: a random metallic ping now and then.
        for (int a = 0; a < 2; ++a) {
            const float k = tickRate_[a] > 0 && rng_.Uni() < tickRate_[a] * dt_ ? (0.4f + 0.6f * rng_.Uni()) * tickNorm_ : 0.0f;
            const float t = tickRes_[a].Run(k);
            air[a] += 0.15f * grindPa_ * t;
            st += 0.05f * cabinPa_ * t;
        }
        front = air[0]; rear = air[1]; cabin = st;
    }

    float DiscC(int axle) const { return T_[axle]; }
    float Wear(int axle) const { return wear_[axle]; }
    float SquealLevel() const { return sq_; }
    float GrindLevel() const { return grind_[0] + grind_[1]; }
    float GrooveHz() const { return grooveHz_; }

private:
    // A resonator kicked by impulses, normalised so a unit kick peaks near 1.
    struct Resonator { es::ac::BandPass bp; float norm = 1; };
    static void Res(Resonator& r, float hz, float q, float fs) { r.bp.Set(hz, q, fs); r.norm = 1.0f / std::max(r.bp.b0, 1e-6f); }
    static float Ring(Resonator& r, float kick) { return r.bp.Run(kick * r.norm); }
    static constexpr float kSqRatio[3] = {1.0f, 1.011f, 2.003f};
    // A band-pass's gain for unit rms out of unit-rms white noise (noise bandwidth pi fc / (2 Q)).
    float Unit(float hz, float q) const { return std::sqrt(q * fs_ / (es::ac::kPi * hz)); }

    // New brakes at the start line: the preset's starting wear, discs at the air's temperature.
    void Fresh()
    {
        for (int a = 0; a < 2; ++a) { wear_[a] = wear0_; T_[a] = 30; }
    }
    // t seconds into a stage at rally pace: the wear of the braking done so far, and discs at their working temperature
    // (unless telemetry gives it).
    void Prefill(float t, const float* discC)
    {
        static const float kWarm[2] = {380, 260};
        for (int a = 0; a < 2; ++a) {
            if (wearKm_ > 0) wear_[a] = std::min(wear0_ + 2.0f * share_[a] * kPaceMs * t / (wearKm_ * 1000.0f), 1.0f);
            if (!(discC[a] > -100)) T_[a] = 30.0f + (kWarm[a] - 30.0f) * (1.0f - std::exp(-t / 40.0f));
        }
    }

    float fs_ = 48000, dt_ = 1.0f / 48000;
    float grindPa_ = 0, squealPa_ = 0, cabinPa_ = 0, squealHz_ = 3700, squealProb_ = 0, grooves_ = 0, radius_ = 0.32f;
    float whirr_ = 1, wearKm_ = 0, wear0_ = 0;
    float share_[2] = {0.65f, 0.35f};
    es::ac::Rng rng_;
    es::ac::BandPass grindLo_[2], grindHi_[2], grindMid_[2], tickRes_[2], slotRes_[2][2];
    float nLo_ = 1, nHi_ = 1, nMid_ = 1, slotNorm_[2][2] = {{1, 1}, {1, 1}}, tickNorm_ = 1, aEnv_ = 0;
    Resonator groan_[2], knock_[2], thunk_[2];
    float T_[2] = {30, 30}, wear_[2] = {0, 0}, gTarget_[2] = {0, 0}, grind_[2] = {0, 0}, env_[2] = {0, 0}, tickRate_[2] = {0, 0};
    float slotPh_[2][2] = {{0, 0}, {0, 0}}, slotCarry_[2][2] = {{0, 0}, {0, 0}}, slotKick_ = 0;
    float v_ = 0, bPrev_ = 0, grooveHz_ = 0;
    bool wasApplied_ = false, squealing_ = false, groanOn_ = false, hbWas_ = false;
    bool clockSeen_ = false;
    float lastRace_ = -1;
    int squealAxle_ = 0;
    float sqHz_ = 3700, sqTarget_ = 0, sq_ = 0, wob_ = 0, wob2_ = 0, ph_[3] = {0, 0, 0};
    float groanRate_ = 20, grnPh_ = 0, knockKick_ = 0, thunkKick_ = 0;
};

}
