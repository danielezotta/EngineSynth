// Tyres: what the outside listeners hear of the road, one source per axle.
//
//  - Rolling bed: octave bands of noise at the CNOSSOS-EU rolling level for the speed, half the car's power per axle.
//    On tarmac that is all there is while the car runs straight: a smooth surface gives a steady sound.
//  - Gravel: the bed moves down the spectrum (a roar, not a hiss) and its level wanders as the surface changes under
//    the car. The top end is no longer steady noise: grains crushed and thrown under the tread (many small clicks,
//    their rate with the speed) and stones hitting the arches and the floor (fewer, ringing the panels).
//  - Slip: how fast the tread slides over the ground (sideways in a slide, lengthways in wheelspin or on locked
//    wheels). On tarmac the tyre scrubs and, past a couple of m/s, howls. On gravel a sliding tyre ploughs and
//    throws: the bed and the stones go up as if the car ran that much faster, so a standing wheelspin sprays stones.
//
// Levels: everything hangs off the rolling level (roadNoiseDb, the Road trim), so the layers keep their balance when
// the preset or the user moves it. Output: pressure x distance of a half-space source, full-scale normalised (as the
// engine's other sources). The cabin's road layer is not here: it stays as the presets were fitted (Engine.cpp).
#pragma once
#include "../core/Acoustics.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace syn {

// Road layer, per octave band 63 Hz - 8 kHz.
constexpr int kOct = 8;
constexpr float kOctHz[kOct] = {63, 125, 250, 500, 1000, 2000, 4000, 8000};
// CNOSSOS-EU (Directive (EU) 2015/996, Annex II), category 1 light vehicles: rolling noise sound power
// L_W = A_R + B_R lg(v / 70 km/h), dB re 1 pW, on the reference surface (dense asphalt / SMA).
constexpr float kRollA[kOct] = {79.7f, 85.7f, 84.5f, 90.2f, 97.3f, 93.9f, 84.1f, 74.3f};
constexpr float kRollB[kOct] = {30.0f, 41.5f, 38.9f, 25.7f, 32.5f, 37.2f, 39.0f, 40.0f};

// Gravel, by ear (no roadside gravel recording has been fitted yet): each is a place to tune.
// The bed on loose gravel against the reference surface, dB per band: more rumble, far less steady top end.
constexpr float kGravelBedDb[kOct] = {5, 5, 4, 2, -3, -7, -10, -12};
constexpr float kWanderDb = 2.5f;       // rms of the gravel bed's slow level wander, dB
constexpr float kWanderM = 8.0f;        // the surface changes about every this many metres
constexpr float kGrainPerM = 12.0f;     // grains crushed / thrown per metre and axle
constexpr float kGrainDb = -9.0f;       // their level against the tarmac bed's at the same speed (whole car), dB
constexpr float kGrainFloorHz = 100.0f; // below this rate each grain is no louder than at it
constexpr float kStonePerM = 1.2f;      // stones against the arches and floor per metre and axle
constexpr float kStoneDb = -6.0f;
constexpr float kStoneFloorHz = 8.0f;
constexpr float kSpray = 4.0f;          // gravel: 1 m/s of slip throws as many stones as this many m/s of speed
constexpr float kBedSlip = 3.0f;        // gravel: and ploughs as loud as this many m/s of speed rolls
constexpr float kSlipMaxMs = 45.0f;     // at most this much speed's worth of either (a locked wheel at speed)
// Tarmac scrub: its level at 8 m/s of slip against the rolling bed at 70 km/h (whole car), dB; the howl's share.
constexpr float kScrubDb = 10.0f, kSquealShare = 1.0f;

struct TyreInput {
    float speedMs = 0;
    float surface = 0;          // 0 tarmac .. 1 gravel
    float slip[2] = {0, 0};     // m/s the tread slides over the ground: front, rear axle
    float levelDb = 0;          // the preset's roadNoiseDb
    float trim = 1;             // the Road level setting
};

class Tyres {
public:
    void Build(float fs, float paPerFs, uint32_t seed)
    {
        fs_ = fs;
        paPerFs_ = std::max(paPerFs, 1e-9f);
        rng_.s = seed ? seed : 0x68bc21ebu;
        ctl_.s = rng_.s ^ 0x02e5be93u;
        double sum70 = 0;
        for (int b = 0; b < kOct; ++b) {
            bedNorm_[b] = Unit(kOctHz[b], 1.414f);
            sum70 += std::pow(10.0, kRollA[b] / 10.0);
        }
        ref70_ = std::sqrt((float)(1e-12 * sum70) * kRhoC / (2.0f * es::ac::kPi));
        for (int a = 0; a < 2; ++a) {
            Axle& x = ax_[a];
            x = Axle();
            const float up = 1.0f + 0.12f * a;   // the rear arches and floor ring a little higher
            for (int b = 0; b < kOct; ++b) x.bed[b].Set(kOctHz[b], 1.414f, fs);
            x.grain[0].Set(1600.0f * up, 0.8f, fs); x.grain[1].Set(3500.0f, 1.0f, fs);
            x.grainNorm[0] = Unit(1600.0f * up, 0.8f); x.grainNorm[1] = Unit(3500.0f, 1.0f);
            static const float hz[3] = {380, 900, 1900}, q[3] = {5, 6, 5};
            for (int i = 0; i < 3; ++i) { x.stone[i].Set(hz[i] * up, q[i], fs); x.stoneNorm[i] = Unit(hz[i] * up, q[i]); }
            x.scrub.Set(900.0f * up, 1.0f, fs); x.scrubNorm = Unit(900.0f * up, 1.0f);
            x.squealHz = 760.0f * up;
            x.squeal.Set(x.squealHz, kSquealQ, fs); x.squealNorm = Unit(x.squealHz, kSquealQ);
        }
        gravel_ = -1;
    }

    // Per control block.
    void Control(const TyreInput& in, float dtb)
    {
        const float want = std::min(std::max(in.surface, 0.0f), 1.0f);
        gravel_ = gravel_ < 0 ? want : gravel_ + (want - gravel_) * (1.0f - std::exp(-dtb / 0.3f));
        const float g = gravel_, v = std::max(in.speedMs, 0.0f);
        const float trim = std::max(in.trim, 0.0f) * std::pow(10.0f, in.levelDb / 20.0f);
        const float ref70 = trim * ref70_ / paPerFs_;
        const float aSlip = 1.0f - std::exp(-dtb / 0.06f);
        // The wander's rate follows the speed; its spread is in dB, scaled so the mean power stays the bed's.
        const float aw = 1.0f - std::exp(-es::ac::kTwoPi * std::min(std::max(v / kWanderM, 0.4f), 6.0f) * dtb);
        const float sigma = kWanderDb * g;
        const float mean = std::exp(-0.25f * (sigma * 0.2302585f) * (sigma * 0.2302585f));
        for (int a = 0; a < 2; ++a) {
            Axle& x = ax_[a];
            x.slip += (std::min(std::max(in.slip[a], 0.0f), 40.0f) - x.slip) * aSlip;
            const float s = x.slip;
            x.wander += aw * (std::sqrt((2.0f - aw) / aw) * ctl_.Gauss() - x.wander);
            const float wGain = sigma > 0 ? mean * std::pow(10.0f, sigma * std::min(std::max(x.wander, -3.0f), 3.0f) / 20.0f) : 1.0f;
            // Bed: at the speed the tread meets the ground with (on gravel a sliding tyre ploughs).
            const float sBed = std::min(kBedSlip * s, kSlipMaxMs) * g;
            const float uBed = std::sqrt(v * v + sBed * sBed) * 3.6f;
            const float fade = std::min(uBed / 5.0f, 1.0f);   // rolling from walking pace
            const float lg = std::log10(std::max(uBed, 1.0f) / 70.0f);
            x.bedOn = false;
            for (int b = 0; b < kOct; ++b) {
                const float db = kRollA[b] + kRollB[b] * lg + g * kGravelBedDb[b];
                x.bedGain[b] = fade * wGain * trim * bedNorm_[b] * std::sqrt(0.5e-12f * std::pow(10.0f, db / 10.0f) * kRhoC / (2.0f * es::ac::kPi)) / paPerFs_;
                x.bedOn = x.bedOn || x.bedGain[b] > 0;
            }
            // Gravel: grains and stones, as many as the speed and the slip throw.
            const float uSt = v + std::min(kSpray * s, kSlipMaxMs);
            const float aSt = g * wGain * 0.7071f * Ref(ref70, uSt) * std::min(uSt / 1.5f, 1.0f);
            x.grainP = std::min(kGrainPerM * uSt / fs_, 0.5f);
            x.grainKick = 1.0f / std::sqrt(std::max(x.grainP, kGrainFloorHz / fs_) * kKick2);
            x.grainAmp = aSt * std::pow(10.0f, kGrainDb / 20.0f);
            x.stoneP = std::min(kStonePerM * uSt / fs_, 0.5f);
            x.stoneKick = 1.0f / std::sqrt(std::max(x.stoneP, kStoneFloorHz / fs_) * kKick2);
            x.stoneAmp = aSt * std::pow(10.0f, kStoneDb / 20.0f);
            // Tarmac: scrub with the slip speed; the howl comes in from ~1.5 m/s and rises a little with it.
            x.scrubAmp = (1.0f - g) * 0.7071f * ref70 * std::pow(10.0f, kScrubDb / 20.0f) * std::min(std::pow(s / 8.0f, 1.2f), 2.0f);
            const float t = std::min(std::max((s - 1.5f) / 3.5f, 0.0f), 1.0f);
            x.squealAmp = x.scrubAmp * kSquealShare * t * t * (3.0f - 2.0f * t);
            if (x.squealAmp > 0) {
                const float hz = 760.0f * (1.0f + 0.12f * a) * (1.0f + 0.012f * std::min(s, 15.0f) + 0.01f * x.wander);
                if (std::fabs(hz - x.squealHz) > 0.5f) {
                    x.squealHz = hz;
                    x.squeal.Set(hz, kSquealQ, fs_); x.squealNorm = Unit(hz, kSquealQ);
                }
            }
        }
    }

    // Per sample: each axle's sound.
    void Run(float& front, float& rear)
    {
        float out[2] = {0, 0};
        for (int a = 0; a < 2; ++a) {
            Axle& x = ax_[a];
            float y = 0;
            if (x.bedOn) {
                // Each band its own draw: the bands' skirts overlap, and one draw for all would add them in phase.
                for (int b = 0; b < kOct; ++b) y += x.bedGain[b] * x.bed[b].Run(rng_.Gauss());
            }
            if (x.grainAmp > 0) {
                const float k = rng_.Uni() < x.grainP ? Kick() * x.grainKick : 0.0f;
                y += x.grainAmp * (0.9f * x.grainNorm[0] * x.grain[0].Run(k) + 0.4f * x.grainNorm[1] * x.grain[1].Run(k));
            }
            if (x.stoneAmp > 0) {
                const float k = rng_.Uni() < x.stoneP ? Kick() * x.stoneKick : 0.0f;
                y += x.stoneAmp * (0.7f * x.stoneNorm[0] * x.stone[0].Run(k) + 0.6f * x.stoneNorm[1] * x.stone[1].Run(k) +
                                   0.4f * x.stoneNorm[2] * x.stone[2].Run(k));
            }
            if (x.scrubAmp > 0) {
                const float n = rng_.Gauss();
                y += x.scrubAmp * x.scrubNorm * x.scrub.Run(n);
                if (x.squealAmp > 0) y += x.squealAmp * x.squealNorm * x.squeal.Run(n);
            }
            out[a] = y;
        }
        front = out[0]; rear = out[1];
    }

    float Slip(int axle) const { return ax_[axle].slip; }
    float Gravel() const { return std::max(gravel_, 0.0f); }

private:
    static constexpr float kRhoC = 1.2f * 343.0f;
    static constexpr float kSquealQ = 30.0f;
    // A kick's size: 0.3 + 2 u^3 with a random sign (most are small, a few large); its mean square.
    static constexpr float kKick2 = 0.09f + 0.3f + 4.0f / 7.0f;
    float Kick() { const float u = rng_.Uni(); return (rng_.Uni() < 0.5f ? -1.0f : 1.0f) * (0.3f + 2.0f * u * u * u); }
    // A band-pass's gain for unit rms out of unit-rms white noise (noise bandwidth pi fc / (2 Q)).
    float Unit(float hz, float q) const { return std::sqrt(q * fs_ / (es::ac::kPi * hz)); }
    // The tarmac bed's level (whole car) at u m/s, from its level at 70 km/h: the bands' mean slope, 34 dB a decade.
    static float Ref(float ref70, float u) { return ref70 * std::pow(std::max(u, 0.0f) / 19.44f, 1.7f); }

    struct Axle {
        es::ac::BandPass bed[kOct], grain[2], stone[3], scrub, squeal;
        float bedGain[kOct] = {};
        bool bedOn = false;
        float grainNorm[2] = {1, 1}, stoneNorm[3] = {1, 1, 1}, scrubNorm = 1, squealNorm = 1, squealHz = 760;
        float slip = 0, wander = 0;
        float grainP = 0, grainKick = 0, grainAmp = 0, stoneP = 0, stoneKick = 0, stoneAmp = 0, scrubAmp = 0, squealAmp = 0;
    };
    Axle ax_[2];
    float fs_ = 48000, paPerFs_ = 1, ref70_ = 0, gravel_ = -1;
    float bedNorm_[kOct] = {};
    es::ac::Rng rng_, ctl_;
};

}
