// The masses of the engine that sound without any gas leaving them: its castings, and the whole of it shaking.
//
//   Castings   the gas pressure in every cylinder bends the block and head. How much of it gets out is an engine's
//              structure attenuation: the level in the cylinder less the level 1 m away, least around 2 kHz and far more
//              below 500 Hz. Here clusters of modes carry it, which take the pressure through each cylinder's own place
//              in their shapes.
//   Shake      the pistons' inertia and the reaction to the crank's torque move the whole powertrain: up and down, in
//              roll and in pitch. A body that shakes in air is a dipole.
//
// Outside the car only. In the cabin the engine is felt through its mounts (structurePa, rocking1Pa), and what the car's
// panels send outwards stays some 20 dB under the exhaust.
#pragma once
#include "../core/Acoustics.h"
#include "Cylinder.h"

#include <cmath>
#include <complex>
#include <vector>

namespace syn {

class Structure {
public:
    void Init(const es::Preset& P, const Geometry& g, float fs)
    {
        fs_ = fs;
        n_ = P.cylinders();
        const float litres = n_ * g.vDisp * 1000;
        const float engine = P.engineMass > 0 ? P.engineMass : 50 + 45 * litres;
        recip_ = g.recipMass;
        crank_ = 0.5f * g.stroke;
        lambda_ = crank_ / std::max(P.conrod, 0.05f);

        // Where each cylinder pushes: along the crank and, on a V, along its bank.
        const int banks = P.bankAngle > 0 ? 2 : 1, row = (n_ + banks - 1) / banks;
        const float spacing = 1.17f * g.bore, half = 0.5f * P.bankAngle * kPi / 180;
        up_.resize(n_); side_.resize(n_); x_.resize(n_); phase_.resize(n_);
        for (int i = 0; i < n_; ++i) {
            const int bank = std::min(i / row, banks - 1);
            up_[i] = std::cos(half);
            side_[i] = banks == 1 ? 0 : bank ? std::sin(half) : -std::sin(half);
            x_[i] = (i - bank * row - 0.5f * (row - 1)) * spacing;
            phase_[i] = P.firingAngles[i];
        }

        es::ac::Rng place;
        place.s = 0x3c6ef372u;
        cast_.clear();
        // Lighter castings under a larger piston give more way. The curve is for all the cylinders together.
        const float give = g.pistonArea / 5.8e-3f * 140.0f / engine * std::pow(10.0f, -P.blockAttenuationDb / 20) / std::sqrt((float)n_);
        for (float hz : P.blockResHz) {
            const size_t first = cast_.size();
            for (int k = 0; k < kPerCluster; ++k)
                cast_.push_back(Resonator(hz * std::pow(2.0f, ((k + 0.5f) / kPerCluster - 0.5f) + 0.07f * place.Bi()), 8));
            // The curve's bottom is at 2 kHz: 12 dB more an octave below it, 30 dB two octaves below, 9 an octave above.
            const float octaves = std::log2(hz / 2000), curve = octaves < 0 ? 9 * octaves - 3 * octaves * octaves : -9 * octaves;
            Level(cast_, first, hz * 0.71f, hz * 1.41f, give * std::pow(10.0f, curve / 20));
        }
        // A cylinder leans on every mode by its place in the mode's shape, which is the casting's own and stays.
        shape_.resize(cast_.size() * n_);
        for (float& s : shape_) s = 0.35f + 0.937f * place.Gauss();
        weight_.resize(shape_.size());
        before_.assign(n_, kAtm);
        for (int i = 0; i < n_; ++i) Redraw(i);

        // Dipole of the body's volume and the air it drags along, its mean over all directions; it stops growing where
        // the engine is no longer small beside the wave.
        // The mass drops out: a heavier engine moves less but is as much larger, at 1900 kg a cubic metre.
        dipole_ = 1.2f * 1.5f / 1900 / (4 * kPi * 343 * 1.732f) * fs;
        for (auto& f : small_) f.Set(280, fs);
        torque_.Set(8, fs);
    }

    // One sample, Pa at 1 m: from the crank's place (deg), its speed and the cylinders as they stand.
    float Run(const std::vector<Cylinder>& cyls, float phase, float rpm)
    {
        float out = 0;
        const float w = rpm * kPi / 30, force = recip_ * crank_ * w * w;
        float lift = 0, sway = 0, pitch = 0, torque = 0;
        excite_.assign(cast_.size(), 0.0f);
        for (int i = 0; i < n_; ++i) {
            const float a = (phase - phase_[i]) * (kPi / 180), c = std::cos(a);
            // Half of the first order is balanced by the crank's counterweights.
            const float f = force * (0.5f * c + lambda_ * (2 * c * c - 1));
            lift += f * up_[i]; sway += f * side_[i]; pitch += f * x_[i];
            torque += cyls[i].torque;
            const float p = cyls[i].p, bend = p - before_[i];
            before_[i] = p;
            const float* to = &weight_[i * cast_.size()];
            for (size_t k = 0; k < cast_.size(); ++k) excite_[k] += bend * to[k];
        }
        for (size_t k = 0; k < cast_.size(); ++k) out += cast_[k].Run(excite_[k]);

        const float roll = torque_.Run(torque) + 0.15f * sway;
        // Over the levers of a powertrain: 0.16 and 0.25 m of gyration, its surface 0.2 m from the axis.
        const float moves[3] = {lift, roll * (0.2f / (0.16f * 0.16f)), pitch * (0.2f / (0.25f * 0.25f))};
        for (int k = 0; k < 3; ++k) {
            const float m = small_[k].Run(moves[k]);
            out += dipole_ * (m - moved_[k]);
            moved_[k] = m;
        }
        return out;
    }
    // A new cycle of cylinder i: its flame spreads a little differently and leans on the modes a little differently. With
    // the whole shape drawn anew every cycle nothing repeated, and the block was bursts of noise: a badly tuned radio.
    void Redraw(int i)
    {
        const float same = std::sqrt(1 - kCycle * kCycle);
        for (size_t k = i * cast_.size(); k < (i + 1) * cast_.size(); ++k) weight_[k] = same * shape_[k] + kCycle * cycle_.Gauss();
    }

private:
    static constexpr int kPerCluster = 8;
    static constexpr float kCycle = 0.35f;   // the share of a mode's drive that changes from cycle to cycle, rms
    // A band-pass resonance: unit gain at its frequency.
    struct Mode {
        float b, a1, a2, x1 = 0, x2 = 0, y1 = 0, y2 = 0, gain = 1;
        float Run(float x)
        {
            const float y = b * (x - x2) - a1 * y1 - a2 * y2;
            x2 = x1; x1 = x; y2 = y1; y1 = y;
            return gain * y;
        }
    };
    static constexpr float kPi = 3.14159265f;

    Mode Resonator(float hz, float q) const
    {
        const float w = 2 * kPi * std::min(hz, 0.45f * fs_) / fs_, alpha = std::sin(w) / (2 * q), n = 1 / (1 + alpha);
        Mode m;
        m.b = alpha * n; m.a1 = -2 * std::cos(w) * n; m.a2 = (1 - alpha) * n;
        return m;
    }
    // Scales the modes from `first` on to an rms gain over a band, for an input that is a first difference.
    void Level(std::vector<Mode>& modes, size_t first, float from, float to, float gain) const
    {
        double sum = 0;
        constexpr int points = 96;
        for (int i = 0; i < points; ++i) {
            const double w = 2 * kPi * from * std::pow((double)to / from, (i + 0.5) / points) / fs_;
            const std::complex<double> z = std::polar(1.0, -w), bend = 1.0 - z;
            for (size_t k = first; k < modes.size(); ++k)
                sum += std::norm((double)modes[k].b * (1.0 - z * z) / (1.0 + (double)modes[k].a1 * z + (double)modes[k].a2 * z * z) * bend) / points;
        }
        for (size_t k = first; k < modes.size(); ++k) modes[k].gain = (float)(gain / std::sqrt(std::max(sum, 1e-30)));
    }

    float fs_ = 48000, recip_ = 0.5f, crank_ = 0.04f, lambda_ = 0.28f, dipole_ = 0;
    int n_ = 0;
    std::vector<float> up_, side_, x_, phase_, shape_, weight_, excite_;
    std::vector<Mode> cast_;
    es::ac::LowPass small_[3];
    es::ac::HighPass torque_;
    float moved_[3] = {};
    std::vector<float> before_;          // each cylinder's pressure a sample ago
    es::ac::Rng cycle_;
};

}
