// How each source on the car is heard in every direction round it, from the wave simulation (WaveField.h): an impulse at
// the source, listened to on rings round the car and at the bonnet and bumper cameras, against the same source over an
// empty road. The engine keeps the exact flight time and the road's reflection of each path and takes from here what
// the car does to the sound: shadow, the bay's openings and resonances, reflections off the body.
#pragma once
#include "WaveField.h"

#include <array>
#include <atomic>
#include <complex>
#include <memory>
#include <mutex>
#include <thread>

namespace syn {

class Radiation {
public:
    // Bands split at kSplit; the simulation covers up to kTopHz, above it the shadow deepens as a barrier's (ISO 9613-2:
    // 3 dB per octave, 25 dB at most).
    static constexpr int kBands = 4, kAzimuths = 24, kRings = 4;
    static constexpr float kSplit[kBands - 1] = {155.0f, 465.0f, 1400.0f};
    using Gains = std::array<float, kBands>;

    // A place that radiates. `out`: the way to the open air for a source in or against the body. fitted: its level
    // was set outside the car, so only the pattern counts and its mean over all directions is unity. pair: the same
    // on the other side of the car, both as one.
    struct Place {
        es::Vec3 at, out{0, 0, -1};
        bool fitted = false, pair = false;
        bool operator==(const Place& o) const
        {
            return (at - o.at).Norm() < 1e-3 && (out - o.out).Norm() < 1e-3 && fitted == o.fitted && pair == o.pair;
        }
    };
    struct Pattern {
        Gains ring[kRings][kAzimuths];
        Gains mount[2];                 // the bonnet and the bumper camera
        Gains mean;                     // over all directions, by energy
    };

    // Runs the simulation for a car, or finds it among the last ones run. Not for the audio thread.
    static std::shared_ptr<const Radiation> Of(const CarBody& body, const std::vector<Place>& places, es::Vec3 bonnet, es::Vec3 bumper)
    {
        static std::mutex lock;
        static std::vector<std::shared_ptr<const Radiation>> done;
        std::lock_guard<std::mutex> g(lock);
        for (const auto& r : done) if (r->Same(body, places, bonnet, bumper)) return r;
        std::shared_ptr<Radiation> r(new Radiation);
        r->body_ = body; r->places_ = places; r->mounts_[0] = bonnet; r->mounts_[1] = bumper;
        r->Run();
        if (done.size() >= 8) done.erase(done.begin());
        done.push_back(r);
        return r;
    }
    const std::vector<Place>& Places() const { return places_; }
    const CarBody& Body() const { return body_; }
    const Pattern& Of(int place) const { return patterns_[place]; }

    // Towards a listener at `to` in the vehicle frame, outside the car.
    Gains Towards(int place, es::Vec3 to) const
    {
        const Pattern& p = patterns_[place];
        const es::Vec3 v = to - Middle();
        const double flat = std::hypot(v.x, v.y);
        double az = std::atan2(v.y, v.x) / (2 * kPi) * kAzimuths;
        if (az < 0) az += kAzimuths;
        const int a = (int)az % kAzimuths, b = (a + 1) % kAzimuths;
        const float t = (float)(az - std::floor(az));
        const double up = std::atan2(v.z, std::max(flat, 1e-6));
        int r = 0;
        while (r < kRings - 2 && up > RingUp(r + 1)) ++r;
        const float s = (float)std::clamp((up - RingUp(r)) / (RingUp(r + 1) - RingUp(r)), 0.0, 1.0);
        Gains g;
        for (int i = 0; i < kBands; ++i) {
            const float low = p.ring[r][a][i] * (1 - t) + p.ring[r][b][i] * t, high = p.ring[r + 1][a][i] * (1 - t) + p.ring[r + 1][b][i] * t;
            g[i] = low * (1 - s) + high * s;
        }
        return g;
    }

    // The rings and the simulated air round them: a truck is longer and taller than a car.
    // Its angles are taken from a car's height too, where the sources are: a listener by the road is not above its tank.
    es::Vec3 Middle() const { return {body_.truck ? 0.5 * (body_.front + body_.rear) : 0.1, 0, 0.7}; }
    double Cell() const { return body_.truck ? 0.075 : 0.06; }

private:
    static constexpr double kPi = 3.14159265358979, kTopHz = 720;
    CarBody body_;
    std::vector<Place> places_;
    es::Vec3 mounts_[2];
    std::vector<Pattern> patterns_;

    es::Vec3 Ring(int ring, int azimuth) const
    {
        if (body_.truck) {
            const double out = 0.5 * (body_.front - body_.rear) + 1.3, flat[kRings] = {out, out, 0.65 * out, 0.0},
                         z[kRings] = {0.45, 0.55 * body_.roof, body_.roof + 1.2, body_.roof + 1.3}, a = azimuth * 2 * kPi / kAzimuths;
            return {Middle().x + flat[ring] * std::cos(a), flat[ring] * std::sin(a), z[ring]};
        }
        static constexpr double flat[kRings] = {3.35, 3.35, 2.2, 0.0}, z[kRings] = {0.45, 1.5, 2.7, 2.75};
        const double a = azimuth * 2 * kPi / kAzimuths;
        return {Middle().x + flat[ring] * std::cos(a), flat[ring] * std::sin(a), z[ring]};
    }
    double RingUp(int ring) const
    {
        const es::Vec3 v = Ring(ring, 0) - Middle();
        return std::atan2(v.z, std::max(std::fabs(v.x), 1e-6));
    }
    static bool Near(double a, double b) { return std::fabs(a - b) < 1e-4; }
    bool Same(const CarBody& b, const std::vector<Place>& places, es::Vec3 bonnet, es::Vec3 bumper) const
    {
        return Near(b.front, body_.front) && Near(b.rear, body_.rear) && Near(b.side, body_.side) && Near(b.roof, body_.roof) &&
               Near(b.floor, body_.floor) && Near(b.wheel, body_.wheel) && b.rearEngine == body_.rearEngine && places == places_ &&
               b.truck == body_.truck && (!b.truck || b.blocks.back().only == body_.blocks.back().only) && Near(b.rearAxle, body_.rearAxle) && Near(b.eye, body_.eye) &&
               (bonnet - mounts_[0]).Norm() < 1e-3 && (bumper - mounts_[1]).Norm() < 1e-3;
    }

    void Run()
    {
        patterns_.resize(places_.size());
        std::atomic<size_t> next{0};
        auto work = [&] { for (size_t i; (i = next++) < places_.size();) Measure(places_[i], patterns_[i]); };
        std::vector<std::thread> threads;
        const size_t want = std::min<size_t>({places_.size(), std::max(1u, std::thread::hardware_concurrency() / 2), 8});
        for (size_t i = 1; i < want; ++i) threads.emplace_back(work);
        work();
        for (auto& t : threads) t.join();
    }

    void Measure(const Place& place, Pattern& out) const
    {
        WaveField field;
        if (body_.truck) {
            const double half = 0.5 * (body_.front - body_.rear) + 1.7, wide = Cell() * std::ceil(half / Cell());
            field.Build({Middle().x - half, -wide, 0}, {Middle().x + half, wide - 0.01, body_.roof + 1.6}, Cell(), &body_);
        } else field.Build({-3.6, -3.72, 0}, {3.8, 3.71, 3.0}, Cell(), &body_);   // the same cells on both sides of the car
        field.Open(place.at, place.out);
        field.Clear();
        WaveField::Point source;
        // A pipe under the car hangs between its floor and the road: there, not in a hole in the grid's floor.
        es::Vec3 from = place.at;
        if (place.out.z < 0 && !body_.InBay(from) && from.z < body_.floor + 0.15) from.z = body_.floor - 0.05;
        const bool open = field.At(from, source);
        std::vector<es::Vec3> at;
        for (int r = 0; r < kRings; ++r) for (int a = 0; a < (r == kRings - 1 ? 1 : kAzimuths); ++a) at.push_back(Ring(r, a));
        at.push_back(mounts_[0]); at.push_back(mounts_[1]);
        // Round a truck the second ring listens at three heights: at any one of them the road's reflection may cancel the
        // direct sound just there, and the ratio to the empty road would say nothing about the body.
        const size_t heard = at.size();
        if (body_.truck) for (double z : {0.40, 0.72}) for (int a = 0; a < kAzimuths; ++a) { at.push_back(Ring(1, a)); at.back().z = z * body_.roof; }
        std::vector<WaveField::Point> ear(at.size());
        std::vector<char> free(at.size());
        for (size_t i = 0; i < at.size(); ++i) free[i] = field.At(at[i], ear[i]);
        // 38 ms: across the box and the bay's ringing. A running DFT per listener at each band's frequencies.
        static constexpr double hz[] = {70, 90, 115, 145, 180, 225, 280, 350, 430, 500, 570, 640, kTopHz};
        static constexpr int bandOf[] = {0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2}, lines = 13;
        const int steps = (int)((body_.truck ? 0.050 : 0.038) / field.Dt());
        std::vector<float> re(at.size() * lines), im(at.size() * lines), turn((size_t)steps * 2 * lines);
        for (int n = 0; n < steps; ++n) for (int l = 0; l < lines; ++l) {
            const double w = 2 * kPi * hz[l] * n * field.Dt();
            turn[(size_t)n * 2 * lines + l] = (float)std::cos(w); turn[(size_t)n * 2 * lines + lines + l] = (float)std::sin(w);
        }
        struct Ear { size_t listener; int cell; float w; };
        std::vector<std::vector<Ear>> ears(field.Nz());   // by the slice they listen in
        for (size_t i = 0; i < at.size(); ++i)
            for (int n = 0; n < 8; ++n) if (free[i] && ear[i].w[n] > 0) ears[ear[i].cell[n] / (field.Nx() * field.Ny())].push_back({i, ear[i].cell[n], ear[i].w[n]});
        if (open) {
            field.Drive(source, 1.0f);
            field.March(steps, [&](int n, int k, const float* p) {
                const float* c = &turn[(size_t)n * 2 * lines];
                for (const Ear& e : ears[k]) {
                    const float y = e.w * p[e.cell];
                    float *r = &re[e.listener * lines], *m = &im[e.listener * lines];
                    for (int l = 0; l < lines; ++l) { r[l] += y * c[l]; m[l] -= y * c[lines + l]; }
                }
            });
        }
        std::vector<Gains> gain(heard);
        std::vector<std::array<double, 3>> gots(at.size()), wants(at.size());
        for (size_t i = 0; i < at.size(); ++i) {
            const double direct = std::max((at[i] - place.at).Norm(), 0.1);
            es::Vec3 below = place.at; below.z = -below.z;
            const double bounced = std::max((at[i] - below).Norm(), 0.1);
            auto &got = gots[i], &want = wants[i];
            got = {}; want = {};
            for (int l = 0; l < lines; ++l) {
                const double k = 2 * kPi * hz[l] / WaveField::kC;
                const auto empty = std::polar(1 / direct, -k * direct) + std::polar(1 / bounced, -k * bounced);
                got[bandOf[l]] += (double)re[i * lines + l] * re[i * lines + l] + (double)im[i * lines + l] * im[i * lines + l];
                want[bandOf[l]] += std::norm(empty);
            }
        }
        for (size_t i = 0; i < heard; ++i) {
            auto &got = gots[i], &want = wants[i];
            if (body_.truck && i / kAzimuths == 1)
                for (size_t other : {heard + i - kAzimuths, heard + i}) for (int b = 0; b < 3; ++b) got[b] += gots[other][b], want[b] += wants[other][b];
            for (int b = 0; b < 3; ++b) gain[i][b] = free[i] ? (float)std::clamp(std::sqrt(got[b] / want[b]), 0.02, 4.0) : 1.0f;
            // Above the grid's reach: in the open it goes on as it is, in the shadow it falls with the square root of
            // the frequency, the deeper the shadow the closer to that.
            const float shadow = std::clamp(-20 * std::log10(gain[i][2]) / 8, 0.0f, 1.0f);
            gain[i][3] = std::max(std::min(gain[i][2], 1.4f) * std::pow((float)kTopHz / 2600, 0.5f * shadow), 0.056f);
        }
        for (int r = 0; r < kRings - 1; ++r) {   // a cone some 30 degrees wide: the finest ripples belong to one distance only
            Gains raw[kAzimuths];
            for (int a = 0; a < kAzimuths; ++a) raw[a] = gain[r * kAzimuths + a];
            for (int a = 0; a < kAzimuths; ++a) for (int b = 0; b < kBands; ++b) {
                const float l = raw[(a + kAzimuths - 1) % kAzimuths][b], m = raw[a][b], n = raw[(a + 1) % kAzimuths][b];
                gain[r * kAzimuths + a][b] = std::sqrt(0.25f * l * l + 0.5f * m * m + 0.25f * n * n);
            }
        }
        size_t i = 0;
        for (int r = 0; r < kRings; ++r) for (int a = 0; a < kAzimuths; ++a) out.ring[r][a] = r == kRings - 1 ? gain[i] : gain[i++];
        ++i;
        out.mount[0] = gain[i]; out.mount[1] = gain[i + 1];
        if (place.pair) {   // the body is the same on both sides
            const Pattern one = out;
            for (int r = 0; r < kRings; ++r) for (int a = 0; a < kAzimuths; ++a) for (int b = 0; b < kBands; ++b) {
                const float x = one.ring[r][a][b], y = one.ring[r][(kAzimuths - a) % kAzimuths][b];
                out.ring[r][a][b] = std::sqrt(0.5f * (x * x + y * y));
            }
        }
        for (int b = 0; b < kBands; ++b) {
            double sum = 0;
            for (int r = 0; r < 2; ++r) for (int a = 0; a < kAzimuths; ++a) sum += out.ring[r][a][b] * out.ring[r][a][b];
            out.mean[b] = (float)std::sqrt(sum / (2 * kAzimuths));
        }
        if (!place.fitted) return;
        double level = 0;
        for (int b = 0; b < kBands; ++b) level += std::log(std::max(out.mean[b], 1e-3f)) / kBands;
        const float k = (float)std::exp(-level);
        auto scale = [k](Gains& g) { for (float& x : g) x *= k; };
        for (auto& ring : out.ring) for (Gains& g : ring) scale(g);
        scale(out.mount[0]); scale(out.mount[1]); scale(out.mean);
    }
};

} // namespace syn
