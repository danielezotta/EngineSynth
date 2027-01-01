// The app's clock. The engine is run at the chosen speed, from real time down to a standstill, and what it makes is
// stretched by the same factor, as a tape played slower: half the speed is an octave lower. The scene shows the moment
// that is heard, so sound and picture slow down together.
#pragma once
#include "../synth/Engine.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <vector>

namespace app {

class Player {
public:
    static constexpr int kSources = syn::Stems::kSources + 2;   // the engine's stems, the tyres, the wind
    struct Moment { double time = 0, rate = 1; };               // the engine's clock (s) as heard now, and its speed

    Player(syn::Engine& synth, int sampleRate) : synth_(synth), fs_(sampleRate), tape_(2 * kTape)
    {
        const double pi = 3.14159265358979;
        kernel_.resize((kPhases + 1) * kTaps);
        for (int p = 0; p <= kPhases; ++p)   // a windowed sinc: the sound between two samples
            for (int i = 0; i < kTaps; ++i) {
                const double x = i - (kTaps / 2 - 1) - (double)p / kPhases, w = std::cos(0.5 * pi * std::clamp(x / (kTaps / 2), -1.0, 1.0));
                kernel_[(size_t)p * kTaps + i] = (float)(std::fabs(x) < 1e-9 ? 1.0 : std::sin(pi * x) / (pi * x) * w * w);
            }
        const double k = std::tan(pi * kLowestHz / fs_), n = 1 / (1 + std::sqrt(2.0) * k + k * k);
        b_ = (float)n; a1_ = (float)(2 * (k * k - 1) * n); a2_ = (float)((1 - std::sqrt(2.0) * k + k * k) * n);
        for (auto& p : power_) p.store(0.0f);
        stamp_.wall = Wall();
    }

    void SetSpeed(double speed) { target_.store(std::clamp(speed, 0.0, 1.0)); }
    double Speed() const { return target_.load(); }
    // A new engine starts from still air: this much of it goes by unheard, whatever the speed.
    void Skip(double seconds) { skip_.store((int)(seconds * fs_)); }
    // A standing clock moved on by this much.
    void Nudge(double seconds) { nudge_.store(nudge_.load() + (float)(seconds * fs_)); }
    float Power(int source) const { return power_[source].load(); }     // mean square before it travels
    float OutputPower() const { return output_.load(); }

    // The sound device's turn: n stereo frames.
    void Render(float* out, int n)
    {
        std::lock_guard<std::mutex> g(render_);
        if (int left = skip_.load(); left > 0) {
            for (int todo = std::min(left, 3 * n); todo > 0;) { const int m = std::min(todo, kBlock); Make(m); todo -= m; }
            left = std::max(0, left - 3 * n);
            skip_.store(left);
            at_ = (double)(made_ - kTaps / 2 - 1);
            std::fill(out, out + 2 * n, 0.0f);
            Stamp();
            return;
        }
        const double target = target_.load(), follow = 1 - std::exp(-1 / (0.09 * fs_));
        float step = nudge_.exchange(0.0f) / n;
        double sum = 0;
        for (int k = 0; k < n; ++k) {
            speed_ += (target - speed_) * follow;
            if (std::fabs(speed_ - target) < 2e-4 * std::max(target, 0.01)) speed_ = target;
            at_ += speed_ + step;
            const long long first = (long long)std::floor(at_) - (kTaps / 2 - 1);
            while (first + kTaps > made_) Make((int)std::clamp<double>((n - k) * speed_ + 1, kLeast, kBlock));
            float x[2];
            Read(first, at_ - std::floor(at_), x);
            Slowed(x);
            for (int c = 0; c < 2; ++c) { out[2 * k + c] = x[c]; sum += (double)x[c] * x[c]; }
        }
        output_.store((float)(sum / (2 * n)));
        Stamp();
    }
    // Without a sound device the window keeps the clock going.
    void Idle()
    {
        double last;
        { std::lock_guard<std::mutex> g(stampLock_); last = stamp_.wall; }
        const double late = Wall() - last;
        if (late < 0.25) { idle_ = false; return; }
        float scratch[2 * 256];
        const int n = idle_ ? (int)(std::min(Wall() - idleAt_, 0.05) * fs_) : 256;
        for (int left = n; left > 0; left -= 256) Render(scratch, std::min(left, 256));
        idle_ = true;
        idleAt_ = Wall();
        std::lock_guard<std::mutex> g(stampLock_);
        stamp_.wall = last;   // still none
        idleStamp_ = idleAt_;
    }

    // What is coming out of the speakers now, for the window's thread, moving evenly though the device asks in bursts.
    Moment Now()
    {
        Heard s;
        { std::lock_guard<std::mutex> g(stampLock_); s = stamp_; }
        const double wall = Wall(), since = std::clamp(wall - (idle_ ? idleStamp_ : s.wall), 0.0, 0.05), dt = std::clamp(wall - asked_, 0.0, 0.25);
        const double to = s.time + (since - kLatency) * s.rate;
        asked_ = wall;
        now_.time += dt * s.rate;
        const double off = to - now_.time;
        now_.time += std::fabs(off) > 0.08 * s.rate + 0.002 ? off : off * std::min(1.0, dt / 0.15);
        now_.rate = s.rate;
        return now_;
    }
    // The moment at the end of the last block, for a render that is not played.
    Moment Made() { std::lock_guard<std::mutex> g(stampLock_); return {stamp_.time, stamp_.rate}; }
    // How far the engine is made ahead of what is heard, at speed 1.
    static constexpr double kLatency = 0.025;

private:
    static constexpr int kTape = 1 << 14, kTaps = 32, kPhases = 512, kBlock = 512, kLeast = 8;
    static constexpr double kLowestHz = 28;
    struct Heard { double time = 0, rate = 1, wall = 0; };

    syn::Engine& synth_;
    int fs_;
    std::mutex render_, stampLock_;
    std::vector<float> tape_, kernel_;
    long long made_ = kTaps;             // samples on the tape since the start; it holds the last kTape
    double at_ = kTaps / 2, speed_ = 1;  // where it is read, and how fast
    std::atomic<double> target_{1};
    std::atomic<int> skip_{0};
    std::atomic<float> nudge_{0}, output_{0};
    std::array<std::atomic<float>, kSources> power_;
    float stem_[kSources][kBlock], made2_[2 * kBlock];
    float b_ = 1, a1_ = 0, a2_ = 0, z_[2][2] = {};
    double loud_ = 1e-9, left_ = 1e-9, gain_ = 1, peak_ = 0;
    Heard stamp_;
    bool idle_ = false;
    double idleAt_ = 0, idleStamp_ = 0, asked_ = 0;
    Moment now_;

    static double Wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
    void Make(int n)
    {
        syn::Stems st;
        for (int i = 0; i < syn::Stems::kSources; ++i) st.source[i] = stem_[i];
        st.tyres = stem_[kSources - 2]; st.wind = stem_[kSources - 1];
        for (auto& s : stem_) std::fill_n(s, n, 0.0f);
        synth_.render(made2_, n, &st);
        for (int k = 0; k < n; ++k, ++made_) {
            const size_t i = 2 * (size_t)(made_ % kTape);
            tape_[i] = made2_[2 * k]; tape_[i + 1] = made2_[2 * k + 1];
        }
        const float share = 1 - std::exp(-n / (0.006f * fs_));
        for (int i = 0; i < kSources; ++i) {
            double p = 0;
            for (int k = 0; k < n; ++k) p += (double)stem_[i][k] * stem_[i][k];
            power_[i].store(power_[i].load() + ((float)(p / n) - power_[i].load()) * share);
        }
    }
    void Read(long long first, double part, float x[2]) const
    {
        const double p = part * kPhases;
        const int i = std::min((int)p, kPhases - 1);
        const float t = (float)(p - i), *a = &kernel_[(size_t)i * kTaps], *b = a + kTaps;
        x[0] = x[1] = 0;
        for (int k = 0; k < kTaps; ++k) {
            const float w = a[k] + (b[k] - a[k]) * t;
            const size_t s = 2 * (size_t)((first + k) % kTape);
            x[0] += w * tape_[s]; x[1] += w * tape_[s + 1];
        }
    }
    // Slowed sound sinks below hearing: what no loudspeaker can play is taken out, and the rest is raised towards the
    // level the whole had, 18 dB at most. Nothing of this at real time.
    void Slowed(float x[2])
    {
        const float share = (float)std::clamp((0.9 - speed_) / 0.3, 0.0, 1.0);
        float y[2];
        for (int c = 0; c < 2; ++c) {
            y[c] = b_ * x[c] + z_[c][0];
            z_[c][0] = -2 * b_ * x[c] - a1_ * y[c] + z_[c][1];
            z_[c][1] = b_ * x[c] - a2_ * y[c];
        }
        const double slow = 1.0 / (0.4 * fs_);
        loud_ += ((double)x[0] * x[0] + (double)x[1] * x[1] - loud_) * slow;
        left_ += ((double)y[0] * y[0] + (double)y[1] * y[1] - left_) * slow;
        if (share <= 0) { gain_ = 1; peak_ = 0; return; }
        gain_ += (std::clamp(std::sqrt((loud_ + 1e-12) / (left_ + 1e-12)), 1.0, 8.0) - gain_) * 4 * slow;
        const double g = 1 + (gain_ - 1) * share;
        for (int c = 0; c < 2; ++c) x[c] = (float)(g * (x[c] + (y[c] - x[c]) * share));
        peak_ = std::max({(double)std::fabs(x[0]), (double)std::fabs(x[1]), peak_ * (1 - 1 / (0.08 * fs_))});
        if (peak_ > 0.9) for (int c = 0; c < 2; ++c) x[c] = (float)(x[c] * 0.9 / peak_);
    }
    void Stamp()
    {
        std::lock_guard<std::mutex> g(stampLock_);
        stamp_ = {synth_.clock() - (made_ - at_) / fs_, speed_, Wall()};
    }
};

} // namespace app
