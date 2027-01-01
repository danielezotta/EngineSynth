// Where the engine's sources are heard: each point source over its own path through the air (Emitter), and
// the reverberant fields of the cabin at the driver's head and of the surroundings outside (both Cabin), in stereo. The receivers are a spaced pair of
// omni mics, micSpacing apart: 0.175 m (stereoWidth 1) is a head's ear spacing, 0 is mono.
#pragma once
#include "../core/Acoustics.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace syn {

// A point source heard at several receivers: its signal (pressure x distance, Pa m) goes into one delay line and
// each receiver path (a tap) reads it r / c later, scaled 1 / r. A receiver that moves moves its read point, so a
// changing distance makes the Doppler shift by itself. Delays and gains ramp linearly over a control interval; the
// read point moves at most half a sample per sample (no time reversal), and a delay that can't get there in time
// keeps going at that rate until it does. Each tap keeps its own filter state (two
// optional one-pole low-passes: air absorption, the outlet's beaming, head shadow, ground roughness), so paths never
// share history; a tap can be copied whole (a camera cut fades the old path out while the new one fades in).
class Emitter {
public:
    static constexpr int kTaps = 4;   // the default count (Init's): the legacy listener's two mics, head, field feed

    struct Tap {
        // At 250 m a float delay advances in 1/256-sample increments. Accumulate
        // in double so slow motion survives all 64 steps of a 48 kHz control ramp.
        double d = 1, dStep = 0;
        float g = 0, gStep = 0, target = 1, gTarget = 0;
        int left = 0;                 // samples of ramp left; < 0: catching up at the slope cap
        bool primed = false;
        // Standing still, a tap reads through the same eight weights every sample: kept here with how far back they start.
        bool still = false;
        int back = 0;
        float weight[8];
        es::ac::LowPass lp[2];
        bool on[2] = {false, false};
        // What the car does to the sound on this path (Radiation.h): a gain per band, gliding.
        bool toneOn = false;
        float tone[4] = {1, 1, 1, 1}, toneTo[4] = {1, 1, 1, 1}, low[4] = {};   // low[3] stays 0
    };

    void Init(float fs, float maxMetres, int taps = kTaps)
    {
        int n = 16;
        while (n < (int)(maxMetres / 343.0f * fs) + 8) n *= 2;
        b_.assign(n + 8, 0.0f);   // the first eight again after the end: a read never wraps
        mask_ = n - 1;
        w_ = 0;
        quiet_ = 0;
        tap_.assign(std::max(taps, 1), Tap());
        fs_ = fs;
        static constexpr float split[3] = {155.0f, 465.0f, 1400.0f};   // Radiation::kSplit
        for (int i = 0; i < 3; ++i) splitA_[i] = -std::expm1(-es::ac::kTwoPi * split[i] / fs);
        glide_ = 1.0f - std::exp(-1.0f / (0.004f * fs));
        kernel_ = &DelayKernel();
    }
    int Taps() const { return (int)tap_.size(); }
    float MaxDelay() const { return (float)(mask_ - 4); }
    float Delay(int k) const { return (float)tap_[k].d; }   // tap k's current delay, samples
    float Gain(int k) const { return tap_[k].g; }
    // Tap k: delay (samples) and gain to reach over the next n samples, or at once (snap).
    void Aim(int k, float delay, float gain, int n, bool snap)
    {
        Tap& t = tap_[k];
        delay = std::min(std::max(delay, 1.0f), MaxDelay());
        if (t.still && !snap && delay == t.target && gain == t.gTarget && t.d == t.target && t.g == t.gTarget) return;   // there already
        t.still = false;
        t.target = delay;
        t.gTarget = gain;
        if (snap || !t.primed || n <= 0) { t.d = delay; t.g = gain; t.dStep = t.gStep = 0; t.left = 0; t.primed = true; return; }
        t.dStep = std::clamp((delay - t.d) / n, -0.5, 0.5);
        t.gStep = (gain - t.g) / n;
        t.left = n;
    }
    // A path corner can lie above Nyquist. Its sampled pole tends continuously to
    // zero as the corner rises, so a passing car never crosses a hard bypass threshold.
    void Filter(int k, int f, float hz)
    {
        Tap& t = tap_[k];
        t.lp[f].a = hz > 0 ? -std::expm1(-es::ac::kTwoPi * hz / fs_) : 1.0f;
        t.on[f] = t.lp[f].a < 1.0f;
    }
    // What the car does to tap k (Radiation.h), reached over a few ms or at once.
    void Tone(int k, const std::array<float, 4>& gains, bool snap)
    {
        Tap& t = tap_[k];
        for (int i = 0; i < 4; ++i) { t.toneTo[i] = gains[i]; if (snap || !t.toneOn) t.tone[i] = gains[i]; }
        t.toneOn = true;
    }
    // Copies tap from (its ramp, filters and their state) to tap to.
    void CopyTap(int from, int to) { tap_[to] = tap_[from]; }
    // Clears tap k's filter state (a new shot starts without the last one's history).
    void ResetFilters(int k) { tap_[k].lp[0].y = tap_[k].lp[1].y = 0; std::fill(tap_[k].low, tap_[k].low + 3, 0.0f); }
    // Silences tap k (gain 0, no ramp): Read skips it.
    void Mute(int k) { Tap& t = tap_[k]; t.g = t.gTarget = t.gStep = 0; t.left = 0; t.still = false; }
    bool Silent(int k) const { const Tap& t = tap_[k]; return t.g == 0 && t.gTarget == 0 && t.left == 0; }
    void Push(float x)
    {
        b_[w_] = x;
        if (w_ < 8) b_[mask_ + 1 + w_] = x;
        w_ = (w_ + 1) & mask_;
        quiet_ = x == 0 ? std::min(quiet_ + 1, 1 << 30) : 0;
    }
    // Tap k's output for the sample last pushed; advances its ramp.
    float Read(int k)
    {
        Tap& t = tap_[k];
        if (t.left > 0) {
            t.d += t.dStep; t.g += t.gStep;
            if (--t.left == 0) {
                t.g = t.gTarget;   // exactly, not what n steps summed to
                if (t.d != t.target) t.left = -1;   // the slope cap (or rounding) held it back: on to the target
            }
        } else if (t.left < 0) {
            double rest = t.target - t.d;
            if (std::fabs(rest) <= 0.5f) { t.d = t.target; t.left = 0; }
            else t.d += rest > 0 ? 0.5f : -0.5f;
        }
        if (t.g == 0 && t.left == 0) return 0.0f;
        if (quiet_ > (int)t.d + kSettled) {   // only zeros on this path, and its filters have rung out
            if (t.toneOn) Glide(t);
            return 0.0f;
        }
        float y;
        if (t.still) {
            const float* s = &b_[(w_ - 1 - t.back) & mask_];
            y = es::ac::Sum4(_mm_add_ps(_mm_mul_ps(_mm_loadu_ps(t.weight), _mm_loadu_ps(s)), _mm_mul_ps(_mm_loadu_ps(t.weight + 4), _mm_loadu_ps(s + 4))));
            return Shape(t, y);
        }
        const double d = std::clamp(t.d, 1.0, (double)MaxDelay());
        int i = (int)d;
        if (d == i) {
            y = At(i);
        } else if (i >= 3) {
            const float phase = (float)((d - i) * kPhases);
            // A fractional part just below one can round up to the last row.
            const int row = std::min((int)phase, kPhases - 1);
            const float mix = phase - row;
            const float* a = (*kernel_)[row].data();
            const float* b = a + 8;
            const float* s = &b_[(w_ - 1 - (i + 4)) & mask_];
            const __m128 m = _mm_set1_ps(mix), a0 = _mm_loadu_ps(a), a1 = _mm_loadu_ps(a + 4);
            const __m128 k0 = _mm_add_ps(a0, _mm_mul_ps(m, _mm_sub_ps(_mm_loadu_ps(b), a0)));
            const __m128 k1 = _mm_add_ps(a1, _mm_mul_ps(m, _mm_sub_ps(_mm_loadu_ps(b + 4), a1)));
            y = es::ac::Sum4(_mm_add_ps(_mm_mul_ps(k0, _mm_loadu_ps(s)), _mm_mul_ps(k1, _mm_loadu_ps(s + 4))));
            if (t.left == 0) { _mm_storeu_ps(t.weight, k0); _mm_storeu_ps(t.weight + 4, k1); t.back = i + 4; t.still = true; }
        } else {
            // Less than three samples of flight time: the wider kernel would need future audio.
            float u = (float)(d - i + 1.0);
            float h0 = -(u - 1) * (u - 2) * (u - 3) * (1.0f / 6), h1 = u * (u - 2) * (u - 3) * 0.5f;
            float h2 = -u * (u - 1) * (u - 3) * 0.5f, h3 = u * (u - 1) * (u - 2) * (1.0f / 6);
            y = h0 * At(i - 1) + h1 * At(i) + h2 * At(i + 1) + h3 * At(i + 2);
        }
        return Shape(t, y);
    }

private:
    // The path's filters and its gain.
    float Shape(Tap& t, float y) const
    {
        for (int f = 0; f < 2; ++f) {
            if (t.on[f]) y = t.lp[f].Run(y);
            else t.lp[f].y = y;   // keep the previous input when a bypassed path starts filtering again
        }
        if (t.toneOn) {
            // The bands: what each of the three low-passes lets through, less what the one below it does.
            __m128 low = _mm_loadu_ps(t.low);
            low = _mm_add_ps(low, _mm_mul_ps(_mm_loadu_ps(splitA_), _mm_sub_ps(_mm_set1_ps(y), low)));
            _mm_storeu_ps(t.low, low);
            const __m128 upTo = _mm_add_ps(low, _mm_set_ps(y, 0, 0, 0));
            const __m128 below = _mm_castsi128_ps(_mm_slli_si128(_mm_castps_si128(upTo), 4));
            y = es::ac::Sum4(_mm_mul_ps(Glide(t), _mm_sub_ps(upTo, below)));
        }
        return t.g * y;
    }
    static constexpr int kSettled = 8192;   // samples: over 100 time constants of the slowest filter on a path
    // One step of tap t's tone towards its target.
    __m128 Glide(Tap& t) const
    {
        const __m128 now = _mm_loadu_ps(t.tone);
        const __m128 next = _mm_add_ps(now, _mm_mul_ps(_mm_set1_ps(glide_), _mm_sub_ps(_mm_loadu_ps(t.toneTo), now)));
        _mm_storeu_ps(t.tone, next);
        return next;
    }
    // Eight-point Lanczos interpolation for the receiver only. Normalise each
    // phase for unity DC gain. Init warms the shared table before the first read.
    // Each row runs from the oldest sample to the newest, as they lie in the line.
    static constexpr int kPhases = 256;
    using Kernel = std::array<std::array<float, 8>, kPhases + 1>;
    static const Kernel& DelayKernel()
    {
        static const Kernel table = [] {
            Kernel h{};
            h.front()[4] = h.back()[3] = 1;
            for (int p = 1; p < kPhases; ++p) {
                double sum = 0;
                for (int j = 0; j < 8; ++j) {
                    const double x = 3.141592653589793 * (j - 3 - (double)p / kPhases);
                    h[p][7 - j] = (float)((std::sin(x) / x) * (std::sin(x / 4) / (x / 4)));
                    sum += h[p][7 - j];
                }
                for (float& w : h[p]) w = (float)(w / sum);
            }
            return h;
        }();
        return table;
    }
    const Kernel* kernel_ = nullptr;
    float At(int delay) const { return b_[(w_ - 1 - delay) & mask_]; }   // delay 0 = the sample last pushed
    std::vector<float> b_;
    int mask_ = 15, w_ = 0, quiet_ = 0;   // quiet_: zeros pushed in a row
    float fs_ = 48000;
    float splitA_[4] = {}, glide_ = 1;   // the tones' crossovers and glide
    std::vector<Tap> tap_ = std::vector<Tap>(kTaps);
};

// The cabin's sound field at the driver's head, in stereo. The engine sets its level (what the body lets through
// into the diffuse field, p_in^2 = p_out^2 tau S / A); this gives it the field's time structure and its coherence
// at the two mics, keeping the level in every band.
// - Below the Schroeder frequency, 2000 sqrt(T60 / V) (~450 Hz for a 2.9 m^3, 0.15 s cabin), the cabin has too few
//   modes for a diffuse field: it is driven as one pressure chamber, the same at both mics.
// - Above it, the diffuse field: three reverberators, each a chain of six Schroeder allpasses (delays around the
//   mean free path 4V / S, distinct primes; the chains start a fraction of a mean free path apart) decaying at T60.
//   An allpass is flat: a band's level is the transmitted one exactly, where a feedback delay network short enough
//   for this cabin's 2-6 ms reflections has too few modes, and its third-octave levels scatter by +-4 dB.
// - Two mics d apart in a diffuse field see the coherence sin(kd) / (kd) (Cook et al. 1955). The three
//   uncorrelated reverberators make it: left = LP(m) + HP(a), right = LP(m) + HP(b), crossing over at c / (pi d).
//   The coherence, 1 / (1 + (f / fc)^2), stays within 0.05 of sin(kd) / (kd) up to kd = 2 and goes to 0 above, as
//   the field's does on average (more slowly).
// Both crossovers are power-complementary first-order pairs, LP = (1 + A) / 2 and HP = (1 - A) / 2 of one allpass A,
// so each channel keeps unit power. wet (0..1) blends the band above the Schroeder frequency from dry (0, the same at
// both mics) to the field (1), in power.
class Cabin {
public:
    void Set(float fs, float length, float width, float height, float rt60, float micSpacing, float wet = 1.0f)
    {
        wet = std::min(std::max(wet, 0.0f), 1.0f);
        dry_ = std::sqrt(1.0f - wet);
        wet_ = std::sqrt(wet);
        const float c = 343.0f;
        float V = length * width * height, S = 2.0f * (length * width + length * height + width * height);
        rt60 = std::max(rt60, 0.02f);
        schroeder_ = std::min(2000.0f * std::sqrt(rt60 / V), 0.45f * fs);
        room_.Set(schroeder_, fs);
        float mfp = 4.0f * V / S / c * fs;   // mean free path, samples
        // Chain j: lead-in delay, then its sections' delays, in mean free paths. Chains with near-scaled delay sets
        // ring alike, a lead-in apart, and correlate in whole octaves; this split of 18 delays over 0.5 - 2.6 mean
        // free paths (searched, three cabin sizes) leaves each pair's mean third-octave correlation within +-0.03.
        const float lead[kChains] = {0.0f, 0.77f, 0.46f};
        const float sect[kChains][kSections] = {{0.854f, 1.846f, 1.968f, 2.103f, 2.356f, 2.506f},
                                                {0.508f, 0.647f, 0.764f, 0.982f, 1.506f, 2.618f},
                                                {1.140f, 1.211f, 1.384f, 1.610f, 1.723f, 2.230f}};
        std::vector<int> used;
        for (int j = 0; j < kChains; ++j) {
            lead_[j].assign(std::max(1, (int)std::lround(lead[j] * mfp)), 0.0f);
            leadPos_[j] = 0;
            for (int i = 0; i < kSections; ++i) {
                int n = std::max(2, (int)std::lround(sect[j][i] * mfp));
                while (!Prime(n) || std::find(used.begin(), used.end(), n) != used.end()) ++n;
                used.push_back(n);
                ap_[j][i].Init(n);
            }
        }
        // A chain's tail decays slower than its sections' poles (their products pile up): per chain, find the pole
        // decay that gives T60 from the impulse response's energy decay, -5 to -25 dB.
        for (int j = 0; j < kChains; ++j) {
            float poles = rt60;
            for (int it = 0; it < 4; ++it) {
                for (Allpass& a : ap_[j]) a.SetDecay(poles, fs);
                poles *= rt60 / std::max(Measure(j, fs, rt60), 1e-3f);
            }
            for (Allpass& a : ap_[j]) a.SetDecay(poles, fs);
        }
        mono_ = micSpacing < 1e-3f;
        float fc = mono_ ? 1000.0f : c / (3.14159265f * micSpacing);
        for (Split& s : mic_) s.Set(fc, fs);
    }
    float Schroeder() const { return schroeder_; }
    float Dry() const { return dry_; }
    float Wet() const { return wet_; }
    bool Mono() const { return mono_; }

    // First-order allpass (bilinear), its 90 deg point at fc: LP = (1 + A) / 2, HP = (1 - A) / 2 of one allpass A.
    struct Split {
        float c = 0, x1 = 0, y1 = 0;
        void Set(float fc, float fs)
        {
            float k = std::tan(3.14159265f * std::min(fc, 0.45f * fs) / fs);
            c = (k - 1.0f) / (k + 1.0f);
            x1 = y1 = 0;
        }
        float Run(float x) { float y = c * x + x1 - c * y1; x1 = x; y1 = y; return y; }
        float Hi(float x) { return 0.5f * (x - Run(x)); }
    };

    // The field's parts for receivers that bring their own direct sound and early reflections: the pressure chamber
    // below the Schroeder frequency (lo, the same everywhere in the cabin) and the late diffuse field above it at the
    // two mics, its level lateShare x wet (the rest of wet goes to the receivers' early reflections). Run is these plus
    // the dry high band, the same at both mics.
    void Field(float x, float lateShare, float& lo, float& lateL, float& lateR)
    {
        float ap = room_.Run(x);
        lo = 0.5f * (x + ap);
        float hi = 0.5f * (x - ap);
        float o[kChains];
        for (int j = 0; j < kChains; ++j) o[j] = wet_ * lateShare * Chain(j, hi);
        if (mono_) { lateL = lateR = o[0]; return; }
        float m = 0.5f * (o[0] + mic_[0].Run(o[0]));
        lateL = m + 0.5f * (o[1] - mic_[1].Run(o[1]));
        lateR = m + 0.5f * (o[2] - mic_[2].Run(o[2]));
    }

    void Run(float x, float& l, float& r)
    {
        float ap = room_.Run(x);
        float lo = 0.5f * (x + ap);   // the pressure chamber below the Schroeder frequency
        float hi = 0.5f * (x - ap);
        float o[kChains];
        for (int j = 0; j < kChains; ++j) o[j] = wet_ * Chain(j, hi);
        lo += dry_ * hi;
        if (mono_) { l = r = lo + o[0]; return; }
        float m = 0.5f * (o[0] + mic_[0].Run(o[0]));
        l = lo + m + 0.5f * (o[1] - mic_[1].Run(o[1]));
        r = lo + m + 0.5f * (o[2] - mic_[2].Run(o[2]));
    }

private:
    static constexpr int kChains = 3, kSections = 6;
    // Schroeder allpass, y[n] = -g x[n] + x[n - D] + g y[n - D] (one line holds w = x + g w[n - D]), its poles
    // decaying 60 dB in t60.
    struct Allpass {
        std::vector<float> w;
        int pos = 0;
        float g = 0;
        void Init(int n) { w.assign(n, 0.0f); pos = 0; }
        void SetDecay(float t60, float fs) { g = std::pow(10.0f, -3.0f * w.size() / (fs * t60)); std::fill(w.begin(), w.end(), 0.0f); }
        float Run(float x)
        {
            float d = w[pos];
            float v = x + g * d;
            w[pos] = v;
            if (++pos == (int)w.size()) pos = 0;
            return d - g * v;
        }
    };
    static bool Prime(int n)
    {
        if (n < 2) return false;
        for (int d = 2; d * d <= n; ++d)
            if (n % d == 0) return false;
        return true;
    }
    float Chain(int j, float x)
    {
        std::vector<float>& d = lead_[j];
        float y = d[leadPos_[j]];
        d[leadPos_[j]] = x;
        if (++leadPos_[j] == (int)d.size()) leadPos_[j] = 0;
        for (Allpass& a : ap_[j]) y = a.Run(y);
        return y;
    }
    // T60 of chain j's impulse response, from its energy decay -5 to -25 dB; leaves the chain cleared.
    float Measure(int j, float fs, float rt60)
    {
        std::vector<double> e((size_t)(4.0f * rt60 * fs));
        for (size_t k = 0; k < e.size(); ++k) {
            float y = Chain(j, k == 0 ? 1.0f : 0.0f);
            e[k] = (double)y * y;
        }
        for (size_t k = e.size() - 1; k > 0; --k) e[k - 1] += e[k];
        size_t k5 = 0, k25;
        while (k5 < e.size() && e[k5] > e[0] * 0.3162) ++k5;
        k25 = k5;
        while (k25 < e.size() && e[k25] > e[0] * 0.003162) ++k25;
        std::fill(lead_[j].begin(), lead_[j].end(), 0.0f);
        for (Allpass& a : ap_[j]) std::fill(a.w.begin(), a.w.end(), 0.0f);
        return 3.0f * (float)(k25 - k5) / fs;
    }

    std::vector<float> lead_[kChains];
    int leadPos_[kChains] = {};
    Allpass ap_[kChains][kSections];
    Split room_, mic_[3];
    float schroeder_ = 450, dry_ = 0, wet_ = 1;
    bool mono_ = false;
};

}
