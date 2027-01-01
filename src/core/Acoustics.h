// Signal-processing and acoustic building blocks of the synth: filters, delay lines and the waveguide pipe
// elements (wall loss, open end, throttle, nonlinear travel time). Header-only so the
// unit tests (src\test\AcousticsTest.cpp) can check them against the acoustics they model.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <emmintrin.h>
#include <vector>

namespace es {
namespace ac {

// Four floats at a time (SSE2, which every CPU the games run on has): the sum of the lanes.
inline float Sum4(__m128 v)
{
    const __m128 two = _mm_add_ps(v, _mm_movehl_ps(v, v));
    return _mm_cvtss_f32(_mm_add_ss(two, _mm_shuffle_ps(two, two, 1)));
}

constexpr float kPi = 3.14159265358979f;
constexpr float kTwoPi = 2.0f * kPi;
inline float Lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float Smoothing(float seconds, float fs) { return 1.0f - std::exp(-1.0f / (seconds * fs)); }

struct Rng {
    uint32_t s = 0x9E3779B9u;
    float Uni() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (s >> 8) * (1.0f / 16777216.0f); }
    float Bi() { return Uni() * 2.0f - 1.0f; }
    // Approximately normal, unit standard deviation (sum of three uniforms, bounded at +-3).
    float Gauss() { return (Uni() + Uni() + Uni() - 1.5f) * 2.0f; }
};

struct LowPass {
    float a = 1, y = 0;
    void Set(float hz, float fs) { a = 1.0f - std::exp(-kTwoPi * std::min(hz, fs * 0.45f) / fs); }
    float Run(float x) { y += a * (x - y); return y; }
};

struct HighPass {
    LowPass lp;
    void Set(float hz, float fs) { lp.Set(hz, fs); }
    float Run(float x) { return x - lp.Run(x); }
};

// RBJ band-pass, 0 dB peak gain.
struct BandPass {
    float b0 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void Set(float hz, float q, float fs)
    {
        float w = kTwoPi * std::min(hz, fs * 0.45f) / fs;
        float alpha = std::sin(w) / (2.0f * q);
        float a0 = 1.0f + alpha;
        b0 = alpha / a0; b2 = -alpha / a0;
        a1 = -2.0f * std::cos(w) / a0; a2 = (1.0f - alpha) / a0;
    }
    float Run(float x)
    {
        float y = b0 * x + z1;
        z1 = -a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// RBJ peaking EQ (one octave wide at q = 1.41).
struct Peaking {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void Set(float hz, float db, float q, float fs)
    {
        float A = std::pow(10.0f, db / 40.0f);
        float w = kTwoPi * std::min(hz, fs * 0.45f) / fs;
        float alpha = std::sin(w) / (2.0f * q), c = std::cos(w);
        float a0 = 1 + alpha / A;
        b0 = (1 + alpha * A) / a0; b1 = -2 * c / a0; b2 = (1 - alpha * A) / a0;
        a1 = -2 * c / a0; a2 = (1 - alpha / A) / a0;
    }
    // RBJ high shelf, slope 1, corner at hz.
    void SetShelf(float hz, float db, float fs)
    {
        float A = std::pow(10.0f, db / 40.0f), sA = std::sqrt(A);
        float w = kTwoPi * std::min(hz, fs * 0.45f) / fs;
        float alpha = std::sin(w) * 0.7071f, c = std::cos(w);
        float a0 = (A + 1) - (A - 1) * c + 2 * sA * alpha;
        b0 = A * ((A + 1) + (A - 1) * c + 2 * sA * alpha) / a0;
        b1 = -2 * A * ((A - 1) + (A + 1) * c) / a0;
        b2 = A * ((A + 1) + (A - 1) * c - 2 * sA * alpha) / a0;
        a1 = 2 * ((A - 1) - (A + 1) * c) / a0;
        a2 = ((A + 1) - (A - 1) * c - 2 * sA * alpha) / a0;
    }
    // RBJ low shelf, slope 1, corner at hz: db at DC, half of it (in dB) at the corner.
    void SetLowShelf(float hz, float db, float fs)
    {
        float A = std::pow(10.0f, db / 40.0f), sA = std::sqrt(A);
        float w = kTwoPi * std::min(hz, fs * 0.45f) / fs;
        float alpha = std::sin(w) * 0.7071f, c = std::cos(w);
        float a0 = (A + 1) + (A - 1) * c + 2 * sA * alpha;
        b0 = A * ((A + 1) - (A - 1) * c + 2 * sA * alpha) / a0;
        b1 = 2 * A * ((A - 1) - (A + 1) * c) / a0;
        b2 = A * ((A + 1) - (A - 1) * c - 2 * sA * alpha) / a0;
        a1 = -2 * ((A - 1) + (A + 1) * c) / a0;
        a2 = ((A + 1) + (A - 1) * c - 2 * sA * alpha) / a0;
    }
    float Run(float x)
    {
        float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
    void Reset() { z1 = z2 = 0; }
    // Magnitude in dB at hz.
    float Db(float hz, float fs) const
    {
        double w = 2.0 * 3.14159265358979 * hz / fs, c1 = std::cos(w), s1 = std::sin(w), c2 = std::cos(2 * w), s2 = std::sin(2 * w);
        double nr = b0 + b1 * c1 + b2 * c2, ni = -(b1 * s1 + b2 * s2);
        double dr = 1 + a1 * c1 + a2 * c2, di = -(a1 * s1 + a2 * s2);
        return (float)(10.0 * std::log10((nr * nr + ni * ni) / (dr * dr + di * di)));
    }
};

// Loudness compensation (ISO 226:2003 equal-loudness contours). The synth's full scale stands for a real sound
// pressure level (fullScaleDb outside, cabinFullScaleDb in the car): played back quieter, the ear loses the low
// end faster than the mids, so the balance it hears is not the car's. Turned down by D dB, a component at f keeps
// its loudness distance to 1 kHz if it gets [L(f, P + D) - L(f, P)] - D more, L(f, P) the SPL of the P-phon
// contour; P = tuned full scale + kRefDbfs, where an engine's strong bands sit. Three RBJ low shelves (600, 200,
// 70 Hz) are fitted to that by least squares in dB at the table's 40 Hz - 1 kHz (within 0.7 dB for D down to -50);
// below 40 Hz the boost stays flat. Nothing above 1 kHz: the contours there move under +-2 dB.
struct Loudness {
    static constexpr int kN = 8, kShelves = 3;
    static constexpr float kRefDbfs = -40.0f;   // where the engine's strong bands sit re full scale (BMW in-car: -42)
    static constexpr float kMaxBoost = 15.0f;
    static constexpr float kMinPhon = 20.0f;    // quieter than this the contours run off the table
    // ISO 226:2003 table 1 at 40, 63, 100, 160, 250, 400, 630, 1000 Hz.
    static constexpr float kF[kN] = {40, 63, 100, 160, 250, 400, 630, 1000};
    static constexpr float kAf[kN] = {0.455f, 0.409f, 0.367f, 0.330f, 0.301f, 0.276f, 0.259f, 0.250f};
    static constexpr float kLu[kN] = {-19.1f, -13.0f, -8.1f, -4.5f, -2.0f, -0.4f, 0.3f, 0.0f};
    static constexpr float kTf[kN] = {51.1f, 37.5f, 26.5f, 17.9f, 11.4f, 6.2f, 3.0f, 2.4f};
    static constexpr float kCorner[kShelves] = {600, 200, 70};

    // SPL (dB) of the ln-phon contour at table frequency i.
    static float ContourSpl(int i, float ln)
    {
        double af = std::pow(0.4 * std::pow(10.0, (kTf[i] + kLu[i]) / 10.0 - 9.0), (double)kAf[i]);
        double a = 4.47e-3 * (std::pow(10.0, 0.025 * ln) - 1.15) + af;
        return (float)(10.0 / kAf[i] * std::log10(a) - kLu[i] + 94.0);
    }
    // Boost (dB) at table frequency i that keeps the balance of a mix tuned at tunedDb full scale, played d dB
    // quieter (d <= 0).
    static float Target(int i, float tunedDb, float d)
    {
        float p = tunedDb + kRefDbfs, lo = std::max(p + d, kMinPhon);
        if (lo >= p) return 0;
        float g = (ContourSpl(i, lo) - ContourSpl(i, p)) - (ContourSpl(kN - 1, lo) - ContourSpl(kN - 1, p));
        return std::min(std::max(g, 0.0f), kMaxBoost);
    }

    void Set(float sampleRate)
    {
        fs = sampleRate;
        // Per-dB response of each shelf at the table frequencies: the fit's (nearly linear) model.
        for (int s = 0; s < kShelves; ++s) {
            Peaking p;
            p.SetLowShelf(kCorner[s], 1.0f, fs);
            for (int i = 0; i < kN; ++i) unit[i][s] = p.Db(kF[i], fs);
        }
        cur = 0; on = false; first = true; fitted = 1e9f;
        for (int s = 0; s < kShelves; ++s) {
            gain[s] = 0;
            for (Peaking& p : sh[s]) { p.SetLowShelf(kCorner[s], 0, fs); p.Reset(); }
        }
    }
    // tunedDb: the SPL full scale stands for; playDb: the SPL full scale plays at here (volume included), <= 0 off.
    // Smoothed over ~50 ms of calls of n samples, so the volume slider doesn't click.
    void Update(float tunedDb, float playDb, int n)
    {
        float want = playDb > 0 ? std::min(playDb - tunedDb, 0.0f) : 0.0f;
        if (playDb <= 0 && cur == 0) { Bypass(); return; }
        if (first) { cur = want; first = false; }
        else cur += (want - cur) * (1.0f - std::exp(-(float)n / (0.05f * fs)));
        if (playDb <= 0 && cur > -0.05f) cur = 0;
        if (std::fabs(cur - fitted) < 0.05f && std::fabs(tunedDb - fittedTuned) < 0.05f) return;
        Fit(tunedDb, cur);
    }
    void Fit(float tunedDb, float d)
    {
        fitted = d; fittedTuned = tunedDb;
        float t[kN];
        for (int i = 0; i < kN; ++i) t[i] = Target(i, tunedDb, d);
        float g[kShelves] = {0, 0, 0};
        for (int it = 0; it < 4; ++it) {   // least squares on the residual, from the linear model; then the real response
            float e[kN];
            for (int i = 0; i < kN; ++i) {
                float r = 0;
                if (it > 0) {
                    for (int s = 0; s < kShelves; ++s) { Peaking p; p.SetLowShelf(kCorner[s], g[s], fs); r += p.Db(kF[i], fs); }
                }
                e[i] = t[i] - r;
            }
            float dg[kShelves];
            Solve(e, dg);
            for (int s = 0; s < kShelves; ++s) g[s] = std::min(std::max(g[s] + dg[s], 0.0f), kMaxBoost);
        }
        bool any = false;
        for (int s = 0; s < kShelves; ++s) {
            gain[s] = g[s];
            any |= g[s] > 0.01f;
            for (Peaking& p : sh[s]) {   // new coefficients, the state kept: no click
                float z1 = p.z1, z2 = p.z2;
                p.SetLowShelf(kCorner[s], g[s], fs);
                p.z1 = z1; p.z2 = z2;
            }
        }
        if (!any) Bypass();
        else on = true;
    }
    // Normal equations of the 3-parameter least squares, unit[][] the design matrix.
    void Solve(const float* e, float* x) const
    {
        double m[kShelves][kShelves + 1] = {};
        for (int a = 0; a < kShelves; ++a) {
            for (int b = 0; b < kShelves; ++b)
                for (int i = 0; i < kN; ++i) m[a][b] += (double)unit[i][a] * unit[i][b];
            for (int i = 0; i < kN; ++i) m[a][kShelves] += (double)unit[i][a] * e[i];
        }
        for (int c = 0; c < kShelves; ++c) {
            int piv = c;
            for (int r = c + 1; r < kShelves; ++r) if (std::fabs(m[r][c]) > std::fabs(m[piv][c])) piv = r;
            for (int k = 0; k <= kShelves; ++k) std::swap(m[c][k], m[piv][k]);
            for (int r = 0; r < kShelves; ++r) {
                if (r == c) continue;
                double f = m[r][c] / m[c][c];
                for (int k = c; k <= kShelves; ++k) m[r][k] -= f * m[c][k];
            }
        }
        for (int c = 0; c < kShelves; ++c) x[c] = (float)(m[c][kShelves] / m[c][c]);
    }
    void Bypass()
    {
        if (!on) return;
        on = false;
        for (int s = 0; s < kShelves; ++s) { gain[s] = 0; for (Peaking& p : sh[s]) { p.SetLowShelf(kCorner[s], 0, fs); p.Reset(); } }
    }
    void Run(float& l, float& r)
    {
        if (!on) return;
        for (int s = 0; s < kShelves; ++s) { l = sh[s][0].Run(l); r = sh[s][1].Run(r); }
    }
    // Response of the fitted cascade at hz, dB (tests, status).
    float Db(float hz) const
    {
        float r = 0;
        for (int s = 0; s < kShelves; ++s) { Peaking p; p.SetLowShelf(kCorner[s], gain[s], fs); r += p.Db(hz, fs); }
        return r;
    }

    float fs = 48000, cur = 0, fitted = 1e9f, fittedTuned = 0;
    float gain[kShelves] = {0, 0, 0};
    float unit[kN][kShelves] = {};
    bool on = false, first = true;
    Peaking sh[kShelves][2];
};

// Broadcast / trackside camera automatic gain control (AGC). Real rally footage is recorded through camera or broadcast
// microphone pre-amps that ride the gain up while a car approaches or recedes at 40-180 m and pull back smoothly on the
// close pass. Detector high-passes at 220 Hz so sub-bass rumble does not duck the audible engine note; fast attack keeps
// passes clean, slow release preserves firing pulse crest and anti-lag bangs, and OnCut() adapts quickly to a new shot.
struct CameraAgc {
    static constexpr float kTargetDb = -17.5f;   // mid/high RMS target (~-16 dBFS broadband, matching real footage & onboard)
    static constexpr float kSlope = 0.48f;       // ~1.9:1 compression ratio in dB (preserves natural pass-by crescendo)
    static constexpr float kMaxBoostDb = 15.0f;  // cap on distant makeup gain
    static constexpr float kMaxCutDb = -4.0f;    // gentle ceiling trim on very close passes
    static constexpr float kGateFullDb = -74.0f; // full makeup above this detector level (cars at 60-160 m sit around -55..-70 dBFS)
    static constexpr float kGateFloorDb = -90.0f;// relax toward resting gain in true silence so idle floor isn't pumped

    HighPass hpL, hpR;
    float fs = 48000;
    float rms = 1e-4f, g = 1.0f;
    float aRms = 0, aCut = 0, aAtt = 0, aRel = 0;
    int cutLeft = 0;
    bool primed = false;

    void Set(float sampleRate)
    {
        fs = sampleRate;
        hpL.Set(220.0f, fs);
        hpR.Set(220.0f, fs);
        aRms = Smoothing(0.120f, fs);  // unbiased true mean-square window (crest-factor invariant)
        aCut = Smoothing(0.025f, fs);  // fast RMS re-acquisition right after a camera cut
        aAtt = Smoothing(0.035f, fs);  // fast gain pull-back as a car approaches the mic
        aRel = Smoothing(0.550f, fs);  // slow gain ride-up as a car recedes (preserves bangs & transients)
        rms = 1e-4f;
        g = 1.0f;
        cutLeft = 0;
        primed = false;
    }

    void OnCut() { cutLeft = (int)(0.080f * fs); }

    void Run(float& l, float& r, float amount)
    {
        float yl = hpL.Run(l), yr = hpR.Run(r);
        float p = 0.5f * (yl * yl + yr * yr);
        if (!std::isfinite(p)) p = 0.0f;
        if (amount <= 1e-4f) {
            if (cutLeft > 0) --cutLeft;
            rms += (p - rms) * aRms;
            g += (1.0f - g) * aAtt;
            l *= g;
            r *= g;
            return;
        }
        if (!primed && p > 1e-10f) { rms = p; primed = true; cutLeft = (int)(0.080f * fs); }
        rms += (p - rms) * (cutLeft > 0 ? aCut : aRms);

        float lvlDb = 10.0f * std::log10(std::max(rms, 1e-16f));
        float wantDb = std::clamp(kSlope * (kTargetDb - lvlDb), kMaxCutDb, kMaxBoostDb);
        if (lvlDb < kGateFullDb) {
            float t = std::clamp((lvlDb - kGateFloorDb) / (kGateFullDb - kGateFloorDb), 0.0f, 1.0f);
            float gate = t * t * (3.0f - 2.0f * t);
            wantDb = 3.0f + gate * (wantDb - 3.0f);
        }
        float targetG = std::pow(10.0f, (amount * wantDb) / 20.0f);
        float ag = targetG < g ? aAtt : (cutLeft > 0 ? aCut : aRel);
        if (cutLeft > 0) --cutLeft;
        g += (targetG - g) * ag;
        l *= g;
        r *= g;
    }
};

// Fixed integer delay; read Out() before Push() each sample.
struct Delay {
    std::vector<float> b{0.0f};
    int w = 0;
    void Init(int n) { b.assign(std::max(n, 1), 0.0f); w = 0; }
    float Out() const { return b[w]; }
    void Push(float x) { b[w] = x; if (++w == (int)b.size()) w = 0; }
};

// Delay whose length follows the gas temperature. Read Out() before Push() each sample; d is the delay in
// samples. Linear interpolation or 4-tap Lagrange: linear interpolation is a low-pass whose depth
// depends on the fraction, so it would change the pipe damping every time the gas temperature retunes it.
// Nonlinear lines get their delay per sample from Mod() around the base set by Set().
struct VarDelay {
    std::vector<float> b{0.0f, 0.0f, 0.0f};
    int w = 0;
    float d = 1, base = 1, longest = -1;   // longest: the most Clamp lets through
    bool lagrange = false, nl = false;
    void Init(int maxSamples, float delay, bool lag = false, bool nonlinear = false)
    {
        lagrange = lag; nl = nonlinear;
        b.assign(std::max(maxSamples, 1) + 6, 0.0f); w = 0;
        longest = (float)b.size() - 4.0f;
        base = d = Clamp(delay);
    }
    float Clamp(float delay) const { return std::min(std::max(delay, lagrange ? 2.0f : 1.0f), longest); }
    void Set(float delay) { base = Clamp(delay); if (!nl) d = base; }
    // The read point may not move by a whole sample per sample: that would reverse time (wave fold-over).
    void Mod(float delay) { d = Clamp(std::min(std::max(delay, d - 0.9f), d + 0.9f)); }
    float At(int delay) const { int a = w - delay; if (a < 0) a += (int)b.size(); return b[a]; }
    float Out() const { return Tap(d); }
    // Read at any delay (clamped like d), e.g. several taps into one line.
    __forceinline float Tap(float delay) const
    {
        float dd = Clamp(delay);
        int i = (int)dd;
        float fr = dd - i;
        if (!lagrange) return At(i) * (1.0f - fr) + At(i + 1) * fr;
        float t = fr + 1.0f;   // nodes at delays i-1 .. i+2
        const float far2 = (t - 2) * (t - 3), near2 = t * (t - 1);
        float h0 = (1 - t) * far2 * (1.0f / 6), h1 = t * far2 * 0.5f;
        float h2 = near2 * (3 - t) * 0.5f, h3 = near2 * (t - 2) * (1.0f / 6);
        const int n = (int)b.size();
        int a = w - i - 2;   // the oldest of the four
        if (a < 0) a += n;
        if (a + 3 < n) {     // side by side in the ring, as nearly always
            const float* s = b.data() + a;
            return h0 * s[3] + h1 * s[2] + h2 * s[1] + h3 * s[0];
        }
        return h0 * At(i - 1) + h1 * At(i) + h2 * At(i + 1) + h3 * At(i + 2);
    }
    // Four Lagrange lines read at once, each at its own delay.
    static __forceinline __m128 Tap4(const VarDelay& l0, const VarDelay& l1, const VarDelay& l2, const VarDelay& l3, __m128 delay)
    {
        const __m128 most = _mm_setr_ps(l0.longest, l1.longest, l2.longest, l3.longest);
        const __m128 d = _mm_min_ps(_mm_max_ps(delay, _mm_set1_ps(2)), most);
        const __m128i whole = _mm_cvttps_epi32(d);
        float wrapped[4][4];
        __m128 s3 = _mm_loadu_ps(l0.Four(_mm_cvtsi128_si32(whole), wrapped[0]));   // the oldest first; turned into lanes below
        __m128 s2 = _mm_loadu_ps(l1.Four(_mm_cvtsi128_si32(_mm_shuffle_epi32(whole, 1)), wrapped[1]));
        __m128 s1 = _mm_loadu_ps(l2.Four(_mm_cvtsi128_si32(_mm_shuffle_epi32(whole, 2)), wrapped[2]));
        __m128 s0 = _mm_loadu_ps(l3.Four(_mm_cvtsi128_si32(_mm_shuffle_epi32(whole, 3)), wrapped[3]));
        _MM_TRANSPOSE4_PS(s3, s2, s1, s0);
        const __m128 one = _mm_set1_ps(1), two = _mm_set1_ps(2), half = _mm_set1_ps(0.5f), sixth = _mm_set1_ps(1.0f / 6);
        const __m128 fr = _mm_sub_ps(d, _mm_cvtepi32_ps(whole)), t = _mm_add_ps(fr, one);   // Tap's weights
        const __m128 over = _mm_sub_ps(two, t), past = _mm_sub_ps(_mm_set1_ps(3), t), far2 = _mm_mul_ps(over, past), near2 = _mm_mul_ps(t, fr);
        const __m128 a = _mm_sub_ps(_mm_mul_ps(_mm_mul_ps(t, far2), _mm_mul_ps(half, s1)), _mm_mul_ps(_mm_mul_ps(fr, far2), _mm_mul_ps(sixth, s0)));
        const __m128 b = _mm_sub_ps(_mm_mul_ps(_mm_mul_ps(near2, past), _mm_mul_ps(half, s2)), _mm_mul_ps(_mm_mul_ps(near2, over), _mm_mul_ps(sixth, s3)));
        return _mm_add_ps(a, b);
    }
    // The four samples round delay i, the oldest first; copied out where the ring's end parts them.
    __forceinline const float* Four(int i, float* apart) const
    {
        const int n = (int)b.size();
        int a = w - i - 2;
        if (a < 0) a += n;
        if (a + 3 < n) return b.data() + a;
        for (int k = 0; k < 4; ++k) apart[k] = b[a + k < n ? a + k : a + k - n];
        return apart;
    }
    void Push(float x) { b[w] = x; if (++w == (int)b.size()) w = 0; }
};

// First-order high shelf, bilinear with the corner prewarped: gain 1 at DC, g at Nyquist.
struct Shelf1 {
    float b0 = 1, b1 = 0, a1 = 0, z = 0, u = 1, g = 1;
    void Set(float fc, float gain, float fs)
    {
        g = gain;
        u = 1.0f / std::tan(kPi * std::min(fc, 0.45f * fs) / fs);
        float a0 = 1.0f + u;
        b0 = (1.0f + g * u) / a0; b1 = (1.0f - g * u) / a0; a1 = (1.0f - u) / a0;
    }
    float Run(float x) { float y = b0 * x + z; z = b1 * x - a1 * y; return y; }
    // ln |H| at f (exact for the bilinear design: the analog shelf at the warped frequency).
    float LogMag(float f, float fs) const
    {
        float w = std::tan(kPi * std::min(f, 0.49f * fs) / fs) * u;
        return 0.5f * std::log((1.0f + g * g * w * w) / (1.0f + w * w));
    }
    // Phase delay in samples at a low frequency f (~ the group delay there).
    float DelayAt(float f, float fs) const
    {
        float w = kTwoPi * f / fs;
        float nr = b0 + b1 * std::cos(w), ni = -b1 * std::sin(w);
        float dr = 1.0f + a1 * std::cos(w), di = -a1 * std::sin(w);
        return -(std::atan2(ni, nr) - std::atan2(di, dr)) / w;
    }
};

// Viscothermal wall loss of one pass through a pipe: e^(-(1 + j) alpha L), alpha = 4.2e-5 sqrt(f) / r Np/m in
// hot exhaust gas, times a factor for roughness, bends and joints. Four first-order shelves are fitted to the
// magnitude (least squares in ln |H| over 25 Hz - 12 kHz): 1 at DC, then the sqrt(f) rise. The viscothermal
// boundary layer also slows the wave by as much as it damps it (a phase lag of alpha L: a pipe resonates ~0.5%
// lower than its length says). The shelves are minimum phase, so they lag by more: a near-constant delay,
// which delay() reports in samples for the line to take off (fitted over 60 Hz - 3 kHz, where the pipe
// resonances that matter sit, so that what is left is the viscothermal lag), plus the dispersion that any
// causal loss rising with sqrt(f) must have (Kramers-Kronig): the extra loss of the scale factor (turbulent
// boundary layer, bends, joints) lowers the strongly damped resonances a little more.
struct WallLoss {
    static constexpr int kS = 4;
    Shelf1 s[kS];
    float delay = 0;
    void Set(float len, float radius, float scale, float fs)
    {
        float k = scale * 4.2e-5f / std::max(radius, 0.005f) * len;   // alpha L / sqrt(f)
        constexpr int kN = 30;
        float target[kN], tf[kN];   // tf: the bilinear-warped frequency tan(pi f / fs)
        for (int i = 0; i < kN; ++i) {
            float f = 25.0f * std::pow(480.0f, i / (kN - 1.0f));   // 25 Hz .. 12 kHz
            target[i] = -k * std::sqrt(f);
            tf[i] = std::tan(kPi * f / fs);
        }
        // Parameters: corner (ln Hz) and depth (Np) of each shelf. Coordinate search with shrinking steps.
        float total = k * std::sqrt(12000.0f);
        float x[2 * kS], step[2 * kS];   // corners from 30 Hz to 10 kHz, equal depths to start
        for (int j = 0; j < kS; ++j) {
            x[2 * j] = std::log(30.0f) + j * std::log(10000.0f / 30.0f) / (kS - 1);
            x[2 * j + 1] = total / kS;
            step[2 * j] = 0.7f; step[2 * j + 1] = 0.1f * total;
        }
        auto build = [&](const float* q, Shelf1* out) {
            for (int j = 0; j < kS; ++j) out[j].Set(std::exp(q[2 * j]), std::exp(-std::max(q[2 * j + 1], 0.0f)), fs);
        };
        auto cost = [&](const float* q) {
            float u[kS], g2[kS];
            for (int j = 0; j < kS; ++j) {
                u[j] = 1.0f / std::tan(kPi * std::min(std::exp(q[2 * j]), 0.45f * fs) / fs);
                float g = std::exp(-std::max(q[2 * j + 1], 0.0f));
                g2[j] = g * g;
            }
            float e = 0;
            for (int i = 0; i < kN; ++i) {
                float d = -target[i];
                for (int j = 0; j < kS; ++j) {
                    float w2 = tf[i] * u[j] * tf[i] * u[j];
                    d += 0.5f * std::log((1.0f + g2[j] * w2) / (1.0f + w2));
                }
                e += d * d;
            }
            return e;
        };
        float best = cost(x);
        const float lo = std::log(5.0f), hi = std::log(0.4f * fs);
        for (int it = 0; it < 300 && total > 1e-6f; ++it) {
            bool moved = false;
            for (int j = 0; j < 2 * kS; ++j) {
                for (float sgn : {1.0f, -1.0f}) {
                    float y[2 * kS];
                    std::copy(x, x + 2 * kS, y);
                    y[j] += sgn * step[j];
                    if (j % 2 == 0) y[j] = std::min(std::max(y[j], lo), hi);
                    float c = cost(y);
                    if (c < best) { best = c; std::copy(y, y + 2 * kS, x); moved = true; break; }
                }
            }
            if (!moved) for (float& st : step) st *= 0.5f;
        }
        build(x, s);
        // Delay that leaves the viscothermal phase lag k1 sqrt(f): least squares over 60 Hz - 3 kHz.
        float k1 = k * std::min(scale, 1.0f) / std::max(scale, 1e-6f);
        double num = 0, den = 0;
        for (int i = 0; i < 16; ++i) {
            float fi = 60.0f * std::pow(50.0f, i / 15.0f), w = kTwoPi * fi / fs;
            float lag = 0;
            for (const Shelf1& sh : s) lag += sh.DelayAt(fi, fs) * w;
            num += w * (lag - k1 * std::sqrt(fi));
            den += (double)w * w;
        }
        delay = (float)(num / den);
    }
    float Run(float x) { for (Shelf1& sh : s) x = sh.Run(x); return x; }
};

// Absorptive silencer pass (perforated pipe in wool): little loss below ~300 Hz, hiDb above.
struct Absorber {
    LowPass lp;
    float lo = 1, hi = 1;
    void Set(float hiDb, float fs) { lo = 0.95f; hi = std::pow(10.0f, -hiDb / 20.0f); lp.Set(300, fs); }
    float Run(float x) { return hi * x + (lo - hi) * lp.Run(x); }
};

// Open pipe end, unflanged (Levine & Schwinger), as the causal Pade fit of Silva et al. 2009 (JSV, arXiv
// 0811.3625, eq. 16): R(s) = -(1 + n1 s tau) / (1 + d1 s tau + d2 (s tau)^2), tau = a / c, n1 = 0.167,
// d1 = 1.393, d2 = 0.457. |R| -> 1 - (ka)^2 / 2 at low frequency (0.98 at ka = 0.2, 0.68 at ka = 1, 0.36 at
// ka = 2; within 8% of Levine-Schwinger up to ka = 2), and its phase is the end correction: a DC group delay
// of (d1 - n1) tau = 2 * 0.6133 a / c. So the pipe length must not get the end correction as well.
// Bilinear transform without prewarping, which keeps the low-frequency delay (the pipe tuning) exact.
struct TailRadiation {
    float b0 = -1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void Set(float radius, float c, float fs)
    {
        const float n1 = 0.167f, d1 = 1.393f, d2 = 0.457f;
        float x = 2.0f * fs * std::max(radius, 0.005f) / c;   // K tau, K = 2 fs
        float a0 = 1.0f + d1 * x + d2 * x * x;
        b0 = -(1.0f + n1 * x) / a0; b1 = -2.0f / a0; b2 = -(1.0f - n1 * x) / a0;
        a1 = (2.0f - 2.0f * d2 * x * x) / a0; a2 = (1.0f - d1 * x + d2 * x * x) / a0;
    }
    float Run(float x)
    {
        float y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return y;
    }
};

// Throttle plate between two ducts of equal area: a series flow resistance R for the waves, k = 2Z / (2Z + R).
// 1 = wide open (transparent), towards 0 = shut (both sides reflect, R = +1). The mean flow is not throttled
// here: the manifold pressure already carries the throttle's mean pressure drop, so below ~3 Hz it passes.
// Passive for any k in 0..1.
struct Throttle {
    LowPass ml, mr;
    float k = 1;
    void Set(float fs) { ml.Set(3, fs); mr.Set(3, fs); }
    void Run(float aL, float aR, float& bL, float& bR)
    {
        float dL = ml.Run(aL), dR = mr.Run(aR);
        float xl = aL - dL, xr = aR - dR;
        bL = dR + (1.0f - k) * xl + k * xr;
        bR = dL + k * xl + (1.0f - k) * xr;
    }
};

// Finite-amplitude travel time of a wave pair in a pipe. A characteristic runs at u + c, with u the local gas
// velocity and c the local sound speed, both set by the two waves there: a forward wave moves at
// c0 + (gamma+1)/2 u+ + (3-gamma)/2 u-. So a wave speeds up with its own pressure (steepening) and is carried
// or held back by the opposite one; the mean flow, which the waves only carry crudely through the turbine and
// the open end, is set explicitly as the Mach number of each pipe (base delay L / (c (1 +- M))). The waves'
// own mean is taken out here so it is not counted twice. nlK = (gamma+1)/2 / (gamma p0) per pascal.
constexpr float kCross = (3.0f - 1.32f) / (1.32f + 1.0f);
struct NlPair {
    LowPass mf, mb;   // ~3 Hz: the mean of each direction's wave
    void Set(float fs) { mf.Set(3, fs); mb.Set(3, fs); }
    // af: forward wave leaving the line at its far end, bf: backward wave entering there; bb: backward wave
    // leaving at the near end, fb: forward wave entering there. Modulates both lines around their base.
    void Mod(VarDelay& fwd, VarDelay& bwd, float nlK, float af, float bf, float bb, float fb)
    {
        float maf = mf.Run(af), mbb = mb.Run(bb);
        float xf = (af - maf) - kCross * (bf - mbb);
        float xb = (bb - mbb) - kCross * (fb - maf);
        fwd.Mod(fwd.base * (1.0f - nlK * std::min(std::max(xf, -3e4f), 3e4f)));
        bwd.Mod(bwd.base * (1.0f - nlK * std::min(std::max(xb, -3e4f), 3e4f)));
    }
};

}
}
