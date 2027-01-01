// Look-ahead peak limiter for the engine's output: the anti-lag bangs are 6-9 dB over the engine's own pulses,
// as real ones are, and would hard-clip. The signal is delayed by L - 1 samples; the gain is the moving average
// over L samples of the running minimum over L samples of ceiling / |x|, which is at most ceiling / |x| when that
// sample comes out, so no sample exceeds the ceiling (Giannoulis et al. 2012, look-ahead with a box-smoothed
// minimum). The gain comes back with a slower release, so dense bangs don't modulate the engine under them.
// Stereo-linked: one gain from the louder channel, so the image does not shift when one side peaks.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace syn {

class Limiter {
public:
    void Set(float fs, float lookaheadMs = 1.5f, float releaseMs = 80.0f, float ceiling = 0.966f)   // -0.3 dBFS
    {
        n_ = std::max(2, (int)std::lround(lookaheadMs * 1e-3f * fs));
        x_.assign(n_, 0.0f); y_.assign(n_, 0.0f); r_.assign(n_, 1.0f); m_.assign(n_, 1.0f);
        sum_ = (double)n_; min_ = 1.0f;
        i_ = 0; g_ = 1.0f;
        ceil_ = ceiling;
        rel_ = 1.0f - std::exp(-1.0f / (releaseMs * 1e-3f * fs));
    }
    int Delay() const { return n_ - 1; }
    float Gain() const { return g_; }

    float Run(float x) { float r = x; Run(x, r); return x; }
    void Run(float& l, float& r)
    {
        if (!std::isfinite(l)) l = 0;
        if (!std::isfinite(r)) r = 0;
        float a = std::max(std::fabs(l), std::fabs(r));
        const float gone = r_[i_], now = a > ceil_ ? ceil_ / a : 1.0f;
        r_[i_] = now;
        if (now <= min_) min_ = now;                                             // minimum over the last L samples:
        else if (gone <= min_) min_ = *std::min_element(r_.begin(), r_.end());   // looked for only when the last one leaves
        const float m = min_;
        sum_ += m - m_[i_];
        m_[i_] = m;
        float s = (float)(sum_ / n_);
        g_ = s < g_ ? s : g_ + (s - g_) * rel_;
        x_[i_] = l; y_[i_] = r;
        i_ = (i_ + 1) % n_;
        l = x_[i_] * g_;   // the oldest samples in the ring: delayed by L - 1
        r = y_[i_] * g_;
    }

private:
    int n_ = 2, i_ = 0;
    std::vector<float> x_, y_, r_, m_;
    double sum_ = 2;
    float min_ = 1, g_ = 1, ceil_ = 0.966f, rel_ = 0.001f;
};

}
