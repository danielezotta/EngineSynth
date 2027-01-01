// Voicing: an engine-order remix fitted to recordings, on top of the physical sound.
//
// The physics gets the response right (rpm, load, shifts, bangs, the cameras) but not each car's balance of engine
// orders: the fits levelled off at ~4 dB per order. The voicing takes the rest from the recordings. Each order is
// pulled out of the signal by heterodyning it down with the crank angle the engine itself integrates (so it is locked
// to the firing, through any rpm change), low-passed, and added back scaled by the table's gain for that order at the
// engine's rpm and load. What lies between the orders (flow noise, bangs, the road) passes unchanged.
//
// Preset sections (raw lines; none = no voicing, the output is the physical one sample for sample):
//   [voicing.exhaust]   on the exhaust's radiated pulse, before its paths (fitted on roadside recordings; every
//                       camera hears it, with its Doppler)
//   [voicing.cabin]     on the cabin receiver's output (fitted on onboards, with the exhaust's table already in)
//     orders = 0.5 1 1.5 ... 12           the orders the rows give, multiples of 0.5, ascending
//     on 3250 = <dB per order>            throttle on, at this rpm (rows in any order; linear between, held past the ends)
//     off 3250 = <dB per order>           overrun (optional: the on rows are used when there are none)
// Load: throttle 0.05 and under is overrun, 0.5 and over is on, linear between.
#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

namespace syn {

struct VoiceTable {
    std::vector<float> orders;
    std::vector<int> harm;                       // 2 x order: the multiple of the half-order angle
    std::vector<float> rpmOn, rpmOff;            // ascending
    std::vector<std::vector<float>> on, off;     // per row, dB per order
    static constexpr float kMaxDb = 24.0f;

    bool Empty() const { return orders.empty() || on.empty(); }

    // Parses a section's raw lines (comments already stripped). False with err naming the line.
    bool Parse(const std::vector<std::string>& lines, std::string& err)
    {
        orders.clear(); harm.clear(); rpmOn.clear(); rpmOff.clear(); on.clear(); off.clear();
        if (lines.empty()) return true;
        struct Row { bool on; float rpm; std::vector<float> db; std::string line; };
        std::vector<Row> rows;
        for (const std::string& l : lines) {
            const size_t eq = l.find('=');
            if (eq == std::string::npos) { err = "'" + l + "' has no '='"; return false; }
            std::istringstream key(l.substr(0, eq)), val(l.substr(eq + 1));
            std::string k;
            key >> k;
            for (char& c : k) c = (char)std::tolower((unsigned char)c);
            std::vector<float> v;
            std::string tok;
            while (val >> tok) {
                char* end = nullptr;
                const float x = std::strtof(tok.c_str(), &end);
                if (end == tok.c_str() || *end || !std::isfinite(x)) { err = "'" + l + "': '" + tok + "' is not a finite number"; return false; }
                v.push_back(x);
            }
            if (k == "orders") {
                if (!orders.empty()) { err = "'orders' given twice"; return false; }
                for (size_t i = 0; i < v.size(); ++i) {
                    const float h2 = 2.0f * v[i];
                    if (v[i] <= 0 || v[i] > 32 || std::fabs(h2 - std::round(h2)) > 1e-3f || (i && v[i] <= v[i - 1])) {
                        err = "'" + l + "': orders must be multiples of 0.5 in (0, 32], ascending";
                        return false;
                    }
                    orders.push_back(v[i]);
                    harm.push_back((int)std::lround(h2));
                }
                if (orders.empty()) { err = "'orders' is empty"; return false; }
            } else if (k == "on" || k == "off") {
                float rpm = 0;
                if (!(key >> rpm) || !(rpm > 0) || !std::isfinite(rpm)) { err = "'" + l + "': want '" + k + " <rpm> = <dB per order>'"; return false; }
                for (float& x : v) x = std::min(std::max(x, -kMaxDb), kMaxDb);
                rows.push_back({k == "on", rpm, v, l});
            } else {
                err = "unknown line '" + l + "'";
                return false;
            }
        }
        if (orders.empty()) { err = "no 'orders' line"; return false; }
        for (const Row& r : rows)
            if (r.db.size() != orders.size()) {
                err = "'" + r.line + "': " + std::to_string(r.db.size()) + " values for " + std::to_string(orders.size()) + " orders";
                return false;
            }
        std::stable_sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) { return a.rpm < b.rpm; });
        for (const Row& r : rows) {
            std::vector<float>& rp = r.on ? rpmOn : rpmOff;
            if (!rp.empty() && rp.back() == r.rpm) { err = "'" + r.line + "': rpm given twice"; return false; }
            rp.push_back(r.rpm);
            (r.on ? on : off).push_back(r.db);
        }
        if (on.empty()) { err = "no 'on' rows"; return false; }
        return true;
    }

    // dB per order at this rpm from one set of rows (linear in rpm, held past the ends).
    static void At(const std::vector<float>& rp, const std::vector<std::vector<float>>& rows, float rpm, float* db, size_t n)
    {
        if (rpm <= rp.front()) { std::copy(rows.front().begin(), rows.front().end(), db); return; }
        if (rpm >= rp.back()) { std::copy(rows.back().begin(), rows.back().end(), db); return; }
        const size_t j = std::upper_bound(rp.begin(), rp.end(), rpm) - rp.begin();
        const float u = (rpm - rp[j - 1]) / (rp[j] - rp[j - 1]);
        for (size_t i = 0; i < n; ++i) db[i] = rows[j - 1][i] + u * (rows[j][i] - rows[j - 1][i]);
    }

    // Linear gain per order at this rpm and throttle.
    void Gains(float rpm, float throttle, float* g) const
    {
        const size_t n = orders.size();
        float a[64], b[64];
        At(rpmOn, on, rpm, a, n);
        const float w = std::min(std::max((throttle - 0.05f) / 0.45f, 0.0f), 1.0f);
        if (!off.empty() && w < 1.0f) {
            At(rpmOff, off, rpm, b, n);
            for (size_t i = 0; i < n; ++i) a[i] = b[i] + w * (a[i] - b[i]);
        }
        for (size_t i = 0; i < n; ++i) g[i] = std::pow(10.0f, a[i] / 20.0f);
    }
};

// One signal's order remix. Control() per control block, Run() per sample with the half-order angle's cosine and sine
// (theta = 2 pi x crank phase / 720 deg, so order h turns 2h times as fast).
class OrderRemix {
public:
    static constexpr int kMaxOrders = 64;

    void Init(const VoiceTable* t, float fs)
    {
        t_ = t; fs_ = fs;
        n_ = t ? (int)std::min<size_t>(t->orders.size(), kMaxOrders) : 0;
        for (int i = 0; i < n_; ++i) { st_[i] = Ch(); gNow_[i] = 0; gTarget_[i] = 0; }
        aGain_ = 1.0f - std::exp(-1.0f / (0.02f * fs));
        bw_ = 0; peak_ = 0; resets_ = 0;
    }
    bool On() const { return n_ > 0; }

    // Targets for the gains and the trackers' bandwidth (a fraction of the half-order spacing, so neighbours stay
    // apart: 0.15 x the revolution rate, -24 dB per octave beyond it). An engine under kStopRpm has no orders to remix:
    // the gains go to 0 dB there (a restart, a stall), and the trackers hold their last bandwidth.
    static constexpr float kStopRpm = 400.0f, kFullRpm = 600.0f;
    void Control(float rpm, float throttle)
    {
        if (!n_) return;
        float g[kMaxOrders];
        t_->Gains(std::max(rpm, kFullRpm), throttle, g);
        const float on = std::min(std::max((rpm - kStopRpm) / (kFullRpm - kStopRpm), 0.0f), 1.0f);
        for (int i = 0; i < n_; ++i) gTarget_[i] = on * (g[i] - 1.0f);
        const double bw = std::min(std::max(0.15 * std::max(rpm, kStopRpm) / 60.0, 1.0), 30.0);
        if (std::fabs(bw - bw_) > 0.01 * bw) {
            bw_ = bw;
            // Two Butterworth biquads (Q 0.541, 1.307): a 4th-order Butterworth low-pass at bw. In double: at a few Hz
            // and 48 kHz the poles sit within 1e-3 of z = 1, and float coefficients put them on or past it (the filter
            // ran away when the rpm fell to 0 on a stage restart).
            const double qs[2] = {0.54119610, 1.30656296};
            for (int s = 0; s < 2; ++s) {
                const double w0 = 2.0 * 3.14159265358979 * bw / fs_, cw = std::cos(w0), al = std::sin(w0) / (2.0 * qs[s]);
                const double a0 = 1.0 + al;
                c_[s].b0 = (1.0 - cw) * 0.5 / a0; c_[s].b1 = (1.0 - cw) / a0; c_[s].b2 = c_[s].b0;
                c_[s].a1 = -2.0 * cw / a0; c_[s].a2 = (1.0 - al) / a0;
            }
        }
    }

    // x plus the remix's correction, sum over orders of (gain - 1) x that order.
    float Run(float x, float cosT, float sinT)
    {
        if (!n_) return x;
        // The table is sorted by harmonic. Advance one phasor through it without a per-sample table.
        double pc = 1, ps = 0, corr = 0;
        int harmonic = 0;
        for (int i = 0; i < n_; ++i) {
            while (harmonic < t_->harm[i]) {
                const double next = pc * cosT - ps * sinT;
                ps = pc * sinT + ps * cosT;
                pc = next;
                ++harmonic;
            }
            Ch& s = st_[i];
            double re = x * pc, im = -x * ps;
            re = c_[1].Run(s.r[1], c_[0].Run(s.r[0], re));
            im = c_[1].Run(s.i[1], c_[0].Run(s.i[0], im));
            gNow_[i] += (gTarget_[i] - gNow_[i]) * aGain_;
            corr += gNow_[i] * 2.0 * (re * pc - im * ps);
        }
        // A guard: an order can't be larger than the signal it came from by much. Anything else (non-finite, a filter
        // that ran off) resets the trackers and plays the physical sound.
        const double lim = 64.0 * (std::fabs((double)x) + peak_) + 1e-3;
        peak_ = std::max(std::fabs((double)x), peak_ * kPeakFall);
        if (!std::isfinite(corr) || std::fabs(corr) > lim) {
            for (int i = 0; i < n_; ++i) st_[i] = Ch();
            ++resets_;
            return x;
        }
        return x + (float)corr;
    }
    unsigned Resets() const { return resets_; }

private:
    static constexpr double kPeakFall = 0.99995;   // the guard's peak follower, ~0.4 s at 48 kHz
    struct Coef {
        double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
        double Run(double* z, double x) const   // transposed direct form II
        {
            const double y = b0 * x + z[0];
            z[0] = b1 * x - a1 * y + z[1];
            z[1] = b2 * x - a2 * y;
            return y;
        }
    };
    struct Ch { double r[2][2] = {}, i[2][2] = {}; };
    const VoiceTable* t_ = nullptr;
    float fs_ = 48000, aGain_ = 0;
    double bw_ = 0, peak_ = 0;
    unsigned resets_ = 0;
    int n_ = 0;
    Coef c_[2];
    Ch st_[kMaxOrders];
    float gNow_[kMaxOrders] = {}, gTarget_[kMaxOrders] = {};
};

}
