#include "Turbo.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace syn {

namespace {
constexpr float kTRef = 288.15f, kPRef = 101325.0f;
constexpr float kCpAir = 1005.0f, kGammaAir = 1.4f;
constexpr float kCpExh = 1150.0f, kGammaExh = 1.33f;
constexpr float kWindageS = 3.0f;      // the shaft's energy decays over ~this long with no gas power (bearings, windage)
constexpr float kBypassArea = 3.0e-4f; // m^2: a ~20 mm blow-off valve, fully open
constexpr float kPi = 3.14159265f;

std::vector<float> Numbers(const std::string& row, bool& ok)
{
    std::string s = row;
    for (char& c : s) if (c == ',' || c == '\t') c = ' ';
    std::istringstream in(s);
    std::vector<float> v;
    std::string t;
    while (in >> t) {
        char* end = nullptr;
        float x = std::strtof(t.c_str(), &end);
        if (*end || !std::isfinite(x)) { ok = false; return v; }
        v.push_back(x);
    }
    return v;
}

float Interp(const std::vector<float>& xs, const std::vector<float>& ys, float x, bool& edge)
{
    if (x <= xs.front()) { if (x < xs.front()) edge = true; return ys.front(); }
    if (x >= xs.back()) { if (x > xs.back()) edge = true; return ys.back(); }
    size_t i = std::upper_bound(xs.begin(), xs.end(), x) - xs.begin();
    float t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[i - 1] + (ys[i] - ys[i - 1]) * t;
}

// Compressible orifice flow, air: kg/s through area a from p0 down to p (0 when p >= p0).
float Orifice(float a, float p0, float p, float t0)
{
    if (p >= p0) return 0;
    const float g = kGammaAir, crit = 0.528f;
    float pr = std::max(p / p0, crit);
    float phi = std::sqrt(std::max(0.0f, 2.0f * g / (g - 1.0f) * (std::pow(pr, 2.0f / g) - std::pow(pr, (g + 1.0f) / g))));
    return a * p0 / std::sqrt(287.0f * t0) * phi;
}
}

bool TurboMap::Parse(const std::vector<std::string>& rows, const char* what, std::string& err)
{
    lines.clear();
    int n = 0;
    for (const std::string& r : rows) {
        ++n;
        bool ok = true;
        std::vector<float> v = Numbers(r, ok);
        auto fail = [&](const std::string& why) {
            err = std::string(what) + " row " + std::to_string(n) + " '" + r + "': " + why;
            return false;
        };
        if (!ok || v.size() != 4) return fail("needs four finite numbers");
        const float spd = v[0], x = v[1], y = v[2], eff = v[3];
        if (!(spd > 0)) return fail("corrected speed must be positive");
        if (!(eff > 0 && eff <= 1)) return fail("efficiency must be in (0, 1]");
        if (!(x >= 0) || !(y >= 0)) return fail("negative flow or ratio");
        if (lines.empty() || spd != lines.back().n) {
            if (!lines.empty() && spd < lines.back().n) return fail("speed lines must come in increasing speed");
            if (!lines.empty() && lines.back().x.size() < 2) return fail("the speed line before has fewer than two points");
            lines.push_back(Line());
            lines.back().n = spd;
        }
        Line& l = lines.back();
        if (!l.x.empty() && !(x > l.x.back())) return fail("the lookup coordinate must increase strictly within a speed line");
        l.x.push_back(x); l.y.push_back(y); l.eff.push_back(eff);
    }
    if (lines.empty()) { err = std::string(what) + ": no rows"; return false; }
    if (lines.back().x.size() < 2) { err = std::string(what) + ": the last speed line has fewer than two points"; return false; }
    return true;
}

void TurboMap::At(float n, float x, float& y, float& eff, bool& edge) const
{
    auto line = [&](const Line& l, float& yy, float& ee) { yy = Interp(l.x, l.y, x, edge); ee = Interp(l.x, l.eff, x, edge); };
    if (n <= lines.front().n) {
        line(lines.front(), y, eff);
        if (zeroSpeedY >= 0 && n < lines.front().n) {   // spinning down below the map: the ratio falls with speed^2
            float t = std::max(n, 0.0f) / lines.front().n;
            y = zeroSpeedY + (y - zeroSpeedY) * t * t;
        } else if (n < lines.front().n) edge = true;
        return;
    }
    if (n >= lines.back().n) { if (n > lines.back().n) edge = true; line(lines.back(), y, eff); return; }
    size_t i = 1;
    while (i < lines.size() && lines[i].n < n) ++i;
    float y0, e0, y1, e1;
    line(lines[i - 1], y0, e0);
    line(lines[i], y1, e1);
    float t = (n - lines[i - 1].n) / (lines[i].n - lines[i - 1].n);
    y = y0 + (y1 - y0) * t;
    eff = e0 + (e1 - e0) * t;
}

float TurboMap::MinX(float n) const
{
    float a = lines.front().x.front();
    for (const Line& l : lines) if (l.n <= n) a = l.x.front();
    return a;
}

float TurboMap::MaxX(float n) const
{
    float a = lines.front().x.back();
    for (const Line& l : lines) { a = l.x.back(); if (l.n >= n) break; }
    return a;
}

bool SurgeLine::Parse(const std::vector<std::string>& rows, std::string& err)
{
    flow.clear(); pr.clear();
    int n = 0;
    for (const std::string& r : rows) {
        ++n;
        bool ok = true;
        std::vector<float> v = Numbers(r, ok);
        if (!ok || v.size() != 2 || !(v[0] >= 0) || !(v[1] >= 1)) {
            err = "[turbo.surgeLine] row " + std::to_string(n) + " '" + r + "': needs <corrected flow kg/s> <pressure ratio >= 1>";
            return false;
        }
        if (!pr.empty() && !(v[1] > pr.back())) {
            err = "[turbo.surgeLine] row " + std::to_string(n) + " '" + r + "': pressure ratio must increase";
            return false;
        }
        flow.push_back(v[0]); pr.push_back(v[1]);
    }
    return true;
}

bool SurgeLine::Surging(float f, float p) const
{
    if (flow.empty() || p < pr.front()) return false;
    bool edge = false;
    return f < Interp(pr, flow, p, edge);
}

bool Turbo::Build(const es::Preset& P, std::string& err)
{
    std::vector<std::string> c, t, s;
    for (const auto& kv : P.network) {
        if (kv.first == "turbo.compressormap") c.push_back(kv.second);
        else if (kv.first == "turbo.turbinemap") t.push_back(kv.second);
        else if (kv.first == "turbo.surgeline") s.push_back(kv.second);
    }
    if (!(P.turboInertia > 0)) { err = "turboModel = shaft needs turboInertia > 0 (kg m^2)"; return false; }
    if (!comp_.Parse(c, "[turbo.compressorMap]", err)) return false;
    comp_.zeroSpeedY = 1.0f;
    if (!turb_.Parse(t, "[turbo.turbineMap]", err)) return false;
    for (const TurboMap::Line& l : comp_.lines)
        for (float y : l.y)
            if (y < 1) { err = "[turbo.compressorMap]: a pressure ratio under 1"; return false; }
    for (const TurboMap::Line& l : turb_.lines)
        for (float x : l.x)
            if (x < 1) { err = "[turbo.turbineMap]: an expansion ratio under 1"; return false; }
    if (!s.empty() && !surge_.Parse(s, err)) return false;
    inertia_ = P.turboInertia;
    mechEff_ = P.turboMechEff;
    maxRpm_ = P.turboMaxRpm;
    Reset();
    return true;
}

void Turbo::Reset()
{
    energy_ = rpm_ = 0;
    pr_ = er_ = lastEr_ = 1;
    wg_ = wgI_ = relief_ = pc_ = pt_ = 0;
    surging_ = overSpeed_ = false;
    edge_ = nonConv_ = 0;
}

void Turbo::Step(const Input& in)
{
    if (!(in.dt > 0) || comp_.Empty() || turb_.Empty()) return;
    const float w = std::sqrt(2.0f * energy_ / inertia_);
    // Compressor: the operating point from the engine's flow (and the bypass valve's), the map's ratio at it.
    const float th1 = std::sqrt(std::max(in.t1, 150.0f) / kTRef), d1 = std::max(in.p1, 1000.0f) / kPRef;
    const float nc = rpm_ / th1;
    bool edge = false;
    float pr = 1, effC = 0.7f;
    // Bypass: on a lift with boost over the manifold the valve vents the delivery to the atmosphere.
    const float demand = std::max(in.mAir, 0.0f);
    comp_.At(nc, demand * th1 / d1, pr, effC, edge);
    relief_ = 0;
    if (in.lift && pr * in.p1 > in.pMan + 20000.0f) {
        auto vent = [&](float ratio) {
            return Orifice(kBypassArea, ratio * in.p1, kPRef, in.t1 * std::pow(ratio, 0.2857f));
        };
        // Balance the vent's flow against the compressor map at this speed and total delivery.
        float lo = 0, hi = vent(pr);
        for (int it = 0; it < 14 && hi - lo > 1e-6f; ++it) {
            const float flow = 0.5f * (lo + hi);
            bool trialEdge = false;
            comp_.At(nc, (demand + flow) * th1 / d1, pr, effC, trialEdge);
            if (flow < vent(std::max(pr, 1.0f))) lo = flow;
            else hi = flow;
        }
        relief_ = 0.5f * (lo + hi);
        comp_.At(nc, (demand + relief_) * th1 / d1, pr, effC, edge);
    }
    const float mTot = demand + relief_;
    pr = std::max(pr, 1.0f);
    effC = std::max(effC, 0.3f);
    pc_ = mTot * kCpAir * in.t1 * (std::pow(pr, (kGammaAir - 1.0f) / kGammaAir) - 1.0f) / effC;
    surging_ = !surge_.Empty() && surge_.Surging(mTot * th1 / d1, pr);

    // Wastegate: holds the delivery at the target (PI on the relative error); shut without a target.
    const float p2 = pr * in.p1;
    if (in.boostTarget > 0) {
        float e = (p2 - in.boostTarget) / in.boostTarget;
        wgI_ = std::min(std::max(wgI_ + in.dt / 0.15f * e * 4.0f, 0.0f), 1.0f);
        wg_ = std::min(std::max(wgI_ + 2.0f * e, 0.0f), 1.0f);
    } else {
        wgI_ = 0; wg_ = 0;
    }

    // Turbine: the expansion ratio at which its map passes the flow left after the wastegate, by bisection (the map's
    // corrected flow rises with the ratio, what the gas asks for falls with it).
    const float mT = std::max(in.mExh, 0.0f) * (1.0f - wg_);
    const float th3 = std::sqrt(std::max(in.t3, 200.0f) / kTRef);
    const float nt = rpm_ / th3;
    float er = 1;
    if (mT > 1e-5f) {
        const float p4 = std::max(in.p4, 1000.0f);
        auto f = [&](float r) {
            float flow, eff;
            turb_.At(nt, r, flow, eff, edge);
            return flow - mT * th3 * kPRef / (r * p4);
        };
        float lo = 1.0f, hi = std::max(turb_.MaxX(nt), 1.01f);
        float flo = f(lo), fhi = f(hi);
        if (flo >= 0) er = 1.0f;
        else if (fhi < 0) {
            // More flow than the map passes at its largest ratio: hold the last finite solution, counted.
            er = lastEr_;
            ++nonConv_;
        } else {
            for (int it = 0; it < 40 && hi - lo > 1e-4f; ++it) {
                float mid = 0.5f * (lo + hi);
                (f(mid) < 0 ? lo : hi) = mid;
            }
            er = 0.5f * (lo + hi);
        }
        if (!std::isfinite(er)) { er = lastEr_; ++nonConv_; }
    }
    float flowDummy, effT = 0.7f;
    turb_.At(nt, er, flowDummy, effT, edge);
    // Afterfire heat ahead of the turbine raises its inlet temperature (counted here once, not in the gas model).
    float t3 = in.t3;
    if (in.heat > 0 && mT > 1e-4f) t3 = std::min(t3 + in.heat / (in.dt * mT * kCpExh), 1600.0f);
    pt_ = mT * kCpExh * t3 * effT * (1.0f - std::pow(er, -(kGammaExh - 1.0f) / kGammaExh));
    lastEr_ = er;

    // The shaft.
    float loss = energy_ / kWindageS;
    energy_ += in.dt * (mechEff_ * pt_ - pc_ - loss);
    if (!std::isfinite(energy_) || energy_ < 0) energy_ = 0;
    const float wMax = maxRpm_ * 2.0f * kPi / 60.0f, eMax = 0.5f * inertia_ * wMax * wMax;
    overSpeed_ = energy_ > eMax;
    if (overSpeed_) energy_ = eMax;
    rpm_ = std::sqrt(2.0f * energy_ / inertia_) * 60.0f / (2.0f * kPi);
    (void)w;
    pr_ = pr;
    er_ = er;
    if (edge) ++edge_;
}

}
