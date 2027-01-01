#include "Supercharger.h"

#include <algorithm>
#include <cmath>

namespace syn {

namespace {
constexpr float kGammaAir = 1.4f, kRAir = 287.0f;

// Compressible orifice flow, air, signed: kg/s through area a from pa towards pb (< 0 when pb > pa), gas at rt = R T.
double FlowAB(double a, double pa, double pb, double rt)
{
    const double g = kGammaAir, crit = 0.528281788;
    auto phi = [&](double pr) {
        pr = std::min(std::max(pr, crit), 1.0);
        return std::sqrt(std::max(0.0, 2.0 * g / (g - 1.0) * (std::pow(pr, 2.0 / g) - std::pow(pr, (g + 1.0) / g))));
    };
    return pb <= pa ? a * pa / std::sqrt(rt) * phi(pb / pa) : -a * pb / std::sqrt(rt) * phi(pa / pb);
}
}

bool Supercharger::Build(const es::Preset& P, std::string& err)
{
    if (!(P.superchargerRatio > 0) || !(P.superchargerDisplacement > 0) || P.superchargerLobes < 2 ||
        !(P.superchargerVolEff > 0) || !(P.superchargerMechEff > 0) || !(P.boostPressure > 1)) {
        err = "supercharger = 1 needs superchargerRatio, superchargerDisplacement and boostPressure (bar absolute, > 1)";
        return false;
    }
    ratio_ = P.superchargerRatio;
    vd_ = P.superchargerDisplacement * 1e-3f;
    pockets_ = 2 * (int)std::lround(P.superchargerLobes);   // two rotors, each carrying a pocket per lobe
    volEff_ = P.superchargerVolEff;
    leakA_ = std::max(P.superchargerLeakMm2, 0.0f) * 1e-6f;
    bypassA_ = std::max(P.superchargerBypassMm2, 0.0f) * 1e-6f;
    mechEff_ = P.superchargerMechEff;
    pSet_ = P.boostPressure * 1e5f;
    Reset();
    return true;
}

void Supercharger::Reset()
{
    p2_ = p1_ = 101325;
    rpmB_ = power_ = relief_ = leak_ = bypass_ = mDel_ = qVol_ = 0;
    primed_ = false;
}

void Supercharger::Step(const Input& in)
{
    if (!(in.dt > 0)) return;
    p1_ = std::max(in.p1, 1000.0f);
    rpmB_ = std::max(in.rpm, 0.0f) * ratio_;
    qVol_ = vd_ * rpmB_ / 60.0f;
    const double rho1 = p1_ / (kRAir * std::max(in.t1, 150.0f));
    const double moved = rho1 * qVol_ * volEff_;
    const double open = std::min(std::max(in.open, 0.0f), 1.0f);
    const double kDraw = std::max(in.kDraw, 0.0f), mThr = std::max(in.mThr, 0.0f);
    const double rt = std::max(in.rt, 1e4f);
    // Engine draw at delivery p: wide open it pumps in proportion to p; part shut the throttle meters it (what it
    // passed last block, which hardly depends on the delivery once the plate is near choking).
    auto draw = [&](double p) { return open * kDraw * p + (1.0 - open) * mThr; };
    auto relief = [&](double p) {
        const double s = std::min(std::max((p - pSet_) / kReliefSpanPa, 0.0), 1.0);
        return s > 0 ? FlowAB(kReliefArea * s, p, p1_, rt) : 0.0;
    };
    // The bypass valve opens as the throttle closes (the manifold's vacuum on its diaphragm): shut flat out.
    const double aBypass = bypassA_ * (1.0 - open) * (1.0 - open);
    // moved - leak(p) - bypass(p) - draw(p) - relief(p) falls with p: bisection.
    auto bal = [&](double p) { return moved - FlowAB(leakA_ + aBypass, p, p1_, rt) - draw(p) - relief(p); };
    double lo = 0.5 * p1_, hi = 4.0 * p1_;
    if (bal(lo) < 0) hi = lo;
    else if (bal(hi) > 0) lo = hi;
    for (int it = 0; it < 40 && hi - lo > 1.0; ++it) {
        const double mid = 0.5 * (lo + hi);
        (bal(mid) > 0 ? lo : hi) = mid;
    }
    const float want = (float)(0.5 * (lo + hi));
    if (!primed_) { p2_ = want; primed_ = true; }
    else p2_ += (want - p2_) * (1.0f - std::exp(-in.dt / kLagS));
    if (!std::isfinite(p2_)) p2_ = p1_;
    leak_ = (float)FlowAB(leakA_, p2_, p1_, rt);
    bypass_ = (float)FlowAB(aBypass, p2_, p1_, rt);
    relief_ = (float)relief(p2_);
    mDel_ = (float)(moved - leak_ - bypass_);
    // A Roots blower compresses at the delivery, against its full pressure: work per revolution Vd (p2 - p1).
    power_ = qVol_ * std::max(p2_ - p1_, 0.0f) / mechEff_;
}

}
