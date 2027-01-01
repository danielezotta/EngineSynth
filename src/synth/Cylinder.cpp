#include "Cylinder.h"
#include "../core/Valve.h"

#include <algorithm>
#include <cmath>

namespace syn {

namespace {
constexpr float kPi = 3.14159265358979f;

// Mass flow function of a compressible orifice: mdot = A p_up / sqrt(R T_up) * Phi(p_down / p_up), choked below
// the critical pressure ratio. Near equal pressures Phi ~ sqrt(2 (1 - pr)) (Bernoulli), which a table linear in pr
// gets badly wrong over its last step (3x low at 20 Pa across 1 atm, 40x at 0.1 Pa), so the table holds the smooth
// Phi / sqrt(1 - pr) and the square root is taken exactly.
struct FlowFunction {
    static constexpr int kN = 512;
    float t[kN + 1];
    explicit FlowFunction(float gamma)
    {
        float crit = std::pow(2.0f / (gamma + 1.0f), gamma / (gamma - 1.0f));
        float choked = std::sqrt(gamma * std::pow(2.0f / (gamma + 1.0f), (gamma + 1.0f) / (gamma - 1.0f)));
        for (int i = 0; i < kN; ++i) {
            double pr = std::max((double)i / kN, (double)crit);
            double g = gamma;
            double v = 2.0 * g / (g - 1.0) * (std::pow(pr, 2.0 / g) - std::pow(pr, (g + 1.0) / g));
            double phi = (double)i / kN <= crit ? choked : std::sqrt(std::max(v, 0.0));
            t[i] = (float)(phi / std::sqrt(1.0 - (double)i / kN));
        }
        t[kN] = std::sqrt(2.0f);   // the limit at pr -> 1
    }
    // Phi from the downstream and upstream pressures (down <= up): 1 - pr is taken as (up - down) / up, exact even
    // where the two differ by far less than a float can tell apart at 1 atm.
    double operator()(double down, double up) const
    {
        const double s = std::min(std::max((up - down) / up, 0.0), 1.0);
        return Smooth(s) * std::sqrt(s);
    }
    double Smooth(double s) const { double slope; return Smooth(s, slope); }   // Phi / sqrt(s), s = 1 - pr
    double Smooth(double s, double& slope) const   // and its slope in s
    {
        const double x = (1.0 - s) * kN;
        const int i = std::min((int)x, kN - 1);
        const double step = (double)t[i + 1] - t[i];
        slope = -step * kN;
        return t[i] + step * (x - i);
    }
};
// The flowing gas's own gamma: the cylinder's (burned or mixed, 1.32) out of it, the pipe's into it (air in the
// intake: 1.4, a choked flux 2% higher).
const FlowFunction kFlow(kGamma), kFlowAir(1.4f);
const FlowFunction& FlowOf(float gamma) { return gamma > 0.5f * (kGamma + 1.4f) ? kFlowAir : kFlow; }
}

namespace {
// (1 + x)^(gamma - 1) - 1, the energy an isentropic step from volume V to V / (1 + x) adds. One sample's step is a few
// percent at most: there the binomial series is exact to a float, and closer than a power less one.
float Compressed(float x)
{
    constexpr float k = kGamma - 1.0f;
    if (std::fabs(x) > 0.05f) return std::pow(1.0f + x, k) - 1.0f;
    return k * x * (1 + (k - 1) / 2 * x * (1 + (k - 2) / 3 * x * (1 + (k - 3) / 4 * x * (1 + (k - 4) / 5 * x * (1 + (k - 5) / 6 * x)))));
}
float PipeRho(const Port& pipe) { return pipe.rho > 0 ? pipe.rho : pipe.pMean / (kR * pipe.T); }
// Port pressure with no flow: the incident wave doubled at a rigid end (kept above a tenth of the mean).
float PortRest(const Port& pipe) { return std::max(0.1f * pipe.pMean, pipe.pMean + 2.0f * pipe.incoming); }
}

float PortWave(const Port& pipe, float mdot)
{
    float rho = PipeRho(pipe), z0 = rho * pipe.c / pipe.area;
    return PortRest(pipe) + z0 * mdot / rho - pipe.pMean - pipe.incoming;
}

// The port pressure where the valve flow equals what the pipe takes: p_port = pMean + 2 incoming + Z0 q, q the
// volume flow from the cylinder into the pipe (shut valve: q = 0, a rigid end). Returns the wave leaving the
// port into the pipe, built from the returned mass flow itself, so the pipe always carries mdot / rho: the
// cylinder never gains or loses mass the pipe doesn't, however close the root is.
float ValvePort(float area, float pc, float tc, const Port& pipe, float& mdot, float* drop)
{
    // In double: next to an open valve the pipe's impedance usually dominates, so the root sits micropascals from
    // the cylinder pressure (1 Pa across a 10 cm^2 valve into a 10 cm^2 pipe: 3.5e-6 Pa), far under a float's
    // 0.008 Pa at 1 atm, where the valve's flow, ~ sqrt(pc - p_port), is all slope.
    const double rho = PipeRho(pipe);
    const double z0 = rho * pipe.c / pipe.area;
    const double pb = PortRest(pipe), pcd = pc;
    const double invCyl = 1.0 / std::sqrt((double)kR * tc), invPipe = 1.0 / std::sqrt((double)kR * pipe.T);
    const FlowFunction& flowIn = FlowOf(pipe.gamma);
    auto md = [&](double pp) {   // + = out of the cylinder
        return pcd >= pp ? area * pcd * invCyl * kFlow(pp, pcd) : -area * pp * invPipe * flowIn(pcd, pp);
    };
    // g(pp) = valve flow - pipe flow falls with pp and changes sign between pb and the cylinder pressure (both
    // ends are roots when they are equal). Illinois false position until the two flows agree to 1e-9 Pa of port
    // pressure: however small the difference, the flow is the one at the root, not at the pipe's rest pressure
    // (which would let the full difference drive the valve).
    auto g = [&](double pp) { return md(pp) / rho - (pp - pb) / z0; };
    double lo = std::min(pcd, pb), hi = std::max(pcd, pb), pp = 0.5 * (lo + hi);
    bool found = !(hi - lo > 1e-14 * hi);
    // Newton first, on the square root of the drop: in it the two flows' difference is all but a parabola, and the
    // last sample's drop is next to this one's. Two or three steps reach the same 1e-9 Pa.
    if (!found) {
        const bool outward = pcd >= pb;
        const FlowFunction& flow = outward ? kFlow : flowIn;
        const double gap = hi - lo, take = area * z0 / rho * (outward ? invCyl : invPipe), rootPc = std::sqrt(pcd);
        const double guess = drop ? (outward ? *drop : -*drop) : 0.0;
        double r = std::sqrt(guess > 0 && guess < gap ? guess : 0.5 * gap);
        for (int it = 0; it < 8; ++it) {
            const double d = r * r, up = outward ? pcd : pcd + d, share = d / up, rootUp = outward ? rootPc : std::sqrt(up);
            if (!(d <= gap)) break;
            double slope;
            const double smooth = flow.Smooth(share, slope), rest = gap - d - take * smooth * rootUp * r;   // g x z0, by its size
            if (std::fabs(rest) < 1e-9) { pp = outward ? pcd - d : pcd + d; found = true; break; }
            const double turn = outward ? 2 * r / up : 2 * r * (1 - share) / up;
            r += rest / (2 * r + take * (rootUp * (smooth + r * slope * turn) + (outward ? 0.0 : smooth * d / rootUp)));
            if (!(r > 0)) break;
        }
    }
    // The bracket closes in on whatever that did not settle.
    if (!found) {
        double glo = g(lo), ghi = g(hi);
        int side = 0;
        // Warm start: the valve's pressure drop moves little from one sample to the next, so the last one splits the
        // bracket close to the root (the false position then lands next to it); a guess outside it is ignored.
        if (drop) {
            double guess = pcd - *drop;
            if (guess > lo && guess < hi) {
                double gg = g(guess);
                if (gg > 0) { lo = guess; glo = gg; } else { hi = guess; ghi = gg; }
                pp = guess;
            }
        }
        for (int it = 0; it < 60 && hi - lo > 1e-14 * hi; ++it) {
            pp = glo - ghi > 0 ? hi - ghi * (hi - lo) / (ghi - glo) : 0.5 * (lo + hi);
            double gp = g(pp);
            if (std::fabs(gp) * z0 < 1e-9) break;
            if (gp > 0) { lo = pp; glo = gp; if (side > 0) ghi *= 0.5; side = 1; }
            else        { hi = pp; ghi = gp; if (side < 0) glo *= 0.5; side = -1; }
        }
    }
    mdot = (float)md(pp);
    if (drop) *drop = (float)(pcd - pp);
    return PortWave(pipe, mdot);
}

void Geometry::Build(const es::Preset& P)
{
    bore = P.bore; stroke = P.stroke;
    float r = 0.5f * P.stroke, l = std::max(P.conrod, P.stroke);
    pistonArea = 0.25f * kPi * P.bore * P.bore;
    vDisp = pistonArea * P.stroke;
    vClear = vDisp / (std::max(1.5f, P.compressionRatio) - 1.0f);
    woschni = 3.26f * std::pow(P.bore, -0.2f);
    recipMass = P.pistonMass > 0 ? P.pistonMass : 0.42f * std::pow(P.bore / 0.086f, 3.0f);
    vol.resize(kSteps); aExh.resize(kSteps); aInt.resize(kSteps); dx.resize(kSteps); d2x.resize(kSteps);
    // Lift ~ sin^0.8 over the open duration; flow area = curtain area, capped by the port throat; Cd 0.7.
    const float exhaustLift = P.exhaustValveLift.value_or(P.valveLift), intakeLift = P.intakeValveLift.value_or(P.valveLift);
    const float exhaustCount = P.exhaustValveCount.value_or(P.valvesPerSide), intakeCount = P.intakeValveCount.value_or(P.valvesPerSide);
    auto valve = [](float deg, float open, float dur, float diam, float maxLift, float count, const auto& samples) {
        float x = std::fmod(deg - open + 1440.0f, 720.0f) / std::max(dur, 10.0f);
        if (x >= 1.0f) return 0.0f;
        float lift = es::CamLiftAt(x, maxLift, samples);
        float a = std::min(kPi * diam * lift, 0.25f * kPi * diam * diam * 0.85f);
        return 0.7f * count * a;
    };
    for (int k = 0; k < kSteps; ++k) {
        float deg = k * 0.25f, th = deg * kPi / 180.0f, sn = std::sin(th);
        float sq = std::sqrt(l * l - r * r * sn * sn);
        vol[k] = vClear + pistonArea * (r * (1.0f - std::cos(th)) + l - sq);
        dx[k] = r * sn + r * r * sn * std::cos(th) / sq;
        aExh[k] = valve(deg, P.evoDeg, P.ExhaustDuration(), P.exhaustValveDiam, exhaustLift, exhaustCount, P.exhaustCamLift);
        aInt[k] = valve(deg, 360.0f - P.ivoDeg, P.IntakeDuration(), P.intakeValveDiam, intakeLift, intakeCount, P.intakeCamLift);
    }
    const float step = 0.25f * kPi / 180.0f;
    for (int k = 0; k < kSteps; ++k)
        d2x[k] = (dx[(k + 1) % kSteps] - dx[(k + kSteps - 1) % kSteps]) / (2.0f * step);
    ivcDeg = std::fmod(360.0f - P.ivoDeg + P.IntakeDuration() + 720.0f, 720.0f);
}

float Geometry::At(const std::vector<float>& t, float deg)
{
    float x = deg * 4.0f;
    int i = std::min((int)x, kSteps - 1);
    int j = i + 1 == kSteps ? 0 : i + 1;
    return t[i] + (t[j] - t[i]) * (x - i);
}

float BurnFraction(const es::Preset& P, float sinceSpark, float burnDeg)
{
    auto wiebe = [&](float x, float mm) { return x <= 0 ? 0.0f : 1.0f - std::exp(-P.wiebeA * std::pow(x, mm + 1.0f)); };
    float f2 = std::min(std::max(P.wiebe2Frac, 0.0f), 1.0f);
    float x = (1.0f - f2) * wiebe(sinceSpark / std::max(burnDeg, 1e-3f), P.wiebeM);
    if (f2 > 0) x += f2 * wiebe((sinceSpark - P.wiebe2StartDeg) / std::max(1.0f, P.wiebe2Deg), P.wiebe2M);
    return x;
}

float BurnHalfDeg(const es::Preset& P, float burnDeg)
{
    // The release only rises, to 1: bisect it. Its own closed form when there is a single stage.
    if (P.wiebe2Frac <= 0) return std::pow(std::log(2.0f) / P.wiebeA, 1.0f / (P.wiebeM + 1.0f)) * burnDeg;
    float lo = 0, hi = std::max(burnDeg, 1.0f) + std::max(P.wiebe2StartDeg, 0.0f) + std::max(1.0f, P.wiebe2Deg);
    while (BurnFraction(P, hi, burnDeg) < 0.5f && hi < 1e4f) hi *= 2.0f;
    for (int it = 0; it < 40; ++it) {
        float mid = 0.5f * (lo + hi);
        (BurnFraction(P, mid, burnDeg) < 0.5f ? lo : hi) = mid;
    }
    return 0.5f * (lo + hi);
}

bool Cylinder::Step(const Geometry& g, const es::Preset& P, float th, float rpm, float dt, Port& exh, Port& in)
{
    bool newCycle = thPrev < 360.0f && th >= 360.0f;   // gas exchange TDC: the next cycle's intake starts
    float Vn = Geometry::At(g.vol, th);
    float ae = Geometry::At(g.aExh, th), ai = Geometry::At(g.aInt, th);
    // Compression / expansion as an exact isentropic step (explicit -p dV loses ~3 J per motored cycle on a
    // 0.5 L cylinder, peak pressure 0.7% low); heat and flow are added on top.
    float dU = m * kCv * T * Compressed((V - Vn) / Vn);
    const float lnP = std::log(p);
    float pOld = p;
    float ths = th > 360.0f ? th - 720.0f : th;        // around firing TDC
    released = 0;

    // Intake valve closing: the reference state of the motored pressure.
    if (thPrev < g.ivcDeg && th >= g.ivcDeg) { pr = p; Vr = V; Tr = T; mIvc = m; residual = 1.0f - fresh; }

    // End gas: the ignition delay (Douaud & Eyzat 1978), tau = 17.68 ms (ON/100)^3.402 p[atm]^-1.7 exp(3800/T),
    // integrated from intake closing (Livengood & Wu 1955). After the spark the unburned gas is compressed
    // isentropically from its state at the spark; the single zone's mean temperature is the burned gas.
    if (thPrev < g.ivcDeg && th >= g.ivcDeg) { knock = 0; knocked = false; }
    if (P.octane > 0 && fire && !knocked && (th >= g.ivcDeg || th < 90.0f)) {
        static const float lnAtm = std::log(kAtm);
        float tu = started ? Tu * std::exp((kGamma - 1.0f) / kGamma * (lnP - lnPu)) : T;
        if (octane != P.octane) { octane = P.octane; octaneDelay = 17.68e-3f * std::pow(P.octane / 100.0f, 3.402f); }
        float tau = octaneDelay * std::exp(3800.0f / tu - 1.7f * (lnP - lnAtm));
        knock += dt / tau;
        if (knock >= 1.0f && (!started || xb < 0.9f)) knocked = true;
    }
    if (fire && !started && ths >= spark && ths < 300.0f) {
        started = true;
        pu = p; Tu = T; lnPu = lnP;
        // ~14:1 air/fuel, 44 MJ/kg; only the fresh air carries fuel.
        heat = m * fresh / 14.0f * 44e6f * P.burnEfficiency * fuel;
        fresh = 0;
    }
    if (started && xb < 1.0f) {
        // The release only rises. Past gas-exchange TDC the angle has wrapped to -360 (the next cycle begins after
        // this step), where the Wiebe reads 0: a burn still unfinished there keeps what it released, and the rest
        // of its fuel leaves unburned.
        float x = BurnFraction(P, ths - spark, burn);
        if (x > 0.9999f) x = 1.0f;
        if (x > xb) {
            released = heat * (x - xb);
            dU += released;
            xb = x;
        }
    }

    // Woschni: h = 3.26 B^-0.2 p^0.8 T^-0.55 w^0.8 (p in kPa), w = C1 Sp + C2 Vd Tr / (pr Vr) (p - p_motored);
    // C1 = 6.18 during gas exchange, 2.28 with the valves shut; C2 = 3.24e-3 m/(s K) once the charge burns.
    // Wall area: piston crown, head and the exposed liner.
    if (P.heatTransfer > 0) {
        bool shut = ae <= 0 && ai <= 0;
        float sp = 2.0f * g.stroke * rpm / 60.0f;
        float w = (shut ? 2.28f : 6.18f) * sp;
        if (shut && started) {
            float pmot = pr * std::pow(Vr / Vn, kGamma);
            w += 3.24e-3f * g.vDisp * Tr / (pr * Vr) * std::max(p - pmot, 0.0f);
        }
        float h = g.woschni * std::exp(0.8f * (lnP + std::log(1e-3f * std::max(w, 0.1f))) - 0.55f * std::log(T));
        float area = 2.0f * g.pistonArea + kPi * g.bore * Vn / g.pistonArea;
        float q = P.heatTransfer * h * area * (T - P.wallTempK) * dt;
        dU -= q;
        heatLoss += q;
    }

    // Valve flows, each solved with its pipe's wave. If together they would empty more than kMaxOutflow of the
    // charge in this step (a step too coarse for the flow), the outflow is scaled down to that, and each port's
    // wave with it, so the pipes still carry exactly what the cylinder loses.
    float mde = 0, mdi = 0;
    exh.out = exh.incoming;   // shut: rigid end
    in.out = in.incoming;
    if (ae > 0) exh.out = ValvePort(ae, p, T, exh, mde, &dropExh);
    if (ai > 0) in.out = ValvePort(ai, p, T, in, mdi, &dropInt);
    float outMass = (std::max(mde, 0.0f) + std::max(mdi, 0.0f)) * dt;
    if (outMass > kMaxOutflow * m) {
        float s = kMaxOutflow * m / outMass;
        if (mde > 0) { mde *= s; exh.out = PortWave(exh, mde); }
        if (mdi > 0) { mdi *= s; in.out = PortWave(in, mdi); }
        ++outflowLimits;
    }
    exh.mdot = mde;
    in.mdot = mdi;
    // Mass, enthalpy and composition: outflow leaves at the cylinder's state and pushes its gas into the port's
    // slug; inflow brings the pipe's gas, first what the slug holds, at its own composition and temperature (with
    // portComposition; else the pipe's own). The slug mixes with the rest of its runner over portMixCycles cycles.
    float dm = -(mde + mdi) * dt, dmFresh = 0;
    const float mixK = P.portMixCycles > 0 ? std::min(rpm / 120.0f / P.portMixCycles * dt, 1.0f) : 0.0f;
    auto flow = [&](float md, const Port& pipe, GasSlug& slug, float pipeFresh) {
        float d = md * dt;
        float cap = pipe.vol > 0 ? PipeRho(pipe) * pipe.vol : 0.0f;
        if (d > 0) {
            dU -= d * kCp * T;
            dmFresh -= d * fresh;
            slug.Push(d, fresh, cap, T);
        } else if (d < 0) {
            if (P.portComposition) {
                float mT = 0;
                dmFresh += slug.Pull(-d, pipeFresh, cap, pipe.T, &mT);
                dU += kCp * mT;   // the gas pushed back returns with its own enthalpy, the rest with the pipe's
            } else {
                dU -= d * kCp * pipe.T;   // d < 0: the pipe gas's enthalpy comes in
                dmFresh += -d * pipeFresh;
            }
        }
        slug.Mix(mixK, cap, pipe.T);
    };
    flow(mde, exh, slugExh, 0.0f);   // the exhaust pipe holds burned gas
    flow(mdi, in, slugInt, 1.0f);    // the intake pipe fresh air

    pk = std::max(pk, p);
    float omega = rpm * (2.0f * kPi / 60.0f);
    float inertia = -g.recipMass * omega * omega * Geometry::At(g.d2x, th);
    torque = ((p - kAtm) * g.pistonArea + inertia) * Geometry::At(g.dx, th);
    if (th < thPrev) {   // firing TDC: one full cycle done
        imep = work / g.vDisp;
        pmax = pk;
        qLoss = heatLoss;
        ++cycles;
        work = 0; pk = 0; heatLoss = 0;
    }
    thPrev = th;

    float u = m * kCv * T + dU;
    float mf = m * fresh + dmFresh;
    float mNew = m + dm;
    // Safety clamps (should never fire: the outflow limit keeps the mass positive): counted with what they add.
    if (mNew < 1e-7f) { ++clamps; clampMass += 1e-7f - mNew; mNew = 1e-7f; }
    m = mNew;
    fresh = std::min(std::max(mf / m, 0.0f), 1.0f);
    float Tn = u / (m * kCv);
    if (!(Tn >= 250.0f && Tn <= 4500.0f)) {
        float Tc = std::isfinite(Tn) ? std::min(std::max(Tn, 250.0f), 4500.0f) : T;
        ++clamps;
        clampEnergy += (double)m * kCv * Tc - (std::isfinite(u) ? u : 0.0f);
        Tn = Tc;
    }
    T = Tn;
    float Vo = V;
    V = Vn;
    p = m * kR * T / V;
    work += 0.5f * (pOld + p) * (Vn - Vo);   // indicated work, trapezoid
    return newCycle;
}

}
