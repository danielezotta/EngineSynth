// Checks the engine's blocks (src/synth) against the acoustics and thermodynamics they model.
// Built and run by build.ps1; exits 1 if a check fails.
#include "../synth/Brakes.h"
#include "../synth/Cylinder.h"
#include "../synth/Engine.h"
#include "../synth/Radiation.h"
#include "../synth/Limiter.h"
#include "../synth/Network.h"
#include "../synth/PipeWalls.h"
#include "../synth/Spatial.h"
#include "../synth/Structure.h"
#include "../synth/Turbo.h"
#include "../core/ReplayRecorder.h"
#include "../tester/DriveSim.h"
#include "../tester/Player.h"
#include "../tester/TraceRender.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#define popen _popen
#define pclose _pclose
#endif

using namespace syn;

namespace {

int g_fail = 0;
bool g_full = false;   // --full: the stress tests at their full length
constexpr float kFs = 48000;
constexpr double kPiD = 3.14159265358979;

void Check(bool ok, const char* fmt, double got, double want, const char* what)
{
    std::printf("%s  %s: ", ok ? "PASS" : "FAIL", what);
    std::printf(fmt, got, want);
    std::printf("\n");
    if (!ok) ++g_fail;
}

Network Make(const std::vector<std::string>& lines, int ports, float wallLoss, float T, float bendLoss = 0)
{
    Network n;
    std::string err;
    if (!n.Parse(lines, ports, err, bendLoss, kFs)) { std::printf("FAIL  parse: %s\n", err.c_str()); ++g_fail; }
    n.Build(kFs, 300.0f, wallLoss);
    n.SetGas(T, T, 1.0f, kAtm, 1.4f);
    return n;
}

// Strongest spectral peak of x between f0 and f1 (Hz), with parabolic interpolation on the log magnitude.
double Peak(const std::vector<float>& x, double f0, double f1)
{
    const int N = (int)x.size();
    const int K = 8192;   // evaluated frequencies
    double best = -1, bestF = 0;
    std::vector<double> mag(K);
    for (int k = 0; k < K; ++k) {
        double f = f0 + (f1 - f0) * k / (K - 1);
        std::complex<double> acc = 0, w = std::polar(1.0, -2 * kPiD * f / kFs), z = 1;
        for (int n = 0; n < N; ++n) { acc += (double)x[n] * z; z *= w; }
        mag[k] = std::abs(acc);
        if (mag[k] > best) { best = mag[k]; bestF = k; }
    }
    int k = (int)bestF;
    double d = 0;
    if (k > 0 && k < K - 1) {
        double a = std::log(mag[k - 1]), b = std::log(mag[k]), c = std::log(mag[k + 1]);
        d = 0.5 * (a - c) / (a - 2 * b + c);
    }
    return f0 + (f1 - f0) * (k + d) / (K - 1);
}

// Intake gas sides: each pipe's density follows its own mean pressure (manifold, compressor delivery, ambient).
void IntakeSides()
{
    struct Case { const char* what; std::vector<std::string> lines; int ports; std::vector<int> want; };
    const Case cases[] = {
        {"intake sides, turbo (plenum | throttle | compressor | mouth)",
         {"pipe = port1 plenum 0.2 36", "pipe = port2 plenum 0.2 36", "pipe = plenum thr 0.3 60", "throttle = thr",
          "pipe = thr compout 1.4 60", "compressor = compin", "pipe = compout compin 0.08 42",
          "pipe = compin restr 0.2 60", "pipe = restr mouth 0.4 80", "open = mouth 0 0 0"},
         2, {0, 0, 0, 1, 1, 2, 2}},
        {"intake sides, throttle bodies in the runners (no throttle node)",
         {"pipe = port1 airbox 0.3 46", "pipe = port2 airbox 0.3 46", "pipe = airbox mouth 0.6 85", "open = mouth 0 0 0"},
         2, {0, 0, 2}},
        {"intake sides, NA plenum behind a throttle node",
         {"pipe = port1 plenum 0.3 46", "pipe = plenum restrictor 0.15 39", "throttle = restrictor",
          "pipe = restrictor box 0.1 82", "pipe = box mouth 0.45 82", "open = mouth 0 0 0"},
         1, {0, 0, 2, 2}},
    };
    const float pSide[3] = {0.4f * kAtm, 2.5f * kAtm, kAtm};
    for (const Case& c : cases) {
        Network n;
        std::string err;
        if (!n.Parse(c.lines, c.ports, err)) { std::printf("FAIL  parse: %s\n", err.c_str()); ++g_fail; continue; }
        n.Build(kFs, 300.0f, 0.0f);
        n.SplitIntake();
        n.SetGas(300.0f, 300.0f, 1.0f, pSide, 1.4f);
        int wrong = 0;
        float worst = 0;
        for (size_t k = 0; k < n.Pipes().size(); ++k) {
            const Pipe& p = n.Pipes()[k];
            if (k >= c.want.size() || p.side != c.want[k]) ++wrong;
            else worst = std::max(worst, std::fabs(p.rho / (pSide[p.side] / (287.0f * 300.0f)) - 1.0f));
        }
        Check(wrong == 0 && worst < 1e-5f, "%.0f pipe(s) on the wrong side, density error %.1g", wrong, worst, c.what);
    }
}

// A pulse through a throttle node from the manifold (0.3 bar) to the atmosphere: the node passes the mass, so the
// pressure wave goes on unreflected and the volume flow out of the mouth is the manifold's x 0.3.
void PressureStep()
{
    const std::vector<std::string> lines = {"pipe = port1 thr 1.0 40", "throttle = thr", "pipe = thr mouth 1.0 40", "open = mouth 0 0 0"};
    const float T = 300, c = std::sqrt(1.4f * 287.0f * T);
    const int window = (int)(3.0f / c * kFs);   // before the mouth's reflection is back at the port
    double refl[2] = {0, 0}, q[2] = {0, 0};
    for (int run = 0; run < 2; ++run) {
        Network n;
        std::string err;
        if (!n.Parse(lines, 1, err)) { std::printf("FAIL  parse: %s\n", err.c_str()); ++g_fail; return; }
        n.Build(kFs, 300.0f, 0.0f);
        n.SplitIntake();
        const float p[3] = {0.3f * kAtm, kAtm, run ? kAtm : 0.3f * kAtm};   // run 0: all at 0.3 bar
        n.SetGas(T, T, 1.0f, p, 1.4f);
        for (int s = 0; s < window; ++s) {
            n.Arrive();
            float in = n.PortIncoming(0);
            refl[run] += std::fabs(in);
            n.SetPortOut(0, in + (s == 0 ? 1.0f : 0.0f));
            n.Scatter();
            q[run] += n.Nodes()[2].q;
        }
    }
    Check(refl[1] < 1e-4, "%.2g of the pulse (volume-conserving node: 0.54)", refl[1], 0, "throttle node 0.3 -> 1 bar: no reflection of the pulse");
    Check(std::fabs(q[1] / q[0] / 0.3 - 1) < 1e-3, "%.4f x the all-manifold mouth flow (want %.4f)", q[1] / q[0], 0.3,
          "throttle node 0.3 -> 1 bar: mass flow kept, mouth volume flow");
}

// Exhaust sides and back pressure: the turbine splits the network, and a steady flow out of the port through a
// junction with exit K 1 and entry K 0.5 holds (1 + 0.5) 1/2 rho u^2 in the port pipe's mean pressure.
void ExhaustMean()
{
    {
        Network n;
        std::string err;
        n.Parse({"pipe = port1 coll 0.4 36", "pipe = port2 coll 0.4 36", "pipe = coll turbine 0.15 48", "turbine = turbine",
                 "pipe = turbine turbout 0.10 39", "pipe = turbout tail 3.3 65", "open = tail 0 0 0"}, 2, err);
        n.SplitExhaust();
        const int want[] = {0, 0, 0, 2, 2};
        int wrong = 0;
        for (int k = 0; k < 5; ++k) wrong += n.Pipes()[k].side != want[k];
        Check(wrong == 0, "%.0f pipe(s) on the wrong side (want %.0f)", wrong, 0, "exhaust sides: up to the turbine, after it");
    }
    const float T = 300, u = 20;
    Network n = Make({"pipe = port1 j 0.5 40", "loss = j 1.0 0.5", "pipe = j tail 0.5 40", "open = tail 0 0 0"}, 1, 0.0f, T);
    const Pipe& p = n.PortPipe(0);
    float q = u * p.area;
    for (int s = 0; s < (int)kFs; ++s) {
        n.Arrive();
        n.SetPortOut(0, n.PortIncoming(0) + q / p.Y());   // a volume flow q out of the port
        n.Scatter();
    }
    n.SetGas(T, T, 1.0f, kAtm, 1.4f);
    double want = 1.5 * 0.5 * kAtm / (287.0 * T) * u * u;
    Check(std::fabs((p.pmT - kAtm) / want - 1) < 0.05, "%.1f Pa over the atmosphere (losses %.1f Pa)", p.pmT - kAtm, want,
          "back pressure: steady 20 m/s through a junction, exit K 1 + entry K 0.5");
}

// Mean mass through a junction where the gas cools (800 K at the port, 300 K far off, over 4 m): a steady 20 m/s
// out of the runner leaves by the downpipe with the same mass flow once BalanceMeans has closed it (without: the
// volume flow kept, the mass up by the temperature ratio).
void CoolingJunction()
{
    Network n;
    std::string err;
    if (!n.Parse({"pipe = port1 j 1.1 42", "pipe = j tail 2.9 70", "open = tail 0 0 0"}, 1, err)) { std::printf("FAIL  parse: %s\n", err.c_str()); ++g_fail; return; }
    n.Build(kFs, 300.0f, 0.0f);
    n.SplitExhaust();
    n.SetGas(800.0f, 300.0f, 4.0f, kAtm, 1.4f);
    const Pipe& p = n.PortPipe(0);
    const float q = 20.0f * p.area;
    const int block = 256;
    for (int s = 0; s < 3 * (int)kFs; ++s) {
        n.Arrive();
        n.SetPortOut(0, n.PortIncoming(0) + q / p.Y());
        n.Scatter();
        if (s % block == block - 1) {
            n.SetGas(800.0f, 300.0f, 4.0f, kAtm, 1.4f);
            n.BalanceMeans(block / kFs);
        }
    }
    const Pipe& a = n.Pipes()[0];
    const Pipe& b = n.Pipes()[1];
    double ma = a.area / a.c * a.qMean.y, mb = b.area / b.c * b.qMean.y;
    std::printf("      runner %.0f K, downpipe %.0f K\n", a.c * a.c / (1.4 * 287), b.c * b.c / (1.4 * 287));
    Check(std::fabs(mb / ma - 1) < 0.01, "%.4f x the runner's (want %.0f)", mb / ma, 1, "cooling junction: mean mass flow kept");
}

// Steady flow from an 80 mm pipe through a junction into a 40 mm one (exit K 1, entry K 0.5), 20 m/s in the narrow
// pipe: the waves carry the static pressure, so the free jet out of the wide pipe keeps the node's pressure and the
// gas into the narrow one drops (1 + 0.5) 1/2 rho u^2 (Bernoulli plus the entry loss), never less than the
// 1/2 rho (u2^2 - u1^2) it takes to speed up.
void ContractionBernoulli()
{
    const float T = 300, u2 = 20;
    Network n = Make({"pipe = port1 j 0.5 80", "loss = j 1.0 0.5", "pipe = j tail 0.5 40", "open = tail 0 0 0"}, 1, 0.0f, T);
    const Pipe& p = n.PortPipe(0);
    const Pipe& t = n.Pipes()[1];
    float q = u2 * t.area, u1 = q / p.area;
    for (int s = 0; s < (int)kFs; ++s) {
        n.Arrive();
        n.SetPortOut(0, n.PortIncoming(0) + q / p.Y());
        n.Scatter();
    }
    n.SetGas(T, T, 1.0f, kAtm, 1.4f);
    double rho = kAtm / (287.0 * T);
    double got = p.pmT - t.pmT, want = 1.5 * 0.5 * rho * u2 * u2, bernoulli = 0.5 * rho * (u2 * u2 - u1 * u1);
    Check(std::fabs(got / want - 1) < 0.05 && got >= bernoulli, "%.1f Pa (static: %.1f Pa)", got, want,
          "contraction 80 -> 40 mm: static drop, exit K 1 + entry K 0.5");
}

// A step (a head/manifold joint) between two pipes of the same bore: the joint is transparent, so the network is
// one pipe of the summed length. The impulse crosses it and comes back from the closed end at 2L/c, whole.
void StepTransparent()
{
    const float T = 300;
    Network a = Make({"pipe = port1 j 0.5 40", "step = j", "pipe = j far 0.5 40", "closed = far"}, 1, 0.0f, T);
    Network b = Make({"pipe = port1 far 1.0 40", "closed = far"}, 1, 0.0f, T);
    const float c = std::sqrt(1.4f * 287.0f * T);
    std::vector<float> ra, rb;
    for (int s = 0; s < 400; ++s) {
        a.Arrive();
        ra.push_back(a.PortIncoming(0));
        a.SetPortOut(0, s == 0 ? 1.0f : 0.0f);   // an anechoic port: nothing reflects there
        a.Scatter();
        b.Arrive();
        rb.push_back(b.PortIncoming(0));
        b.SetPortOut(0, s == 0 ? 1.0f : 0.0f);
        b.Scatter();
    }
    const int arrive = (int)std::lround(2.0 * 1.0 / c * kFs);
    float sa = 0, sb = 0;
    for (int s = arrive - 4; s <= arrive + 4; ++s) { sa += ra[s]; sb += rb[s]; }   // the fractional delay spreads the impulse
    Check(std::fabs(sa - sb) < 0.02 && std::fabs(sa - 1.0f) < 0.05, "%.4f (one pipe %.4f)", sa, sb,
          "step with equal bores: transparent, like one pipe of the summed length");
}

void ShapePipes()
{
    constexpr float T = 300, L = 2, d1 = 40, d2 = 120;
    const double c = std::sqrt(1.4 * 287 * T);
    const auto impulse = [](Network& n) {
        std::vector<float> out(8192);
        for (size_t i = 0; i < out.size(); ++i) {
            n.Arrive();
            out[i] = n.PortIncoming(0);
            n.SetPortOut(0, out[i] + (i == 0 ? 0.001f : 0.0f));   // rigid port after the initial pulse
            n.Scatter();
        }
        return out;
    };
    Network plain = Make({"pipe = port1 tail 2 40", "closed = tail"}, 1, 0, T);
    Network equal = Make({"pipe = port1 tail 2 40 40", "closed = tail"}, 1, 0, T);
    Network off = Make({"bend = tail port1 90 1.5", "pipe = port1 tail 2 40", "closed = tail"}, 1, 0, T);
    const auto a = impulse(plain), b = impulse(equal), d = impulse(off);
    const size_t bytes = a.size() * sizeof(float);
    const bool identical = std::memcmp(a.data(), b.data(), bytes) == 0 && std::memcmp(a.data(), d.data(), bytes) == 0;
    Check(identical, "match %.0f (want %.0f)", identical, 1, "plain pipe, equal bores and disabled bend have identical impulse responses");

    Network fine = Make({"pipe = port1 tail 2 40 120", "closed = tail"}, 1, 0, T);
    Network coarse = Make({"pipe = port1 j 1 40", "step = j", "pipe = j tail 1 120", "closed = tail"}, 1, 0, T);
    const auto f = impulse(fine), g = impulse(coarse);
    // Webster equation on a conical frustum: r*p is sinusoidal. Zero axial velocity at both ends gives
    // tan(kL) = kL / (1 + (kL)^2 d1*d2/(d2-d1)^2). Compare the first two positive roots.
    for (int mode = 1; mode <= 2; ++mode) {
        double lo = mode * kPiD, hi = (mode + 0.49) * kPiD;
        for (int i = 0; i < 40; ++i) {
            const double x = (lo + hi) * 0.5;
            (std::tan(x) < x / (1 + x * x * d1 * d2 / ((d2 - d1) * (d2 - d1))) ? lo : hi) = x;
        }
        const double expected = c * (lo + hi) / (4 * kPiD * L);
        const double got = Peak(f, expected * 0.88, expected * 1.12);
        const double rough = Peak(g, expected * 0.88, expected * 1.12);
        Check(std::fabs(got - expected) < 0.012 * expected && std::fabs(got - expected) < std::fabs(rough - expected),
              "%.2f Hz (theory %.2f Hz)", got, expected, "conical frustum mode converges from two to eight cells");
    }
    Network treated = Make({"pipe = tail port1 2 120 40", "open = tail -2 0 0", "axis = tail -1 0 0",
                            "absorb = tail port1 24", "steepen = port1 tail"}, 1, 0, T);
    treated.SplitIntake();
    float volume = 0, db = 0;
    bool all = true;
    for (const Pipe& p : treated.Pipes()) {
        volume += p.len * p.area;
        db += p.absorbDb;
        all &= p.absorb && p.steepen && p.side == 0;
    }
    const auto& tail = treated.Nodes()[0];
    all &= tail.hasAxis && treated.Pipes()[tail.pipes[0]].diam == 120 * 1e-3f;
    Check(all && std::fabs(db - 24) < 1e-5 && volume == treated.PortPipeVolume(0),
          "%.6f m^3 (sum %.6f)", treated.PortPipeVolume(0), volume, "whole-chain port volume and directives, terminal bore and axis");
    Network bend = Make({"pipe = port1 tail 2 40 65", "bend = port1 tail 90 1.5", "closed = tail"}, 1, 0, T, 1);
    float k = 0, shortening = 0;
    bool equalBore = false;
    for (const Node& n : bend.Nodes()) {
        if (n.bendK > 0) {
            equalBore = n.step && n.generated && bend.Pipes()[n.pipes[0]].diam == bend.Pipes()[n.pipes[1]].diam;
            k = n.bendK;
        }
    }
    for (const Pipe& p : bend.Pipes()) shortening += p.bendShortening;
    Check(equalBore && std::fabs(k - 0.15) < 1e-6 && shortening > 0,
          "%.3f (want %.3f)", k, 0.15, "enabled bend adds ASHRAE K at an equal-area step and shortens the acoustic length");
}

// A small pulse through a step from 38 to 50 mm: the reflection is (A1 - A2) / (A1 + A2) and the volume flow
// through the joint is the same on both sides.
void StepReflection()
{
    const float T = 300;
    Network n = Make({"pipe = port1 j 0.5 38", "step = j", "pipe = j far 5.0 50", "closed = far"}, 1, 0.0f, T);
    const float c = std::sqrt(1.4f * 287.0f * T);
    std::vector<float> back;
    double worst = 0, peak = 0;
    for (int s = 0; s < 400; ++s) {
        n.Arrive();
        back.push_back(n.PortIncoming(0));
        n.SetPortOut(0, s == 0 ? 1.0f : 0.0f);   // an anechoic port: nothing reflects there
        n.Scatter();
        // The volume flow through the joint: the same on both sides, every sample.
        const Pipe& p1 = n.Pipes()[0], & p2 = n.Pipes()[1];
        const double f1 = p1.area * (p1.inB - p1.outB) / (p1.rho * p1.c);
        const double f2 = p2.area * (p2.outA - p2.inA) / (p2.rho * p2.c);
        worst = std::max(worst, std::fabs(f1 - f2));
        peak = std::max(peak, std::fabs(f1));
    }
    const int arrive = (int)std::lround(2 * 0.5 / c * kFs);
    float sum = 0;
    for (int s = arrive - 3; s <= arrive + 3; ++s) sum += back[s];
    const double a1 = 0.25 * kPiD * 0.038 * 0.038, a2 = 0.25 * kPiD * 0.05 * 0.05;
    const double want = (a1 - a2) / (a1 + a2);
    Check(std::fabs(sum - want) < 0.01, "%.4f (theory %.4f)", sum, want, "step 38 -> 50 mm: the reflection at the change of section");
    Check(worst / peak < 1e-4, "%.2g of the peak flow (want < %.0g)", worst / peak, 1e-4, "step: the volume flow runs on through the joint");
}

// A steady flow through a step: the static pressure change is the Bernoulli change of section plus the loss
// (Borda-Carnot (1 - r)^2 on the upstream head for an expansion, 0.5 (1 - r) on the downstream head for a
// contraction), whichever way the flow runs through the same joint.
void StepMeanFlow()
{
    const float T = 300, u = 20;   // 20 m/s in the narrow pipe
    const double rho = kAtm / (287.0 * T);
    for (int dir = 0; dir < 2; ++dir) {
        // dir 0: 38 -> 50 mm (the flow expands), dir 1: 50 -> 38 mm (it contracts).
        const float dIn = dir ? 50.0f : 38.0f, dOut = dir ? 38.0f : 50.0f;
        char in[64], out[64];
        std::snprintf(in, sizeof in, "pipe = port1 j 0.5 %.0f", dIn);
        std::snprintf(out, sizeof out, "pipe = j tail 0.5 %.0f", dOut);
        Network n = Make({in, "step = j", out, "open = tail 0 0 0"}, 1, 0.0f, T);
        const Pipe& p1 = n.Pipes()[0];
        const Pipe& p2 = n.Pipes()[1];
        const double q = u * std::min(p1.area, p2.area);
        for (int s = 0; s < (int)kFs; ++s) {
            n.Arrive();
            n.SetPortOut(0, n.PortIncoming(0) + (float)q / p1.Y());
            n.Scatter();
        }
        n.SetGas(T, T, 1.0f, kAtm, 1.4f);
        // The theory: the Bernoulli change of section plus the loss, as the joint's k.
        const double au = p1.area, ad = p2.area, r = std::min(au, ad) / std::max(au, ad);
        const double loss = ad > au ? (1 - r) * (1 - r) / (au * au) : 0.5 * (1 - r) / (ad * ad);
        const double k = 0.5 * rho * (1.0 / (ad * ad) - 1.0 / (au * au) + loss);
        const double want = k * q * q;   // the static pressure drop from the upstream to the downstream side
        const double got = p1.pmT - p2.pmT;
        Check(std::fabs(got / want - 1) < 0.05, "%.1f Pa (theory %.1f Pa)", got, want,
              dir ? "step 50 -> 38 mm, steady flow: the contraction's static drop" :
                    "step 38 -> 50 mm, steady flow: the expansion's pressure recovery");
    }
}

// A big pulse through a lossy three-way junction (exit K 1, entry K 0.5): the flows balance every sample.
void LossyJunctionBalance()
{
    Network n = Make({"pipe = port1 j 0.5 40", "loss = j 1.0 0.5", "pipe = j a 1.0 50", "closed = a", "pipe = j b 0.7 30", "open = b 0 0 0"},
                     1, 0.0f, 600.0f);
    double worst = 0, peak = 0;
    for (int s = 0; s < 4000; ++s) {
        n.Arrive();
        float pulse = s < 200 ? 4e4f * std::sin(kPiD * s / 200.0) : 0.0f;   // 40 kPa half sine
        n.SetPortOut(0, n.PortIncoming(0) + pulse);
        n.Scatter();
        int j = n.Pipes()[0].b;
        float pRef = n.Pipes()[n.Nodes()[j].pipes[0]].pm;
        double sum = 0, mag = 0;
        for (int k : n.Nodes()[j].pipes) {
            const Pipe& p = n.Pipes()[k];
            double in = p.a == j ? p.inA : p.inB, out = p.a == j ? p.outA : p.outB;
            sum += p.Y(pRef) * (in - out); mag = std::max(mag, std::fabs(p.Y(pRef) * (in - out)));
        }
        worst = std::max(worst, std::fabs(sum)); peak = std::max(peak, mag);
    }
    Check(worst / peak < 1e-4, "%.2g of the peak flow (want < %.0g)", worst / peak, 1e-4, "lossy junction: flows balance every sample");
}

// A pulse from ~1050 K gas onto ~510 K gas, same area, same mean pressure: the junction keeps p' and the volume
// velocity, so it reflects (Y1 - Y2) / (Y1 + Y2), Y = A / (rho c) ~ sqrt(T): +0.18 here (A / c weights: -0.18).
void HotColdReflection()
{
    Network n;
    std::string err;
    if (!n.Parse({"pipe = port1 j 0.5 40", "pipe = j far 8.0 40", "closed = far"}, 1, err)) { std::printf("FAIL  parse: %s\n", err.c_str()); ++g_fail; return; }
    n.Build(kFs, 300.0f, 0.0f);
    n.SetGas(1200.0f, 500.0f, 1.0f, kAtm, 1.4f);
    const Pipe& a = n.Pipes()[0];
    const Pipe& b = n.Pipes()[1];
    std::vector<float> back;
    for (int s = 0; s < 400; ++s) {
        n.Arrive();
        back.push_back(n.PortIncoming(0));
        n.SetPortOut(0, s == 0 ? 1.0f : 0.0f);
        n.Scatter();
    }
    int arrive = (int)std::lround(2 * 0.5 / a.c * kFs);
    float sum = 0;
    for (int s = arrive - 3; s <= arrive + 3; ++s) sum += back[s];
    double want = (a.Y() - b.Y()) / (a.Y() + b.Y());
    std::printf("      %.0f K onto %.0f K\n", a.c * a.c / (1.4 * 287), b.c * b.c / (1.4 * 287));
    Check(want > 0.1 && std::fabs(sum - want) < 0.01, "%.4f (theory %.4f)", sum, want, "hot onto cold gas: reflection at the interface");
}

void PipeResonance()
{
    // port1 shut (rigid) -> 1 m pipe -> open end: f1 = c / (4 (L + 0.6133 a)).
    const float T = 300, L = 1.0f, d = 0.04f;
    Network n = Make({"pipe = port1 tail 1.0 40", "open = tail 0 0 0"}, 1, 0.0f, T);
    float c = std::sqrt(1.4f * 287.0f * T);
    std::vector<float> q;
    for (int s = 0; s < (int)kFs; ++s) {
        n.Arrive();
        float in = n.PortIncoming(0);
        n.SetPortOut(0, in + (s == 0 ? 1.0f : 0.0f));   // rigid end, plus one impulse
        n.Scatter();
        q.push_back(n.Nodes()[1].q);
    }
    double want = c / (4.0 * (L + 0.6133 * 0.5 * d));
    double got = Peak(q, 0.7 * want, 1.3 * want);
    Check(std::fabs(got / want - 1) < 0.003, "%.2f Hz (theory %.2f Hz)", got, want, "closed-open pipe f1, no wall loss");
}

void JunctionReflection()
{
    // Absorbing port -> 0.5 m of 40 mm -> step to 60 mm -> 0.5 m -> absorbing end (an open end far away is not
    // absorbing, so close with a long pipe and stop before its echo returns).
    const float T = 300;
    Network n = Make({"pipe = port1 j 0.5 40", "pipe = j far 5.0 60", "closed = far"}, 1, 0.0f, T);
    float c = std::sqrt(1.4f * 287.0f * T);
    std::vector<float> back;
    for (int s = 0; s < 400; ++s) {
        n.Arrive();
        back.push_back(n.PortIncoming(0));
        n.SetPortOut(0, s == 0 ? 1.0f : 0.0f);   // anechoic port: nothing reflects there
        n.Scatter();
    }
    int arrive = (int)std::lround(2 * 0.5 / c * kFs);
    float sum = 0;
    for (int s = arrive - 3; s <= arrive + 3; ++s) sum += back[s];   // the fractional delay spreads the impulse
    double y1 = 0.04 * 0.04, y2 = 0.06 * 0.06;
    double want = (y1 - y2) / (y1 + y2);
    Check(std::fabs(sum - want) < 0.01, "%.4f (theory %.4f)", sum, want, "area step 40 -> 60 mm reflection at 2L/c");
}

void JunctionSource()
{
    // A volume-velocity impulse q at a junction (the throttle node) raises its pressure by q / sum(Y) and sends
    // that wave into every pipe: it reaches the anechoic port 0.5 m away at L/c.
    const float T = 300;
    Network n = Make({"pipe = port1 j 0.5 40", "pipe = j far 5.0 60", "closed = far", "throttle = j"}, 1, 0.0f, T);
    float c = std::sqrt(1.4f * 287.0f * T), rho = kAtm / (287.0f * T);
    const float q = 1e-3f;
    std::vector<float> arr;
    for (int s = 0; s < 200; ++s) {
        n.Arrive();
        arr.push_back(n.PortIncoming(0));
        n.SetPortOut(0, 0.0f);
        n.Nodes()[n.Throttle()].qSrc = s == 0 ? q : 0.0f;
        n.Scatter();
    }
    int arrive = (int)std::lround(0.5 / c * kFs);
    float sum = 0;
    for (int s = arrive - 3; s <= arrive + 4; ++s) sum += arr[s];
    double sy = (0.25 * 3.14159265 * (0.04 * 0.04 + 0.06 * 0.06)) / (rho * c);
    Check(std::fabs(sum / (q / sy) - 1) < 0.01, "%.3f Pa (theory %.3f Pa)", sum, q / sy, "source at a junction: p = q / sum(Y)");
}

void Helmholtz()
{
    // Weakly driven 2 L volume with a 0.1 m x 30 mm neck to the open air: f = c / (2 pi) sqrt(A / (V Leff)),
    // Leff = L + 0.6133 a (outer end; the waveguide neck joins the volume with no inner end correction).
    const float T = 300;
    Network n = Make({"pipe = port1 box 0.3 5", "volume = box 2", "pipe = box mouth 0.1 30", "open = mouth 0 0 0"}, 1, 0.0f, T);
    float c = std::sqrt(1.4f * 287.0f * T);
    std::vector<float> q;
    for (int s = 0; s < (int)kFs / 2; ++s) {
        n.Arrive();
        n.SetPortOut(0, s == 0 ? 1.0f : 0.0f);
        n.Scatter();
        for (const Node& nd : n.Nodes()) if (nd.kind == NodeKind::Open) q.push_back(nd.q);
    }
    double A = 0.25 * kPiD * 0.03 * 0.03, V = 2e-3, Leff = 0.1 + 0.6133 * 0.015;
    double want = c / (2 * kPiD) * std::sqrt(A / (V * Leff));
    double got = Peak(q, 0.5 * want, 1.5 * want);
    Check(std::fabs(got / want - 1) < 0.05, "%.1f Hz (lumped theory %.1f Hz)", got, want, "Helmholtz resonator, 2 L, 0.1 m x 30 mm neck");
}

void MotoredCylinder()
{
    es::Preset P;
    P.bore = 0.086f; P.stroke = 0.086f; P.conrod = 0.145f; P.compressionRatio = 10.0f;
    P.exhaustValveDiam = 0; P.intakeValveDiam = 0;   // valves never open
    Geometry g;
    g.Build(P);
    P.wallTempK = 300;   // walls at the charge temperature: heat can only leave the gas
    for (float hx : {0.0f, 1.0f}) {
        P.heatTransfer = hx;
        Cylinder cy;
        cy.V = Geometry::At(g.vol, 180.0f);
        cy.T = 300; cy.p = kAtm; cy.m = cy.p * cy.V / (kR * cy.T);
        cy.fire = false;
        cy.pr = cy.p; cy.Vr = cy.V; cy.Tr = cy.T;
        Port e, in;
        const float rpm = 3000, dt = 1.0f / kFs;
        float th = 180.0f, pmax = 0, work = 0;
        cy.thPrev = th;
        int n = (int)(720.0f / (rpm / 60.0f * 360.0f * dt));   // one 720 deg cycle
        for (int s = 0; s < n; ++s) {
            th += rpm / 60.0f * 360.0f * dt;
            if (th >= 720.0f) th -= 720.0f;
            float V0 = cy.V, p0 = cy.p;
            cy.Step(g, P, th, rpm, dt, e, in);
            pmax = std::max(pmax, cy.p);
            work += 0.5f * (p0 + cy.p) * (cy.V - V0);
        }
        double adiabatic = kAtm * std::pow(Geometry::At(g.vol, 180.0f) / Geometry::At(g.vol, 0.0f), kGamma);
        if (hx == 0) {
            Check(std::fabs(pmax / adiabatic - 1) < 0.01, "%.0f Pa (adiabatic %.0f Pa)", pmax, adiabatic, "motored peak pressure, no heat transfer");
            Check(std::fabs(work) < 0.5, "%.3f J (want %.0f)", work, 0, "motored cycle work, no heat transfer");
        } else {
            double r = pmax / adiabatic;
            double cr = Geometry::At(g.vol, 180.0f) / Geometry::At(g.vol, 0.0f);
            std::printf("      effective polytropic exponent %.3f (gamma %.2f)\n", std::log(pmax / kAtm) / std::log(cr), kGamma);
            Check(r > 0.85 && r < 0.995, "%.3f x adiabatic (want %.2f..0.995)", r, 0.85, "motored peak pressure, Woschni");
            Check(work < -0.5, "%.2f J (want < %.1f)", work, -0.5, "motored cycle work, Woschni (heat lost to the walls)");
        }
    }
}

// Engine silent (no valve flow, no open ends, no impacts): what is left is the road layer. Mono and dry, so the
// level is the road noise's direct sound alone.
es::Preset SilentCar()
{
    es::Preset P;
    P.exhaustValveDiam = 0; P.intakeValveDiam = 0;
    P.jetNoise = 0; P.valvetrainPa = 0; P.windNoiseDb = -100; P.gearboxPa = 0; P.gearboxCabinPa = 0; P.fullScaleDb = 110;
    P.stereoWidth = 0; P.outsideReverbM = 0;
    P.network.clear();
    for (const char* sec : {"network.exhaust", "network.intake"})
        for (int c = 1; c <= P.cylinders(); ++c) {
            std::string j = "j" + std::to_string(c);
            P.network.push_back({sec, "pipe = port" + std::to_string(c) + " " + j + " 0.5 40"});
            P.network.push_back({sec, "open = " + j + " 0 0 0"});   // valves shut: nothing to radiate
        }
    return P;
}

void RoadLayer()
{
    // At 70 km/h the CNOSSOS speed term is zero, so the four tyres together emit sum 10^(A_R / 10) pW, heard from
    // between them (x 0.125 m, 5 cm up); a listener 7.5 m to the side and 1.2 m up, on the half space above the
    // road, hears p^2 = W rho c / (2 pi r^2).
    es::Preset P = SilentCar();
    const float A[8] = {79.7f, 85.7f, 84.5f, 90.2f, 97.3f, 93.9f, 84.1f, 74.3f};
    double W = 0;
    for (float a : A) W += 1e-12 * std::pow(10.0, a / 10.0);
    const double ly = 7.5, lz = 1.2;
    double geo = 1.2 * 343 / (2 * kPiD * (0.125 * 0.125 + ly * ly + (lz - 0.05) * (lz - 0.05)));
    double want = 10 * std::log10(W * geo / 4e-10);
    for (float kph : {70.0f, 140.0f}) {
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in;
        in.rpm = 0; in.throttle = 0; in.speedKph = kph;
        in.listenerSet = true; in.listenerX = 0; in.listenerY = (float)ly; in.listenerZ = (float)lz;
        e.setInput(in);
        e.setInteriorMix(0);
        std::vector<float> buf(2 * 480);
        double sum = 0; long cnt = 0;
        for (int b = 0; b < 300; ++b) {   // 3 s; skip the first second (speed glide, filters)
            e.render(buf.data(), 480);
            if (b < 100) continue;
            for (int k = 0; k < 480; ++k) { sum += (double)buf[2 * k] * buf[2 * k]; ++cnt; }
        }
        double pa = std::sqrt(sum / cnt) * 20e-6 * std::pow(10.0, 110 / 20.0);
        double got = 20 * std::log10(pa / 20e-6);
        if (kph == 70.0f) {
            Check(std::fabs(got - want) < 0.5, "%.2f dB SPL (CNOSSOS %.2f dB)", got, want, "rolling noise at 70 km/h, 7.5 m to the side");
        } else {
            const float B[8] = {30.0f, 41.5f, 38.9f, 25.7f, 32.5f, 37.2f, 39.0f, 40.0f};
            double W2 = 0;
            for (int i = 0; i < 8; ++i) W2 += 1e-12 * std::pow(10.0, (A[i] + B[i] * std::log10(2.0)) / 10.0);
            double want2 = 10 * std::log10(W2 * geo / 4e-10);
            Check(std::fabs(got - want2) < 0.5, "%.2f dB SPL (CNOSSOS %.2f dB)", got, want2, "rolling noise at 140 km/h");
        }
    }
}

// The road layer comes from the car: a listener 100 m off hears it the travel time after it starts, and the mic
// facing the car hears more of it (the outside mics' sub-cardioid pattern).
void RoadPath()
{
    auto render = [](float ly, float width, float seconds, std::vector<float>& l, std::vector<float>& r) {
        es::Preset P = SilentCar();
        P.stereoWidth = width;
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim quiet; quiet.mech = 0;   // the turning engine still shakes
        e.setMixTrim(quiet);
        es::EngineInput in;
        in.rpm = 0; in.throttle = 0; in.speedKph = 100;
        in.listenerSet = true; in.listenerX = 0.125f; in.listenerY = ly; in.listenerZ = 1.2f; in.listenerJump = true;
        e.setInput(in);
        e.setInteriorMix(0);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < (int)(seconds * 100); ++b) {
            e.render(buf.data(), 480);
            for (int k = 0; k < 480; ++k) { l.push_back(buf[2 * k]); r.push_back(buf[2 * k + 1]); }
        }
    };
    std::vector<float> l, r;
    render(-100, 0, 0.6f, l, r);
    double ss = 0;
    for (size_t k = l.size() / 2 + 2400; k < l.size(); ++k) ss += (double)l[k] * l[k];   // the last 0.25 s
    const float thr = 0.1f * (float)std::sqrt(ss / (l.size() / 2 - 2400));
    size_t on = 0;
    while (on < l.size() && std::fabs(l[on]) < thr) ++on;
    double want = std::sqrt(100.0 * 100 + 1.15 * 1.15) / 343 * 1000;
    Check(on / 48.0 >= want && on / 48.0 < want + 20, "%.1f ms (travel time %.1f ms)", on / 48.0, want, "road layer: heard 100 m off after its travel time");
    // 20 m to the car's right, facing forward: the car is on the listener's left.
    l.clear(); r.clear();
    render(-20, 1.0f, 1.5f, l, r);
    double sl = 0, sr = 0;
    for (size_t k = l.size() / 3; k < l.size(); ++k) { sl += (double)l[k] * l[k]; sr += (double)r[k] * r[k]; }
    double db = 10 * std::log10(sl / sr);
    Check(db > 3 && db < 9, "%.1f dB (want %.0f..9)", db, 3, "road layer: the mic facing the car hears more of it");
}

void InCar()
{
    // The same silent engine, heard at the driver's head (interior mix 1): the tyres' pressure at the head,
    // through the body (mass law, 0 dB at 10^(47/20) / m, in parallel with the leaks) into the diffuse cabin,
    // p_in^2 = p_out^2 tau S / A, summed over the octave bands at 70 km/h.
    es::Preset P;
    P.exhaustValveDiam = 0; P.intakeValveDiam = 0;
    P.jetNoise = 0; P.valvetrainPa = 0; P.windNoiseDb = -100; P.gearboxPa = 0; P.gearboxCabinPa = 0; P.fullScaleDb = 110; P.structurePa = 0; P.cabinFullScaleDb = 110;
    P.network.clear();
    for (const char* sec : {"network.exhaust", "network.intake"})
        for (int c = 1; c <= P.cylinders(); ++c) {
            std::string j = "j" + std::to_string(c);
            P.network.push_back({sec, "pipe = port" + std::to_string(c) + " " + j + " 0.5 40"});
            P.network.push_back({sec, "open = " + j + " 0 0 0"});   // valves shut: nothing to radiate
        }
    const float A[8] = {79.7f, 85.7f, 84.5f, 90.2f, 97.3f, 93.9f, 84.1f, 74.3f};
    const double fc[8] = {63, 125, 250, 500, 1000, 2000, 4000, 8000};
    const double wx[2] = {1.4, -1.15}, wy = 0.72;
    double geo = 0;
    for (double x : wx)
        for (double y : {wy, -wy}) geo += 0.25 * 1.2 * 343 / (2 * kPiD * (x * x + (y - P.driverY) * (y - P.driverY) + 1.0));
    double L = P.cabinLength, W = P.cabinWidth, H = P.cabinHeight;
    double sa = 2 * (L * W + L * H + W * H) / (0.161 * L * W * H / P.cabinRT60);
    double f0 = std::pow(10.0, 47.0 / 20.0) / P.panelMass, leak = std::pow(10.0, -P.cabinLeakDb / 20.0);
    double p2 = 0;
    for (int b = 0; b < 8; ++b) {
        std::complex<double> t = 1.0 / std::complex<double>(1.0, fc[b] / f0) + leak;
        p2 += 1e-12 * std::pow(10.0, A[b] / 10.0) * geo * sa * std::norm(t);
    }
    double want = 10 * std::log10(p2 / 4e-10);
    Engine e(48000);
    e.setPreset(P);
    es::EngineInput in;
    in.rpm = 0; in.throttle = 0; in.speedKph = 70;
    e.setInput(in);
    e.setInteriorMix(1);
    std::vector<float> buf(2 * 480);
    double sum = 0; long cnt = 0;
    for (int b = 0; b < 300; ++b) {
        e.render(buf.data(), 480);
        if (b < 100) continue;
        for (int k = 0; k < 480; ++k) { sum += (double)buf[2 * k] * buf[2 * k]; ++cnt; }
    }
    double got = 20 * std::log10(std::sqrt(sum / cnt) * std::pow(10.0, 110 / 20.0));
    Check(std::fabs(got - want) < 1.5, "%.2f dB SPL (mass law + leaks %.2f dB)", got, want, "rolling noise in the cabin at 70 km/h");
}

// Look-ahead limiter: bangs up to 5x full scale over noise come out under the ceiling; a signal under it comes
// out untouched, only delayed.
void PeakLimiter()
{
    Limiter lim;
    lim.Set(48000);
    es::ac::Rng r;
    float worst = 0;
    for (int k = 0; k < 96000; ++k) {
        float x = 0.3f * r.Gauss();
        if (r.Uni() < 0.002f) x = (r.Uni() < 0.5f ? -1.0f : 1.0f) * (2.0f + 3.0f * r.Uni());   // a bang every ~10 ms
        worst = std::max(worst, std::fabs(lim.Run(x)));
    }
    Check(worst <= 0.9661f, "%.4f (ceiling %.4f)", worst, 0.966, "limiter: peaks up to 5x full scale");
    lim.Set(48000);
    std::vector<float> in(4800);
    double err = 0;
    for (int k = 0; k < (int)in.size(); ++k) {
        in[k] = 0.9f * std::sin(0.01f * k);
        float y = lim.Run(in[k]);
        if (k >= lim.Delay()) err = std::max(err, (double)std::fabs(y - in[k - lim.Delay()]));
    }
    Check(err == 0, "max difference %.2g (want %.0f)", err, 0, "limiter: a signal under the ceiling passes untouched");
}

// Correlation coefficient of x and y in a third-octave band around fc (RBJ band-pass, Q 4.3): their coherence
// there, as Cook et al. measured it.
double BandCorr(const std::vector<float>& x, const std::vector<float>& y, float fc, int skip)
{
    es::ac::BandPass bx, by;
    bx.Set(fc, 4.3f, kFs); by.Set(fc, 4.3f, kFs);
    double xy = 0, xx = 0, yy = 0;
    for (size_t k = 0; k < x.size(); ++k) {
        double a = bx.Run(x[k]), b = by.Run(y[k]);
        if ((int)k < skip) continue;
        xy += a * b; xx += a * a; yy += b * b;
    }
    return xy / std::sqrt(xx * yy + 1e-30);
}

// Cabin field: white noise in, the level out of each channel unchanged; the late field decaying at cabinRT60;
// the same at both mics in the pressure chamber below the Schroeder frequency fS, the diffuse-field coherence
// sin(kd) / (kd) above it: together 1 / (1 + (f / fS)^2) + sin(kd) / (kd) (f / fS)^2 / (1 + (f / fS)^2).
// A 0.15 s field has only a few independent modes per third octave, so one band's coherence scatters by
// ~0.2 around that, in a real cabin too: the check is the mean over the bands where kd <= 2 (the model follows
// the diffuse field there) and over those far above, where both are ~0.
void CabinField()
{
    const float L = 1.9f, W = 1.4f, H = 1.1f, rt = 0.15f;
    for (float d : {0.044f, 0.175f}) {
        Cabin c;
        c.Set(kFs, L, W, H, rt, d);
        es::ac::Rng r;
        const int n = 20 * (int)kFs;
        std::vector<float> l(n), rr(n);
        double in = 0, el = 0, er = 0;
        for (int k = 0; k < n; ++k) {
            float x = r.Gauss();
            c.Run(x, l[k], rr[k]);
            if (k < (int)kFs) continue;
            in += (double)x * x; el += (double)l[k] * l[k]; er += (double)rr[k] * rr[k];
        }
        if (d < 0.1f) {
            double db = 10 * std::log10(std::max(el, er) / in), db2 = 10 * std::log10(std::min(el, er) / in);
            Check(std::fabs(db) < 0.3 && std::fabs(db2) < 0.3, "%+.2f / %+.2f dB", db, db2, "cabin field: white noise level, left / right");
            double lo = BandCorr(l, rr, 150, (int)kFs);
            Check(lo > 0.98, "%.3f (want > %.2f)", lo, 0.98, "cabin field: L/R coherence at 150 Hz (pressure chamber)");
        }
        double bias = 0, err = 0;
        int nb = 0;
        for (int i = -4; i <= 10; ++i) {   // third octaves 400 Hz - 10 kHz
            double f = 1000 * std::pow(2.0, i / 3.0), kd = 2 * kPiD * f * d / 343;
            if (kd > 2 && kd < 6) continue;
            double fs2 = (f / c.Schroeder()) * (f / c.Schroeder()), s = fs2 / (1 + fs2);
            double want = (1 - s) + s * std::sin(kd) / kd, got = BandCorr(l, rr, (float)f, (int)kFs);
            bias += got - want; err += std::fabs(got - want); ++nb;
        }
        bias /= nb; err /= nb;
        char what[96];
        std::snprintf(what, sizeof(what), "cabin field: L/R coherence, mics %.0f mm apart, %d third octaves", d * 1000, nb);
        Check(std::fabs(bias) < 0.05 && err < 0.12, "mean error %+.3f, mean |error| %.3f", bias, err, what);
    }
    // Decay: Schroeder backward integration of the impulse response, T60 from -5 to -25 dB.
    Cabin c;
    c.Set(kFs, L, W, H, rt, 0.044f);
    std::vector<double> e(int(0.6f * kFs));
    for (size_t k = 0; k < e.size(); ++k) {
        float a, b;
        c.Run(k == 0 ? 1.0f : 0.0f, a, b);
        e[k] = (double)a * a;
    }
    for (int k = (int)e.size() - 2; k >= 0; --k) e[k] += e[k + 1];
    int k5 = 0, k25 = 0;
    while (k5 < (int)e.size() && 10 * std::log10(e[k5] / e[0]) > -5) ++k5;
    k25 = k5;
    while (k25 < (int)e.size() && 10 * std::log10(e[k25] / e[0]) > -25) ++k25;
    double t60 = 3.0 * (k25 - k5) / kFs;
    Check(std::fabs(t60 / rt - 1) < 0.15, "%.3f s (cabinRT60 %.3f s)", t60, rt, "cabin field: reverberation time");
    Cabin m;
    m.Set(kFs, L, W, H, rt, 0.0f);
    es::ac::Rng r;
    double diff = 0;
    for (int k = 0; k < 48000; ++k) { float a, b; m.Run(r.Gauss(), a, b); diff = std::max(diff, (double)std::fabs(a - b)); }
    Check(diff == 0, "max difference %.2g (want %.0f)", diff, 0, "cabin field: stereoWidth 0 is mono");
    // cabinReflections: half the field keeps the level; none is dry, the same at both mics.
    for (float wet : {0.5f, 0.0f}) {
        Cabin w;
        w.Set(kFs, L, W, H, rt, 0.044f, wet);
        double in = 0, el = 0, er = 0, d = 0;
        for (int k = 0; k < 10 * (int)kFs; ++k) {
            float x = r.Gauss(), a, b;
            w.Run(x, a, b);
            d = std::max(d, (double)std::fabs(a - b));
            if (k < (int)kFs) continue;
            in += (double)x * x; el += (double)a * a; er += (double)b * b;
        }
        double db = 10 * std::log10(el / in), db2 = 10 * std::log10(er / in);
        if (wet > 0) Check(std::fabs(db) < 0.3 && std::fabs(db2) < 0.3, "%+.2f / %+.2f dB", db, db2, "cabin field: half wet, white noise level");
        else Check(d < 1e-6 && std::fabs(db) < 0.1, "%+.2f dB, L - R %.2g", db, d, "cabin field: dry is the input, mono");
    }
}

// Outside stereo: a tailpipe 5 m to the listener's left (the listener on the car's right, facing forward)
// reaches the left mic first, by the mic spacing / c;
// facing the other way swaps them; stereoWidth 0 is mono.
void OutsideStereo()
{
    es::Preset P;
    P.network.clear();
    for (int c = 1; c <= P.cylinders(); ++c) {
        P.network.push_back({"network.exhaust", "pipe = port" + std::to_string(c) + " col 0.45 35"});
        P.network.push_back({"network.intake", "pipe = port" + std::to_string(c) + " plen 0.25 36"});
    }
    P.network.push_back({"network.exhaust", "pipe = col tail 2.5 50"});
    P.network.push_back({"network.exhaust", "open = tail -2.0 0.0 0.3"});
    P.network.push_back({"network.intake", "pipe = plen mouth 0.4 60"});
    P.network.push_back({"network.intake", "open = mouth -2.0 0.0 0.3"});   // at the tailpipe: still one point source
    P.valvetrainPa = 0; P.windNoiseDb = -100; P.roadNoiseDb = -100;
    auto render = [&](float width, float yawDeg, std::vector<float>& l, std::vector<float>& r) {
        es::Preset Q = P;
        Q.stereoWidth = width;
        Q.outsideReverbM = width > 0 ? 0.0f : 8.0f;   // the lags are the direct sound's; mono holds with the field on too
        Engine e(48000);
        e.setPreset(Q);
        es::EngineInput in;
        in.rpm = 3000; in.throttle = 1; in.speedKph = 0; in.active = true;
        in.listenerSet = true; in.listenerX = -2.0f; in.listenerY = -5.0f; in.listenerZ = 0.3f; in.listenerYawDeg = yawDeg;
        e.setInput(in);
        e.setInteriorMix(0);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < 200; ++b) {
            e.render(buf.data(), 480);
            if (b < 100) continue;
            for (int k = 0; k < 480; ++k) { l.push_back(buf[2 * k]); r.push_back(buf[2 * k + 1]); }
        }
    };
    // Lag of r behind l (samples, parabolic peak of the cross-correlation over +-40).
    auto lag = [](const std::vector<float>& l, const std::vector<float>& r) {
        double best = -1e30, c[81];
        int bi = 0;
        for (int d = -40; d <= 40; ++d) {
            double s = 0;
            for (size_t k = 40; k + 40 < l.size(); ++k) s += (double)l[k] * r[k + d];
            c[d + 40] = s;
            if (s > best) { best = s; bi = d; }
        }
        int i = bi + 40;
        double a = c[std::max(i - 1, 0)], b = c[i], cc = c[std::min(i + 1, 80)];
        return bi + 0.5 * (a - cc) / (a - 2 * b + cc);
    };
    double want = 0.175 / 343.0 * 48000;   // the source is straight to the side
    std::vector<float> l, r;
    render(1.0f, 0.0f, l, r);
    double got = lag(l, r);
    Check(std::fabs(got - want) < 1.0, "%.2f samples (spacing / c %.2f)", got, want, "outside: a source on the left reaches the left mic first");
    {   // sub-cardioids aimed 55 deg either side: 90 deg left is 35 deg off the left mic's axis, 145 off the right's
        double sl = 0, sr = 0;
        for (size_t k = 0; k < l.size(); ++k) { sl += (double)l[k] * l[k]; sr += (double)r[k] * r[k]; }
        const double c35 = std::cos(35 * kPiD / 180), c145 = std::cos(145 * kPiD / 180);
        double db = 10 * std::log10(sl / sr);
        double wantDb = 20 * std::log10((0.7 + 0.3 * c35) / (0.7 + 0.3 * c145) * (5 + 0.0875) / (5 - 0.0875));   // and the left mic is nearer
        Check(std::fabs(db - wantDb) < 0.5, "%.2f dB (want %.2f)", db, wantDb, "outside: a source on the left is louder on the left mic");
    }
    l.clear(); r.clear();
    render(1.0f, 180.0f, l, r);
    got = lag(l, r);
    Check(std::fabs(got + want) < 1.0, "%.2f samples (want %.2f)", got, -want, "outside: facing back, it reaches the right mic first");
    l.clear(); r.clear();
    render(0.0f, 0.0f, l, r);
    double diff = 0;
    for (size_t k = 0; k < l.size(); ++k) diff = std::max(diff, (double)std::fabs(l[k] - r[k]));
    Check(diff == 0, "max difference %.2g (want %.0f)", diff, 0, "outside: stereoWidth 0 is mono");
    // The outdoor field: dry, doubling the distance loses 6 dB; well past the critical distance the field's level
    // doesn't depend on where the listener stands.
    auto level = [&](float reverbM, float x, float nearer = 1) {
        es::Preset Q = P;
        Q.outsideReverbM = reverbM;
        Engine e(48000);
        e.setPreset(Q);
        es::EngineInput in;
        in.rpm = 3000; in.throttle = 1; in.speedKph = 0; in.active = true;
        in.listenerSet = true; in.listenerX = x; in.listenerY = 0; in.listenerZ = 0.3f; in.listenerJump = true;
        in.listenerNearer = nearer;
        e.setInput(in);
        e.setInteriorMix(0);
        std::vector<float> buf(2 * 480);
        double sum = 0;
        long cnt = 0;
        for (int b = 0; b < 500; ++b) {
            e.render(buf.data(), 480);
            if (b < 300) continue;
            for (float s : buf) { sum += (double)s * s; ++cnt; }
        }
        return 10 * std::log10(sum / cnt + 1e-30);
    };
    double dry = level(0, -102) - level(0, -202);
    Check(std::fabs(dry - 6) < 1, "%.2f dB (want %.0f)", dry, 6, "outside: dry, twice as far is 6 dB down");
    double wet = level(5, -102) - level(5, -202);
    Check(std::fabs(wet) < 1, "%.2f dB (want %.0f)", wet, 0, "outside: past the critical distance the field keeps its level");
    double over = level(5, -102) - level(0, -102);
    Check(over > 10, "%.1f dB (want > %.0f)", over, 10, "outside: 100 m away, the field stands over the direct sound");
    // listenerNearer (replays' trackside cameras): past 5 m the direct sound as from 5 m + nearer x the rest, the
    // field as it was; a listener within 5 m of the car (chase, bumper, bonnet) is left where it is.
    double nearDry = level(0, -102, 0.5f) - level(0, -102);
    double wantDry = 20 * std::log10(100.0 / (5 + 0.5 * 95));
    Check(std::fabs(nearDry - wantDry) < 1, "%.2f dB (want %.2f)", nearDry, wantDry, "outside: listenerNearer 0.5 at 100 m");
    double nearWet = level(5, -102, 0.5f) - level(5, -102);
    Check(nearWet > 0 && nearWet < 1.5, "%.2f dB (want 0..1.5)", nearWet, 0, "outside: listenerNearer leaves the field's level");
    double nearClose = level(0, -6, 0.25f) - level(0, -6);
    Check(std::fabs(nearClose) < 0.3, "%.2f dB (want %.0f)", nearClose, 0, "outside: listenerNearer leaves a listener 4 m off where it is");
    double nearMid = level(0, -42, 0.25f) - level(0, -42);
    double wantMid = 20 * std::log10(40.0 / (5 + 0.25 * 35));
    Check(std::fabs(nearMid - wantMid) < 1, "%.2f dB (want %.2f)", nearMid, wantMid, "outside: listenerNearer 0.25 at 40 m");
    // On the outdoor room's size the reverberators decay at the time asked for.
    {
        const float rt = 0.8f;
        Cabin c;
        c.Set(48000, 30, 20, 10, rt, 0.5f);
        std::vector<double> e((size_t)(2.5f * rt * 48000));
        for (size_t k = 0; k < e.size(); ++k) {
            float a, b;
            c.Run(k == 0 ? 1.0f : 0.0f, a, b);
            e[k] = (double)a * a + (double)b * b;
        }
        for (size_t k = e.size() - 1; k > 0; --k) e[k - 1] += e[k];
        size_t k5 = 0;
        while (k5 < e.size() && e[k5] > e[0] * 0.3162) ++k5;
        size_t k25 = k5;
        while (k25 < e.size() && e[k25] > e[0] * 0.003162) ++k25;
        double t60 = 3.0 * (double)(k25 - k5) / 48000;
        Check(std::fabs(t60 / rt - 1) < 0.2, "%.3f s (outsideRT60 %.3f s)", t60, rt, "outdoor field: reverberation time");
    }
}

// outsideLowpassHz: a second-order Butterworth on what the outside mics hear. With the flow noises off the engine plays
// the same draws either way, so a band's level difference is the filter's: -0.05 dB at 2 kHz and -16 dB at 12.5 kHz
// for a 6 kHz corner (bilinear: -13 dB analog, steeper towards Nyquist); the High cut trim at 0.5 puts the corner at 3 kHz (-25 dB at 12.5 kHz).
void HighCut()
{
    es::Preset P;
    P.network.clear();
    for (int c = 1; c <= P.cylinders(); ++c) {
        P.network.push_back({"network.exhaust", "pipe = port" + std::to_string(c) + " col 0.45 35"});
        P.network.push_back({"network.intake", "pipe = port" + std::to_string(c) + " plen 0.25 36"});
    }
    P.network.push_back({"network.exhaust", "pipe = col tail 2.5 50"});
    P.network.push_back({"network.exhaust", "open = tail -2.0 0.0 0.3"});
    P.network.push_back({"network.intake", "pipe = plen mouth 0.4 60"});
    P.network.push_back({"network.intake", "open = mouth -2.0 0.0 0.3"});
    P.valvetrainPa = 0; P.windNoiseDb = -100; P.roadNoiseDb = -100; P.jetNoise = 0; P.junctionNoise = 0; P.throttleJetK = 0;
    P.gearboxPa = 0; P.gearboxCabinPa = 0; P.outsideReverbM = 0;
    auto bands = [&](float lowpass, float cut, double out[2]) {
        es::Preset Q = P;
        Q.outsideLowpassHz = lowpass;
        Engine e(48000);
        e.setPreset(Q);
        es::MixTrim t;
        t.highCut = cut;
        e.setMixTrim(t);
        es::EngineInput in;
        in.rpm = 6000; in.throttle = 1; in.speedKph = 0; in.active = true;
        e.setInput(in);
        e.setInteriorMix(0);
        es::ac::BandPass lo[4], hi[4];   // four sections in series: skirts steep enough that the lows don't leak in
        for (int j = 0; j < 4; ++j) { lo[j].Set(2000, 4.3f, kFs); hi[j].Set(12500, 4.3f, kFs); }
        double sl = 0, sh = 0;
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < 300; ++b) {
            e.render(buf.data(), 480);
            for (int k = 0; k < 480; ++k) {
                float a = buf[2 * k], c = buf[2 * k];
                for (int j = 0; j < 4; ++j) { a = lo[j].Run(a); c = hi[j].Run(c); }
                if (b >= 100) { sl += (double)a * a; sh += (double)c * c; }
            }
        }
        out[0] = 10 * std::log10(sl + 1e-30); out[1] = 10 * std::log10(sh + 1e-30);
    };
    double off[2], on[2], half[2];
    bands(0, 1, off);
    bands(6000, 1, on);
    bands(6000, 0.5f, half);
    Check(std::fabs(on[0] - off[0]) < 0.5, "%+.2f dB (want %.0f)", on[0] - off[0], 0, "high cut 6 kHz: the 2 kHz third");
    Check(on[1] - off[1] < -13 && on[1] - off[1] > -19, "%+.2f dB (want %.0f)", on[1] - off[1], -16, "high cut 6 kHz: the 12.5 kHz third");
    Check(half[1] - off[1] < -20, "%+.2f dB (want < %.0f)", half[1] - off[1], -20, "high cut trim 0.5: the 12.5 kHz third");
    // The driver's head is not filtered.
    auto inCar = [&](float lowpass) {
        es::Preset Q = P;
        Q.outsideLowpassHz = lowpass;
        Engine e(48000);
        e.setPreset(Q);
        es::EngineInput in;
        in.rpm = 6000; in.throttle = 1; in.speedKph = 0; in.active = true;
        e.setInput(in);
        e.setInteriorMix(1);
        std::vector<float> all, buf(2 * 480);
        for (int b = 0; b < 100; ++b) { e.render(buf.data(), 480); all.insert(all.end(), buf.begin(), buf.end()); }
        return all;
    };
    std::vector<float> a = inCar(0), b = inCar(3000);
    double worst = 0, peak = 0;
    for (size_t k = 0; k < a.size(); ++k) { worst = std::max(worst, (double)std::fabs(a[k] - b[k])); peak = std::max(peak, (double)std::fabs(a[k])); }
    Check(worst <= 1e-5 * peak, "max difference %.2g of the peak (want %.0f)", worst / peak, 0, "high cut: the in-car listener is not filtered");
}

// The plugin's threading: one thread renders while another swaps presets (good and broken) and feeds input.
// It must not crash or go non-finite, and once the last good preset is in, it plays as a single thread does.
void Threads()
{
    es::Preset good;
    good.exhaustValveDiam = 0; good.intakeValveDiam = 0;
    good.jetNoise = 0; good.valvetrainPa = 0; good.windNoiseDb = -100; good.fullScaleDb = 110;
    good.network.clear();
    for (const char* sec : {"network.exhaust", "network.intake"})
        for (int c = 1; c <= good.cylinders(); ++c) {
            std::string j = "j" + std::to_string(c);
            good.network.push_back({sec, "pipe = port" + std::to_string(c) + " " + j + " 0.5 40"});
            good.network.push_back({sec, "open = " + j + " 0 0 0"});   // valves shut: nothing to radiate
        }
    es::Preset bad = good;
    bad.network.clear();
    es::EngineInput in;
    in.rpm = 0; in.throttle = 0; in.speedKph = 70;
    in.listenerSet = true; in.listenerX = 0; in.listenerY = 7.5f; in.listenerZ = 1.2f;
    auto level = [&](Engine& e, int blocks, int skip) {
        std::vector<float> buf(2 * 480);
        double sum = 0; long cnt = 0;
        for (int b = 0; b < blocks; ++b) {
            e.render(buf.data(), 480);
            if (b < skip) continue;
            for (int k = 0; k < 480; ++k) { sum += (double)buf[2 * k] * buf[2 * k]; ++cnt; }
        }
        return std::sqrt(sum / std::max(cnt, 1L));
    };
    Engine ref(48000);
    ref.setPreset(good);
    ref.setInput(in);
    ref.setInteriorMix(0);
    double want = level(ref, 300, 100);

    Engine e(48000);
    e.setInteriorMix(0);
    std::atomic<bool> run{true};
    std::atomic<long> nonFinite{0}, blocks{0};
    std::thread audio([&] {
        std::vector<float> buf(2 * 480);
        while (run) {
            e.render(buf.data(), 480);
            for (float x : buf) if (!std::isfinite(x)) ++nonFinite;
            ++blocks;
        }
    });
    int refused = 0;
    const int swaps = g_full ? 200 : 40;   // ~80 ms each, nearly all of this test's time
    for (int i = 0; i < swaps; ++i) {
        if (i % 2) refused += !e.setPreset(bad); else e.setPreset(good);
        in.listenerX = (float)(i % 7);
        e.setInput(in);
        e.status();
    }
    in.listenerX = 0;
    e.setInput(in);
    e.setPreset(good);
    while (blocks < 50) std::this_thread::yield();
    run = false;
    audio.join();
    double got = level(e, 300, 100);
    Check(refused == swaps / 2 && e.error().empty(), "%.0f of %.0f", refused, swaps / 2, "networks without ports refused, the good one taken");
    Check(nonFinite == 0 && std::fabs(20 * std::log10(got / want)) < 0.5, "%.2f dB vs one thread, %.0f non-finite samples",
          20 * std::log10(got / want), (double)nonFinite, "presets swapped while another thread renders");
}


// A small four-cylinder engine for the whole-engine checks: runners into a collector and a tail, an intake plenum
// behind a throttle node, a turbine (bang node) and a compressor, so every control-rate path runs.
es::Preset SmallEngine()
{
    es::Preset P;
    P.jetNoise = 0; P.valvetrainPa = 0; P.windNoiseDb = -100; P.gearboxPa = 0; P.gearboxCabinPa = 0; P.roadNoiseDb = -100; P.fullScaleDb = 140;
    P.network.clear();
    for (int c = 1; c <= P.cylinders(); ++c) {
        P.network.push_back({"network.exhaust", "pipe = port" + std::to_string(c) + " coll " + std::to_string(0.40f + 0.03f * c) + " 35"});
        P.network.push_back({"network.intake", "pipe = port" + std::to_string(c) + " plenum 0.25 36"});
    }
    for (const char* l : {"pipe = coll turbine 0.15 45", "pipe = turbine turbout 0.10 38", "pipe = turbout tail 2.0 55",
                          "open = tail -2 0.3 0.3", "turbine = turbine"})
        P.network.push_back({"network.exhaust", l});
    for (const char* l : {"pipe = plenum thr 0.10 55", "pipe = thr compout 1.0 55", "pipe = compout compin 0.08 40",
                          "pipe = compin restr 0.15 55", "pipe = restr mouth 0.06 30", "open = mouth 1.5 0.3 0.5",
                          "throttle = thr", "compressor = compout"})
        P.network.push_back({"network.intake", l});
    return P;
}

// With the cylinder within 20 Pa of the pipe's rest pressure the valve solver skipped its iteration and
// reported the flow at the pipe's pressure (the whole difference across the valve) with a wave of no flow. Now the
// pipe carries exactly the mass the cylinder loses, and the flow is the root's, at every difference and direction.
void ValvePortConservation()
{
    Port pipe;   // 1 atm, 300 K, 1e-3 m^2
    const float area = 1e-3f, tc = 300;
    double worstWave = 0, worstRoot = 0;
    // The pipe's gas at the cylinder's gamma, and as the intake's air (1.4): the flow into the cylinder is the pipe gas's.
    for (float gPipe : {kGamma, 1.4f})
    for (float dp : {0.f, 0.01f, 1.f, 10.f, 20.f, 21.f, 100.f, 5000.f, 50000.f}) {
        pipe.gamma = gPipe;
        for (float sgn : {1.f, -1.f}) {
            float pc = kAtm + sgn * dp, md = 0;
            float out = ValvePort(area, pc, tc, pipe, md);
            double rho = pipe.pMean / (kR * pipe.T), z0 = rho * pipe.c / pipe.area;
            // The volume flow the wave carries: out = pb - pMean - incoming + Z0 q, with incoming 0 here.
            double qWave = (out + 0.0) / z0, qMass = md / rho;
            worstWave = std::max(worstWave, std::fabs(qWave - qMass) * z0);   // as a pressure, Pa
            // The root in double precision, by bisection: valve flow = pipe flow.
            auto mdD = [&](double pp) {
                auto phi = [](double pr, double g) {
                    const double crit = std::pow(2 / (g + 1), g / (g - 1));
                    pr = std::max(pr, crit);
                    return std::sqrt(std::max(0.0, 2 * g / (g - 1) * (std::pow(pr, 2 / g) - std::pow(pr, (g + 1) / g))));
                };
                return pc >= pp ? area * pc / std::sqrt(kR * tc) * phi(pp / pc, kGamma)
                                : -area * pp / std::sqrt(kR * pipe.T) * phi(pc / pp, gPipe);
            };
            double lo = std::min<double>(pc, kAtm), hi = std::max<double>(pc, kAtm);
            for (int i = 0; i < 200; ++i) {
                double mid = 0.5 * (lo + hi);
                (mdD(mid) / rho - (mid - kAtm) / z0 > 0 ? lo : hi) = mid;
            }
            double ref = mdD(0.5 * (lo + hi));
            // Against the exact flow function (the solver tabulates Phi / sqrt(1 - pr)); the bug was 36x at 20 Pa.
            // Under 1 Pa the root sits ~1e-10 Pa from 1 atm, at double's resolution: there an absolute bound.
            if (dp >= 1) worstRoot = std::max(worstRoot, std::fabs(md / ref - 1.0));
            else worstRoot = std::max(worstRoot, std::fabs(md - ref) / 1e-8 * 0.01);
        }
    }
    Check(worstWave < 0.05, "worst %.3g Pa between the wave's and the mass flow's port pressure (want < %.2f)", worstWave, 0.05,
          "valve port: the pipe carries the cylinder's mass flow, 0-50 kPa both ways");
    Check(worstRoot < 0.01, "worst relative error %.4f against the exact flow function (want < %.2f)", worstRoot, 0.01,
          "valve port: the flow is the root's, 0-50 kPa both ways, burned gas or air in the pipe");
}

// The crank ripple's angle law slowed the mean speed by sqrt(1 - d^2) (13% at d = 0.5). The cycle count
// over a hold must be the commanded rpm's at any depth.
void CrankRippleMeanSpeed()
{
    const float rpm = 1200;
    const int seconds = 6;
    int base = -1;
    double worst = 0;
    for (float d : {0.0f, 0.25f, 0.5f}) {
        es::Preset P = SmallEngine();
        P.idleRpm = rpm;           // full depth at this rpm
        P.crankRipple = d;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.rpm = rpm; in.throttle = 0.3f; in.active = true;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < seconds * 100; ++b) e.render(buf.data(), 480);
        int cyc = e.status().cycles0;
        if (base < 0) base = cyc;
        worst = std::max(worst, (double)std::abs(cyc - base));
    }
    Check(worst <= 1, "cycle count off by up to %.0f of %.0f (want <= 1)", worst, rpm / 120.0 * seconds,
          "crank ripple 0 / 0.25 / 0.5 keeps the commanded cycle rate");
}

// Auto spark timing put CA50 at 8 deg ATDC from the first Wiebe stage alone. The 50% point of the whole
// release must sit there, with one stage or two (including a late stage carrying most of the heat).
void TwoStageCa50()
{
    double worst = 0, worstFn = 0;
    for (float f2 : {0.0f, 0.3f, 0.8f}) {
        es::Preset P;
        P.bore = 0.086f; P.stroke = 0.086f; P.conrod = 0.145f; P.compressionRatio = 10.0f;
        P.exhaustValveDiam = 0; P.intakeValveDiam = 0; P.heatTransfer = 0;
        P.wiebe2Frac = f2; P.wiebe2StartDeg = 25; P.wiebe2Deg = 40; P.wiebe2M = 1.5f;
        const float burn = 50;
        float half = BurnHalfDeg(P, burn);
        worstFn = std::max(worstFn, (double)std::fabs(BurnFraction(P, half, burn) - 0.5f));
        Geometry g;
        g.Build(P);
        Cylinder cy;
        cy.V = Geometry::At(g.vol, 540.0f);
        cy.T = 330; cy.p = kAtm; cy.m = cy.p * cy.V / (kR * cy.T);
        cy.fire = true; cy.burn = burn; cy.fuel = 1;
        cy.spark = 8.0f - half;   // as BeginCycle sets it with octane on and no retard
        Port e, in;
        const float rpm = 2000, dt = 1.0f / kFs, step = rpm / 60.0f * 360.0f * dt;
        float th = 540.0f, prevTh = th, prevX = 0, ca50 = 1e9f;
        cy.thPrev = th;
        for (int s = 0; s < (int)(300.0f / step); ++s) {
            th += step;
            if (th >= 720.0f) th -= 720.0f;
            cy.Step(g, P, th, rpm, dt, e, in);
            if (prevX < 0.5f && cy.xb >= 0.5f) {
                float a = prevTh > 360.0f ? prevTh - 720.0f : prevTh, b = th > 360.0f ? th - 720.0f : th;
                ca50 = a + (b - a) * (0.5f - prevX) / (cy.xb - prevX);
            }
            prevX = cy.xb; prevTh = th;
        }
        worst = std::max(worst, (double)std::fabs(ca50 - 8.0f));
    }
    Check(worstFn < 1e-4, "burned share at the found point off by %.2g (want < %.0g)", worstFn, 1e-4, "two-stage Wiebe: the 50% point of the whole release");
    Check(worst < 0.2, "CA50 off 8 deg ATDC by up to %.3f deg (want < %.1f)", worst, 0.2, "auto spark timing: CA50 at 8 deg ATDC, second stage 0 / 30 / 80%");
}

// All intake inflow was fresh and all exhaust inflow burned. With portComposition a burned charge pushed
// back into the intake comes back burned: piston up with the intake open (burned gas out), down (back in).
void PortComposition()
{
    es::Preset P;
    P.bore = 0.086f; P.stroke = 0.086f; P.conrod = 0.145f; P.compressionRatio = 10.0f;
    P.exhaustValveDiam = 0; P.heatTransfer = 0;
    P.ivoDeg = 0; P.intakeOpenDeg = 719;   // the intake open (almost) all cycle
    Geometry g;
    g.Build(P);
    double fr[2] = {0, 0}, mOut[2] = {0, 0}, mIn[2] = {0, 0}, mEnd[2] = {0, 0};
    for (int on = 0; on < 2; ++on) {
        P.portComposition = on != 0;
        Cylinder cy;
        cy.V = Geometry::At(g.vol, 180.0f);
        cy.T = 600; cy.p = kAtm; cy.m = cy.p * cy.V / (kR * cy.T);
        cy.fresh = 0;            // all burned: the tracer
        cy.fire = false;
        Port e, in;              // the intake at 1 atm, fresh air
        const float rpm = 1500, dt = 1.0f / kFs, step = rpm / 60.0f * 360.0f * dt;
        float th = 180.0f;
        cy.thPrev = th;
        double out = 0, back = 0;
        for (int s = 0; s < (int)(360.0f / step); ++s) {   // 180 -> 360 (up, out) -> 540 (down, back in)
            th += step;
            cy.Step(g, P, th, rpm, dt, e, in);
            (in.mdot > 0 ? out : back) += std::fabs(in.mdot) * dt;
        }
        fr[on] = cy.fresh; mOut[on] = out; mIn[on] = back; mEnd[on] = cy.m;
    }
    // The reverted (burned) gas comes back first: the fresh mass is exactly what came in beyond what went out.
    double want = std::max(0.0, mIn[1] - mOut[1]), got = fr[1] * mEnd[1];
    std::printf("      reverted %.3g kg, drawn back %.3g kg\n", mOut[1], mIn[1]);
    Check(mOut[1] > 1e-4 && std::fabs(got - want) < 1e-3 * mIn[1], "%.4g kg fresh (want %.4g: inflow less the reverted gas)", got, want,
          "port composition: a burned charge reverted into the intake comes back burned");
    Check(fr[0] * mEnd[0] > got + 0.5 * mOut[0], "%.4g kg fresh (want > %.4g: the reverted gas counted fresh)", fr[0] * mEnd[0], got + 0.5 * mOut[0],
          "port composition off: the old accounting (intake inflow fresh)");
    // GasSlug's own budget: what goes in comes out with its composition, then the pipe's.
    GasSlug sl;
    sl.Push(2e-4f, 0.25f, 0, 900);
    sl.Push(1e-4f, 1.0f, 0, 600);
    float mT = 0;
    float fresh = sl.Pull(4e-4f, 1.0f, 0, 300, &mT);   // 3e-4 kg of slug at 0.5 fresh, then 1e-4 kg of pipe air
    Check(std::fabs(fresh - 2.5e-4f) < 1e-9f && sl.m == 0, "%.4g kg fresh (want %.4g)", fresh, 2.5e-4, "gas slug: fresh mass conserved through push and pull");
    // What came back from the slug brought the pipe's temperature (300 K air in the
    // intake), not the hot gas's that was pushed out: a heat sink at every reversion.
    const double wantT = 2e-4 * 900 + 1e-4 * 600 + 1e-4 * 300;
    Check(std::fabs(mT / wantT - 1) < 1e-5, "%.5g kg K (want %.5g)", mT, wantT, "gas slug: the gas pushed back returns with its own temperature");
}

// The slug never mixed with the rest of its runner. A cylinder breathing no net flow through its port (it
// pushes back at overlap and at a late intake closing, then draws as much again) got back only its own exhaust,
// for ever: residual 1.00, no blowdown, so it stayed that way (the 207 and the Escort lost cylinders 1 and 4 at
// idle). Tidal flow on a runner holding 6e-4 kg: 4.8e-4 kg of burned gas out, then as much back, 40 cycles.
void SlugMixing()
{
    const float cap = 6e-4f, dmCycle = 4.8e-4f;
    const int steps = 200;   // per cycle: out over the first half, back over the second
    double share[2] = {0, 0};
    for (int mix = 0; mix < 2; ++mix) {
        GasSlug sl{0, 1, 1};
        const float k = mix ? 1.0f / steps : 0.0f;   // portMixCycles = 1
        double got = 0, back = 0;
        for (int cyc = 0; cyc < 40; ++cyc)
            for (int s = 0; s < steps; ++s) {
                float d = dmCycle / (steps / 2);
                if (s < steps / 2) sl.Push(d, 0.0f, cap, 900);
                else {
                    float f = sl.Pull(d, 1.0f, cap);
                    if (cyc == 39) { got += f; back += d; }
                }
                sl.Mix(k, cap, 300);
            }
        share[mix] = got / back;
    }
    Check(share[0] == 0, "fresh share of the gas drawn back %.3f (want 0: the old plug)", share[0], 0,
          "slug without mixing: a port with no net flow returns only what it pushed");
    Check(share[1] > 0.1 && share[1] < 0.9, "fresh share of the gas drawn back %.3f (want 0.1..0.9)", share[1], 0,
          "slug mixing over one cycle: the runner's fresh gas reaches a port with no net flow");
    // Composition budget: Mix moves none; Pull takes what it returns and the far end brings in pipe gas.
    GasSlug sl{0, 1, 0.3f};
    sl.Push(2e-4f, 0.1f, cap, 900);
    auto stock = [&] { return (double)sl.m * sl.fresh + (double)(cap - sl.m) * sl.restFresh; };
    double s0 = stock();
    sl.Mix(0.37f, cap, 300);
    double s1 = stock();
    float f = sl.Pull(3e-4f, 1.0f, cap);
    double s2 = stock();
    double err = std::max(std::fabs(s1 - s0), std::fabs(s2 - (s1 - f + 3e-4)));
    Check(err < 1e-10, "budget error %.2g kg fresh (want < %.0g)", err, 1e-10, "slug mixing and refill keep the fresh mass");
}

// The whole engine at idle, built like the 207 (85 x 88 mm, 71 deg of overlap, the intake closing 72 deg after BDC,
// a 4-2-1 header, individual throttles into an airbox) with a shut throttle: with the plug, cylinders 1 and 4 ran on
// their own exhaust; every cylinder must get some fresh air.
void NoDeadCylinder()
{
    double resMax[2] = {0, 0}, imep[2] = {0, 0};
    for (int mix = 0; mix < 2; ++mix) {
        es::Preset P = SmallEngine();
        P.als = false;
        P.bore = 0.085f; P.stroke = 0.088f; P.conrod = 0.1435f; P.compressionRatio = 13.0f;
        P.exhaustValveDiam = 0.031f; P.intakeValveDiam = 0.0365f; P.valveLift = 0.012f;
        P.ivoDeg = 38; P.intakeOpenDeg = 290; P.evoDeg = 128; P.exhaustOpenDeg = 265; P.idleRpm = 1400;
        P.ignitionDeg = 32; P.burnDeg = 50; P.crankRipple = 0.03f;
        P.firingAngles = {0, 540, 180, 360};
        P.network.clear();
        for (const char* l : {"pipe = port1 j14 0.53 42", "pipe = port2 j23 0.53 42", "pipe = port3 j23 0.53 42",
                              "pipe = port4 j14 0.53 42", "pipe = j14 collector 0.30 59", "pipe = j23 collector 0.30 59",
                              "pipe = collector tail 3.45 63", "open = tail -2.1 0 0.3"})
            P.network.push_back({"network.exhaust", l});
        for (const char* l : {"pipe = port1 airbox 0.38 45", "pipe = port2 airbox 0.38 45", "pipe = port3 airbox 0.38 45",
                              "pipe = port4 airbox 0.38 45", "loss = airbox 1.0 0.05", "pipe = airbox boxout 0.30 184",
                              "pipe = boxout mouth 0.50 85", "open = mouth 1.85 0.3 0.6"})
            P.network.push_back({"network.intake", l});
        P.turbo = false; P.restrictorMm = 0;
        P.portMixCycles = mix ? 1.0f : 0.0f;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.rpm = P.idleRpm; in.throttle = 0; in.active = true;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < 400; ++b) {
            e.render(buf.data(), 480);
            if (b >= 300) { resMax[mix] = std::max(resMax[mix], (double)e.status().residualMax); imep[mix] += e.status().imep / 100; }
        }
    }
    std::printf("      plug (portMixCycles 0): worst residual %.2f, mean IMEP %.2f bar\n", resMax[0], imep[0] * 1e-5);
    Check(resMax[1] < 0.95, "worst cylinder's residual %.2f (want < 0.95), mean IMEP %.2f bar", resMax[1], imep[1] * 1e-5,
          "idle, 71 deg overlap, shut throttle: no cylinder left on its own exhaust");
}

// The control-rate updates ran once per render block, so the physics depended on the host's buffer size.
// The same timed input rendered in blocks of 64, 256 and 960 samples must give the same output, sample for sample.
void BlockSizeIndependence()
{
    es::Preset P = SmallEngine();
    P.crackleRate = 40; P.crackleGain = 1;
    const int total = 48000 * 4, seg = 3840 * 5;   // input changes every 0.4 s, on a multiple of every block size
    // Then with loudness compensation on and the volume stepping with the input (the loudness was
    // smoothed once per render call, n samples at a time, so a volume step rendered differently by block size).
    for (int loud = 0; loud < 2; ++loud) {
        std::vector<std::vector<float>> outs;
        std::vector<float> maps;
        for (int blk : {64, 256, 960}) {
            Engine e(48000);
            e.setPreset(P);
            if (loud) e.setLoudness(90);
            std::vector<float> y(2 * total), buf(2 * blk);
            for (int k = 0; k < total; k += blk) {
                if (k % seg == 0) {
                    int i = k / seg;
                    es::EngineInput in;
                    in.active = true;
                    in.rpm = 3000 + 1500 * (i % 3);
                    in.throttle = (i % 2) ? 0.0f : 1.0f;   // full throttle, lift (anti-lag), again
                    in.speedKph = 60; in.gear = 3;
                    e.setInput(in);
                    if (loud) e.setVolume((i % 2) ? 0.25f : 1.0f);
                }
                e.render(buf.data(), blk);
                std::copy(buf.begin(), buf.end(), y.begin() + 2 * k);
            }
            outs.push_back(y);
            maps.push_back(e.status().map);
        }
        double diff = 0, peak = 0;
        for (size_t j = 1; j < outs.size(); ++j)
            for (size_t k = 0; k < outs[0].size(); ++k) diff = std::max(diff, (double)std::fabs(outs[j][k] - outs[0][k]));
        for (float x : outs[0]) peak = std::max(peak, (double)std::fabs(x));
        Check(diff == 0 && peak > 1e-4 && maps[1] == maps[0] && maps[2] == maps[0], "max difference %.3g (peak %.3g), same manifold pressure",
              diff, peak, loud ? "render blocks of 64 / 256 / 960 samples, loudness on and volume steps: identical output"
                               : "render blocks of 64 / 256 / 960 samples: identical output");
    }
}

// The input shaft's whine stands at
// rpm / 60 x the gear's teeth, and a flat upshift cuts the ignition for shiftCutMs (cylinder 1's IMEP drops to the
// pumping loop's), not without flatShift.
void GearboxAndShift()
{
    {   // whine: gearbox on minus off, outside (the gearbox has its own draws, so the engine is the same sample for
        // sample): the difference's power sits on the mesh line. The mesh is a whole engine order (16 here), so the
        // engine's own line can't be told from it in one render.
        std::vector<float> ys[2];
        const float rpm = 5000, hz = rpm / 60.0f * 16.0f;   // second gear (gear 3), the default 16 teeth
        for (int on = 0; on < 2; ++on) {
            es::Preset P = SmallEngine();
            P.gearboxPa = on ? 47.0f : 0.0f; P.gearboxCabinPa = 0; P.whineNoise = 0; P.finalWhineGain = 0;
            Engine e(48000);
            e.setPreset(P);
            e.setInteriorMix(0);
            es::EngineInput in;
            in.active = true; in.rpm = rpm; in.throttle = 1; in.gear = 3; in.speedKph = 80;
            e.setInput(in);
            std::vector<float> y(2 * 48000);
            e.render(y.data(), 48000);   // settle
            e.render(y.data(), 48000);
            ys[on] = y;
        }
        double c = 0, s = 0, tot = 0;
        for (int k = 0; k < 48000; ++k) {
            double w = 2 * kPiD * hz * k / 48000.0, x = 0.5 * ((ys[1][2 * k] + ys[1][2 * k + 1]) - (ys[0][2 * k] + ys[0][2 * k + 1]));
            c += x * std::cos(w); s += x * std::sin(w); tot += x * x;
        }
        double share = tot > 0 ? 2 * (c * c + s * s) / 48000.0 / tot : 0;   // the line's power over the difference's
        Check(share > 0.4, "%.2f of the gearbox's power on the line (want > %.1f)", share, 0.4,
              "gearbox whine at rpm/60 x the gear's teeth");
    }
    // Flat upshift at 6000 rpm, foot down: cylinder 1's IMEP over the next 120 ms, with and without flatShift.
    double low[2] = {0, 0}, before[2] = {0, 0};
    for (int flat = 0; flat < 2; ++flat) {
        es::Preset P = SmallEngine();
        P.flatShift = flat == 1; P.shiftCutMs = 70; P.cutBangProb = 0; P.cycleVariance = 0;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in;
        in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 3; in.speedKph = 80;
        e.setInput(in);
        std::vector<float> y(2 * 96);
        for (int k = 0; k < 500; ++k) e.render(y.data(), 96);   // 1 s
        before[flat] = e.status().imep0;
        in.gear = 4;
        e.setInput(in);
        low[flat] = 1e30;
        for (int k = 0; k < 60; ++k) { e.render(y.data(), 96); low[flat] = std::min(low[flat], (double)e.status().imep0); }
    }
    Check(low[1] < 0.3 * before[1], "lowest IMEP %.3g Pa after the shift (want < 0.3 x %.3g)", low[1], before[1],
          "flat upshift: the ignition is cut");
    Check(low[0] > 0.7 * before[0], "lowest IMEP %.3g Pa after the shift (want > 0.7 x %.3g)", low[0], before[0],
          "upshift without flatShift: no cut");
}

void RevLimiterBand()
{
    auto run = [](float rpm, float band, float pedal) {
        es::Preset p = SmallEngine();
        p.limiterRpm = 6000; p.limiterBand = band; p.limiterCutProb = 1;
        Engine e(48000);
        e.setPreset(p);
        es::EngineInput in;
        in.active = true; in.gear = 3; in.speedKph = 90; in.rpm = rpm; in.throttle = pedal;
        e.setInput(in);
        float buf[480];
        double sum = 0;
        for (int i = 0; i < 500; ++i) {
            e.render(buf, 240);
            if (i >= 100) sum += e.status().imep0;
        }
        return std::make_pair(e.status().limiter, sum / 400);
    };
    const auto below = run(5750, 200, 1), middle = run(5900, 200, 1), above = run(6050, 200, 1);
    Check(!below.first && middle.first && above.first && below.second > middle.second && middle.second > above.second,
          "midband IMEP %.0f Pa, above redline %.0f Pa", middle.second, above.second,
          "progressively cut firing in the configured rev limiter band");
    Check(!run(5900, 0, 1).first && !run(5900, 200, 0.2f).first,
          "rpm %.0f below limit %.0f", 5900, 6000, "zero band and light load keep the pre-limit region clear");
}

// A staged launch has its own cut threshold and releases it as soon as the car rolls.
void LaunchLimiter()
{
    float low[3] = {};
    bool limited[3] = {};
    for (int phase = 0; phase < 3; ++phase) {
        es::Preset p = SmallEngine();
        p.launchRpm = phase == 0 ? 6000.0f : 5500.0f;
        p.limiterRpm = 7500.0f;
        p.limiterBand = 90.0f;
        p.limiterCutProb = 1.0f;
        p.alsCutProb = 0.0f;
        Engine e(48000);
        e.setPreset(p);
        es::EngineInput in;
        in.active = true;
        in.rpm = 5480.0f;
        in.throttle = 1.0f;
        in.gear = 2;
        in.clutch = 1.0f;
        in.speedKph = phase == 2 ? 10.0f : 0.0f;
        e.setInput(in);
        float audio[2 * 240] = {};
        for (int block = 0; block < 100; ++block) e.render(audio, 240);
        low[phase] = e.status().imep0;
        for (int block = 0; block < 100; ++block) {
            e.render(audio, 240);
            low[phase] = std::min(low[phase], e.status().imep0);
        }
        limited[phase] = e.status().limiter;
    }
    Check(limited[1] && !limited[0] && !limited[2], "limit at the staged target %.0f, at lower RPM or rolling %.0f",
          limited[1], limited[0] || limited[2], "launch limiter status follows staging and RPM");
    Check(low[1] < 0.5f * low[0] && low[2] > low[1], "lowest IMEP %.3g Pa at the target, %.3g Pa below or rolling",
          low[1], std::min(low[0], low[2]), "launch limiter cuts ignition near the target while staged");
}

// The source of the pedal sets the input smoothing, before manifold and shaft dynamics.
void PedalTransients()
{
    for (float confidence : {0.6f, 1.0f}) {
        Engine e(48000);
        e.setPreset(SmallEngine());
        es::EngineInput in;
        in.active = true; in.rpm = 4000; in.gear = 3; in.throttle = 1; in.throttleConf = confidence;
        e.setInput(in);
        std::vector<float> y(960);
        for (int k = 0; k < 50; ++k) e.render(y.data(), 480);
        in.throttle = 0;
        e.setInput(in);
        e.render(y.data(), 480);
        const float lift = e.status().throttle;
        for (int k = 0; k < 30; ++k) e.render(y.data(), 480);
        in.throttle = 1;
        e.setInput(in);
        e.render(y.data(), 480);
        const float tip = e.status().throttle;
        const bool measured = confidence == 1;
        Check(std::fabs(lift - (measured ? 0.189f : 0.607f)) < 0.005f &&
              std::fabs(tip - (measured ? 0.632f : 0.393f)) < 0.005f,
              "pedal after 10 ms: lift %.3f, reapplication %.3f", lift, tip,
              measured ? "measured pedal: prompt lift and tip-in" : "estimated replay pedal retains its smoothing");
    }
}

// The restrictor's cap was floored at 0.5 atm, over the cap itself. The cap now holds: the throttle flow
// (the manifold's mass balance) settles at the choked flow, a 20 mm restrictor's and a 6 mm one's alike.
void RestrictorCap()
{
    double ratio[2] = {0, 0};
    bool floorFlag[2] = {false, false};
    const float mm[2] = {20, 6};
    for (int k = 0; k < 2; ++k) {
        es::Preset P = SmallEngine();
        P.restrictorMm = mm[k]; P.boostPressure = 2.5f; P.spoolStartRpm = 1000; P.spoolFullRpm = 2000; P.spoolUpTime = 0.1f;
        P.als = false;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.rpm = 7000; in.throttle = 1; in.active = true;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < 400; ++b) e.render(buf.data(), 480);
        float a = 0.25f * 3.14159265f * mm[k] * mm[k] * 1e-6f;
        float mMax = 0.0404f * a * kAtm / std::sqrt(293.0f);
        ratio[k] = e.status().intakeFlow / mMax;
        floorFlag[k] = e.status().restrictorFloor;
    }
    Check(ratio[0] > 0.85 && ratio[0] < 1.1 && !floorFlag[0], "trapped flow %.3f x the choked flow (want 0.85..1.1), floor %.0f",
          ratio[0], floorFlag[0], "20 mm restrictor at 7000 rpm, 2.5 bar: the engine draws the choked flow");
    Check(ratio[1] > 0.9 && ratio[1] < 1.05 && !floorFlag[1], "%.3f x the choked flow (want 0.9..1.05), floor %.0f", ratio[1], floorFlag[1],
          "6 mm restrictor: the cap holds far down too");
}

// The pipes' gas (sound speed, density, mean pressures) is set once per control block; stepped into the pipes it
// clicked at the control rate (750 Hz), a hiss to Nyquist after the radiation's dq/dt. With every noise source and
// the cycle scatter off, the exhaust source's highs (its second difference) may not gather at one place in the
// control block: stepped, the busiest sixteenth of the block held ~14x the mean power; glided, the engine's own.
void GasGlideNoClicks()
{
    es::Preset P = SmallEngine();
    P.junctionNoise = 0; P.cycleVariance = 0; P.idleVariance = 0; P.als = false;
    Engine e(48000);
    e.setPreset(P);
    es::EngineInput in; in.rpm = 6130; in.throttle = 1; in.active = true;   // a cycle of 939.6 samples: not a multiple of the block
    e.setInput(in);
    const int blk = 480, ctl = 64;
    std::vector<float> buf(2 * blk), src(blk);
    Stems st; st.source[Stems::kExhaust] = src.data();
    double fold[16] = {}, x1 = 0, x2 = 0;
    long long n = 0;
    for (int b = 0; b < 400; ++b) {
        e.render(buf.data(), blk, &st);
        for (int k = 0; k < blk; ++k, ++n) {
            const double x = src[k], d = x - 2 * x1 + x2;
            x2 = x1; x1 = x;
            if (b >= 250) fold[(n % ctl) * 16 / ctl] += d * d;
        }
    }
    double mean = 0, peak = 0;
    for (double f : fold) { mean += f / 16; peak = std::max(peak, f); }
    Check(mean > 0 && peak / mean < 2.0, "busiest sixteenth of the control block %.2f x the mean (want < %.0f)", mean > 0 ? peak / mean : 0, 2,
          "gas glide: the exhaust source's highs are not locked to the control block");
}

// The manifold is a volume that fills through the throttle and empties into the cylinders. An engine that breathes
// forward settles on the map's pressure; one whose overlap would push exhaust back through the cylinders into the
// intake at that pressure (the BMW, the 106, the Porsche at a shut throttle used to, by up to 18 g/s) can't: the
// throttle can't draw gas out of the manifold, so it fills until the engine draws the idle air.
void ManifoldMassBalance()
{
    double mapFwd = 0, mapOver = 0, flowOver = 0, flowFwd = 0;
    for (int over = 0; over < 2; ++over) {
        es::Preset P = SmallEngine();
        P.als = false;
        if (over) { P.ivoDeg = 80; P.intakeOpenDeg = 320; P.exhaustOpenDeg = 330; P.evoDeg = 100; }   // ~150 deg overlap
        // No overlap. With the default 20 deg, the gas reverted into the intake now comes back hot (GasSlug's
        // temperature), and this engine draws less than the idle air at 0.3 bar: it idles above the map, as the
        // overlap case does.
        else { P.ivoDeg = 0; P.exhaustOpenDeg = 220; }
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.rpm = P.idleRpm; in.throttle = 0; in.active = true;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        for (int b = 0; b < 400; ++b) e.render(buf.data(), 480);
        (over ? mapOver : mapFwd) = e.status().map;
        (over ? flowOver : flowFwd) = e.status().intakeFlow;
    }
    const double map = es::Preset().closedThrottleMap * 1e5;
    Check(std::fabs(mapFwd / map - 1) < 0.02 && flowFwd > 0, "%.0f Pa (map %.0f Pa)", mapFwd, map, "manifold: a forward-breathing engine idles on the map");
    Check(flowOver > 0 && mapOver > 1.2 * map, "net intake flow %.2g kg/s (want > 0), at %.0f Pa", flowOver, mapOver,
          "manifold: 150 deg of overlap at a shut throttle breathes forward, at a higher pressure");
}

// A restrictor throat at full load ran to Mach 2.2 on 0.33 kg/m^3. Its mean gas is now
// held at the sonic state for the flux it carries (no pipe runs past Mach 1), and the network's own narrowest
// passage caps the engine's flow at its choked flow, with no restrictorMm naming it.
void ChokedThroat()
{
    es::Preset P = SmallEngine();   // its intake has a 30 mm, 6 cm throat ahead of the compressor
    P.restrictorMm = 0; P.boostPressure = 3.0f; P.spoolStartRpm = 1000; P.spoolFullRpm = 2000; P.spoolUpTime = 0.1f;
    P.als = false;
    Engine e(48000);
    e.setPreset(P);
    es::EngineInput in; in.rpm = 7500; in.throttle = 1; in.active = true;
    e.setInput(in);
    std::vector<float> buf(2 * 480);
    long nonFinite = 0;
    for (int b = 0; b < 300; ++b) {
        e.render(buf.data(), 480);
        for (float x : buf) nonFinite += !std::isfinite(x);
    }
    float a = 0.25f * 3.14159265f * 30e-3f * 30e-3f, mChoke = 0.0404f * a * kAtm / std::sqrt(293.0f);
    Check(e.status().machMax <= 1.0005f && nonFinite == 0, "Mach %.3f (want <= %.0f)", e.status().machMax, 1,
          "a 30 mm throat at 7500 rpm, 3 bar asked: no pipe past Mach 1");
    double r = e.status().intakeFlow / mChoke;
    Check(r > 0.9 && r < 1.05, "%.3f x its choked flow (want 0.9..1.05)", r, 1, "the same throat caps the engine's flow, no restrictorMm set");
}

// The state clamps (mass floor, temperature range) are not conservative: a normal run must not hit them.
void NoClamps()
{
    es::Preset P = SmallEngine();
    P.als = false;   // anti-lag can push the single zone past 4500 K
    Engine e(48000);
    e.setPreset(P);
    std::vector<float> buf(2 * 480);
    int clamps = 0, limits = 0;
    for (float rpm : {1000.0f, 4000.0f, 7000.0f})
        for (float thr : {0.0f, 1.0f}) {
            es::EngineInput in; in.rpm = rpm; in.throttle = thr; in.active = true;
            e.setInput(in);
            for (int b = 0; b < 100; ++b) e.render(buf.data(), 480);
        }
    clamps = e.status().clamps; limits = e.status().outflowLimits;
    Check(clamps == 0 && limits == 0, "%.0f clamps, %.0f outflow limits (want 0)", clamps, limits, "cylinder state clamps: none in a 1000-7000 rpm run");
}

// One non-finite rpm (a corrupt telemetry packet) went through std::max(NaN, 0) into
// the smoothed rpm and the phase, and every sample after it was NaN. It must keep the last good input and recover.
void BadInput()
{
    Engine e(48000);
    e.setPreset(SmallEngine());
    std::vector<float> buf(2 * 480);
    es::EngineInput in; in.rpm = 4000; in.throttle = 1; in.active = true;
    e.setInput(in);
    for (int b = 0; b < 50; ++b) e.render(buf.data(), 480);
    es::EngineInput bad = in;
    bad.rpm = std::numeric_limits<float>::quiet_NaN(); bad.throttle = std::numeric_limits<float>::infinity();
    bad.speedKph = std::numeric_limits<float>::quiet_NaN();
    e.setInput(bad);
    for (int b = 0; b < 5; ++b) e.render(buf.data(), 480);
    e.setInput(in);
    int nonFinite = 0;
    double sum = 0;
    for (int b = 0; b < 50; ++b) {
        e.render(buf.data(), 480);
        for (float s : buf) { if (!std::isfinite(s)) ++nonFinite; sum += (double)s * s; }
    }
    Check(nonFinite == 0 && std::isfinite(e.status().rpm) && std::fabs(e.status().rpm - 4000) < 1 && sum > 0,
          "%.0f non-finite samples, rpm %.0f", nonFinite, e.status().rpm, "a NaN / inf input is ignored: the engine plays on");
}

// setInput guarded rpm, throttle and speed but not the listener's place. A NaN coordinate went into the
// paths' delays and stayed there (each new aim moves from the NaN delay), then into the cabin's and output's filters;
// a NaN volume or interior mix went straight into the output filters. Each must keep the last good value.
void BadListener()
{
    Engine e(48000);
    e.setPreset(SmallEngine());
    es::EngineInput in; in.rpm = 4000; in.throttle = 1; in.active = true;
    in.listenerSet = true; in.listenerX = -4; in.listenerY = 0.5f; in.listenerZ = 1.2f;
    e.setInput(in);
    e.setLoudness(85);
    std::vector<float> buf(2 * 240);
    for (int b = 0; b < 100; ++b) e.render(buf.data(), 240);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    long nonFinite = 0;
    auto run = [&](int blocks, double* sum) {
        for (int b = 0; b < blocks; ++b) {
            e.render(buf.data(), 240);
            for (float s : buf) { nonFinite += !std::isfinite(s); if (sum) *sum += (double)s * s; }
        }
    };
    for (int f = 0; f < 4; ++f) {   // each field on its own, then a good place again
        es::EngineInput bad = in;
        (f == 0 ? bad.listenerX : f == 1 ? bad.listenerY : f == 2 ? bad.listenerZ : bad.listenerYawDeg) = nan;
        e.setInput(bad);
        run(5, nullptr);
        e.setInput(in);
        run(20, nullptr);
    }
    e.setVolume(nan); e.setInteriorMix(nan); e.setLoudness(nan);
    double sum = 0;
    run(100, &sum);
    Check(nonFinite == 0 && sum > 0, "%.0f non-finite samples (want %.0f)", (double)nonFinite, 0,
          "a NaN listener coordinate, volume, interior mix or loudness is ignored");
}

// An open end radiated n.q = Y (in - out) with out the lossless reflection, but OutLossy sent the pipe
// the lossy one (the mean flow draws energy out at the end). The flow radiated must be the flow the pipe carries.
void OpenEndFlow()
{
    Network n = Make({"pipe = port1 tail 1.0 40", "open = tail 0 0 0"}, 1, 0.0f, 300.0f);
    const Pipe& p = n.Pipes()[0];
    const int tail = p.b;
    double worst = 0, peak = 0;
    float mach = 0;
    for (int k = 0; k < 48000; ++k) {
        n.Arrive();
        n.SetPortOut(0, 20000.0f + 3000.0f * (float)std::sin(2 * kPiD * 150 * k / kFs));   // mean outflow + a tone
        n.Scatter();
        if (k < 24000) continue;
        double carried = p.Y() * (p.inB - p.outB);
        worst = std::max(worst, std::fabs(n.Nodes()[tail].q - carried));
        peak = std::max(peak, std::fabs(carried));
        mach = p.mach;
    }
    Check(worst <= 1e-5 * peak && mach > 0.1, "radiated - carried flow %.3g of the peak, at Mach %.2f", worst / peak, mach,
          "open end: it radiates the flow the pipe carries, with mean flow");
}

// Aim capped the slope at half a sample per sample but still stopped the ramp after n samples, so a
// move faster than that (and not a cut) left the delay short for as long as the listener then stood still.
void EmitterSettles()
{
    Emitter em;
    em.Init(kFs, 100.0f);
    em.Aim(0, 1.0f, 1.0f, 0, true);
    em.Aim(0, 100.0f, 1.0f, 10, false);
    float prev = em.Delay(0), maxStep = 0;
    for (int k = 0; k < 400; ++k) {
        em.Push(0.0f);
        em.Read(0);
        maxStep = std::max(maxStep, std::fabs(em.Delay(0) - prev));
        prev = em.Delay(0);
    }
    Check(std::fabs(em.Delay(0) - 100.0f) < 1e-3f && maxStep <= 0.5f + 1e-6f, "settled at %.2f samples (want %.0f)", em.Delay(0), 100,
          "a path delay asked to move faster than the slope cap still gets there, at the cap");
    for (int tap = 0; tap < 2; ++tap) {
        em.Aim(tap, 1, 1, 0, true);
        em.Filter(tap, 0, tap == 0 ? 15999.0f : 16001.0f);
    }
    float delta = 0;
    for (int k = 0; k < 200; ++k) {
        em.Push(k % 2 ? 1.0f : -1.0f);
        delta = std::fabs(em.Read(0) - em.Read(1));
    }
    Check(delta < 0.001f, "difference %.5f at a %.0f Hz corner", delta, 16000,
          "a moving path's high-frequency response is continuous through 16 kHz");

    // At 250 m a slow dolly moves less than half a float ULP per sample.
    // Re-aiming every control tick must neither stall nor bunch up that motion.
    em.Init(48000, 400);
    em.Aim(0, 35000, 1, 0, true);
    float error = 0;
    for (int tick = 1; tick <= 16; ++tick) {
        em.Aim(0, 35000 + tick / 16.0f, 1, 64, false);
        for (int j = 1; j <= 64; ++j) {
            em.Push(0);
            em.Read(0);
            const float expected = 35000 + ((tick - 1) * 64 + j) / 1024.0f;
            error = std::max(error, std::fabs(em.Delay(0) - expected));
        }
    }
    Check(error == 0, "max delay error %.6f samples (want %.0f)", error, 0,
          "distant replay paths follow sub-sample motion throughout each ramp");
}

// Parse cleared the nodes and pipes but kept the throttle, compressor, turbine and bang nodes of the
// last graph: a second, valid graph without them was refused (or indexed past its nodes).
void ParseReuse()
{
    Network n;
    std::string err;
    bool first = n.Parse({"pipe = port1 thr 0.3 40", "pipe = thr mid 0.2 40", "pipe = mid mouth 0.2 40", "open = mouth 0 0 0",
                          "throttle = thr", "compressor = mid", "turbine = mid", "bang = thr"}, 1, err);
    bool second = n.Parse({"pipe = port1 mouth 0.3 40", "open = mouth 0 0 0"}, 1, err);
    Check(first && second && n.Throttle() < 0 && n.Compressor() < 0 && n.Turbine() < 0 && n.BangNode() < 0,
          "second parse %.0f (want %.0f)", second, 1, "a network parsed again forgets the last graph's throttle, compressor, turbine and bang");
    if (!second) std::printf("      %s\n", err.c_str());
}

// Two turbines, one a bank: the gas up to each is the ports' side and everything past them the outlet's.
void TwinTurbos()
{
    std::vector<std::string> rows = {"pipe = port1 t1 0.3 40", "pipe = port2 t2 0.3 40", "pipe = t1 join 0.5 60", "pipe = t2 join 0.9 60",
                                     "pipe = join tail 1 60", "open = tail 0 0 0", "turbine = t1", "turbine = t2"};
    Network n;
    std::string err;
    const bool ok = n.Parse(rows, 2, err);
    int wrong = 0;
    if (ok) {
        n.SplitExhaust();
        for (const auto& p : n.Pipes()) {
            const bool port = n.Nodes()[p.a].kind == NodeKind::Port || n.Nodes()[p.b].kind == NodeKind::Port;
            const bool joined = n.Nodes()[p.a].name == "join" || n.Nodes()[p.b].name == "join";
            wrong += (port && p.side != 0) || (joined && p.side != 2);
        }
    }
    Check(ok && n.Turbines().size() == 2 && n.Turbine() == n.Turbines()[0] && wrong == 0,
          "%.0f pipes on the wrong side (want %.0f)", wrong, 0, "each bank's turbine ends the ports' side of the exhaust");
    rows.push_back("turbine = join");
    const bool third = n.Parse(rows, 2, err);
    Check(!third, "third turbine accepted %.0f (want %.0f)", third, 0, "a third turbine is refused");
}

void GeometryPreset()
{
    namespace fs = std::filesystem;
    const auto file = fs::temp_directory_path() / "SynthTest_GeometryPreset.ini";
    const auto load = [&](bool decorated, es::Preset& p) {
        {
            std::ofstream f(file);
            f << "[engine]\nfiringAngles = 0\n[sound]\nshape = 0\nbendLoss = 0\n"
                 "[network.exhaust]\npipe = port1 tail 2 40\nopen = tail -2 0 0\n"
                 "axis = tail -1 0 0\n";
            if (decorated) f << "bend = port1 tail 90 1.5\n";
            f << "[network.intake]\npipe = port1 mouth 0.5 40\nopen = mouth 0.5 0 0\n"
                 "axis = mouth 1 0 0\n";
            if (decorated) f << "[geometry.exhaust]\nnode = tail -2 0 0\n"
                                "path = port1 tail | 0 0 0 40 0 | -2 0 0 40 0\n"
                                "[geometry.intake]\npath = port1 mouth | 0 0 0 40 0 | 0.5 0 0 40 0\n";
        }
        std::string err;
        return es::LoadPreset(file.wstring(), p, err) && err.empty();
    };
    es::Preset plain, decorated;
    const bool loaded = load(false, plain) && load(true, decorated);
    fs::remove(file);
    const auto rows = std::count_if(decorated.network.begin(), decorated.network.end(),
                                   [](const auto& row) { return row.first.rfind("geometry.", 0) == 0; });
    Check(loaded && rows == 3, "%.0f drawing rows (want %.0f)", (double)rows, 3, "preset keeps raw geometry sections");
    if (!loaded) return;

    auto identical = [](const es::Preset& first, const es::Preset& second) {
        Engine a(kFs), b(kFs);
        if (!a.setPreset(first) || !b.setPreset(second)) return false;
        es::EngineInput input;
        input.active = true; input.rpm = 4000; input.throttle = 0.8f;
        a.setInput(input); b.setInput(input);
        float x[960], y[960], peak = 0;
        for (int i = 0; i < 40; ++i) {
            a.render(x, 480); b.render(y, 480);
            if (std::memcmp(x, y, sizeof x)) return false;
            for (float sample : x) peak = std::max(peak, std::fabs(sample));
        }
        return peak > 0;
    };
    bool same = identical(plain, decorated);
    Check(same, "match %.0f (want %.0f)", same, 1, "shape off with a drawing renders exactly like the plain preset");
    decorated.shape = 1;
    same = identical(plain, decorated);
    Check(same, "match %.0f (want %.0f)", same, 1, "straight uniform geometry with matching axes renders identically");
    es::Preset absent = plain;
    absent.shape = 1;
    absent.exhaustMaterial = "steel";
    same = identical(plain, absent);
    Check(same, "match %.0f (want %.0f)", same, 1, "shape with no drawing renders identically");

    plain.turbo = decorated.turbo = true;
    plain.turboHousingPa = decorated.turboHousingPa = 20;
    plain.turboX = 1.25f; plain.turboY = 0.375f; plain.turboZ = 0.5f;
    decorated.network.emplace_back("geometry.engine", "turbo = 1.25 0.375 0.5");
    same = identical(plain, decorated);
    Check(same, "match %.0f (want %.0f)", same, 1, "drawn turbo housing uses the same position as fitted source coordinates");
}

void DrawnNetwork()
{
    auto from = [](std::initializer_list<const char*> rows) {
        es::Preset p;
        for (const char* row : rows) p.network.emplace_back("geometry.exhaust", row);
        return syn::ParseDrawing(p, "geometry.exhaust");
    };
    es::Preset head;
    head.network.emplace_back("geometry.engine", "valveAngle = 22.5 20");
    head.network.emplace_back("geometry.engine", "valveLength = 105.7 105.5");
    head.network.emplace_back("geometry.engine", "valveAngle = 60 20");
    const auto valves = syn::ParseDrawing(head, "geometry.engine");
    const bool headRead = valves.valveAngle[0] == 22.5 && valves.valveAngle[1] == 20 && std::fabs(valves.valveLength[1] - 0.1055) < 1e-12;
    Check(headRead, "match %.0f (want %.0f)", headRead, 1, "a drawn head reads its valve angles and lengths, and ignores an impossible angle");
    const auto elbow = from({"path = Port1 tail | 0 0 0 40 0 | 1 0 0 40 0.2 | 1 1 0 40 0"});
    const auto shape = syn::MeasureDrawing(elbow.paths[0].stops);
    const bool measured = shape.bends.size() == 1 && shape.bores.size() == 3 &&
        std::fabs(shape.length - (1.6 + kPiD * 0.1)) < 1e-9 && shape.bends[0].degrees == 90 &&
        std::fabs(shape.bends[0].ratio - 5) < 1e-9 && std::fabs(shape.bends[0].fraction - 0.5) < 1e-9 &&
        std::fabs(shape.wallArea - kPiD * 0.04 * shape.length) < 1e-9;
    Check(measured, "length %.9f (want %.9f)", shape.length, 1.6 + kPiD * 0.1, "drawing matches the editor's 90 degree fixture");

    Network drawn, lumped;
    std::string err;
    const std::vector<std::string> rows = {"pipe = port1 tail 2 40", "bend = port1 tail 90 5", "open = tail 1 1 0"};
    const bool built = drawn.Parse(rows, 1, err, 0, kFs, &elbow) && lumped.Parse(rows, 1, err, 1, kFs);
    bool equalElbow = built && drawn.Pipes().size() == 2 && lumped.Pipes().size() == 2;
    if (equalElbow) {
        const auto& n = drawn.Nodes()[drawn.Steps()[0]];
        equalElbow = n.bendK == lumped.Nodes()[lumped.Steps()[0]].bendK;
        for (int i = 0; i < 2; ++i) {
            equalElbow &= drawn.Pipes()[i].len == lumped.Pipes()[i].len &&
                          drawn.Pipes()[i].bendShortening == lumped.Pipes()[i].bendShortening;
        }
    }
    Check(equalElbow, "match %.0f (want %.0f)", equalElbow, 1, "drawn 90 degree bend matches equivalent lumped K and shortening");

    auto axisAtTail = [](const Network& n, float x, float y) {
        for (const auto& node : n.Nodes())
            if (node.name == "tail") return node.hasAxis && node.ax == x && node.ay == y && node.az == 0;
        return false;
    };
    const bool axis = built && axisAtTail(drawn, 0, 1) &&
        drawn.Parse({"pipe = tail port1 2 40", "open = tail 1 1 0", "axis = tail -1 0 0"},
            1, err, 0, kFs, &elbow) && axisAtTail(drawn, -1, 0);
    Check(axis, "axis %.0f (want %.0f)", axis, 1, "the terminal leg supplies the outlet axis and an explicit axis wins");

    const auto profile = from({"path = port1 tail | 0 0 0 40 0 | 1 0 0 80 0 | 2 0 0 40 0"});
    Network sized, explicitSteps;
    bool equalProfile = sized.Parse({"pipe = port1 tail 0.32 40", "closed = tail"}, 1, err, 0, kFs, &profile) &&
        explicitSteps.Parse({"pipe = port1 s1 0.08 50", "pipe = s1 s2 0.08 70", "pipe = s2 s3 0.08 70",
                             "pipe = s3 tail 0.08 50", "step = s1", "step = s2", "step = s3", "closed = tail"},
                            1, err) && sized.Pipes().size() == explicitSteps.Pipes().size();
    if (equalProfile) {
        for (size_t i = 0; i < sized.Pipes().size(); ++i) {
            equalProfile &= std::fabs(sized.Pipes()[i].len - explicitSteps.Pipes()[i].len) < 1e-7f &&
                            std::fabs(sized.Pipes()[i].diam - explicitSteps.Pipes()[i].diam) < 1e-7f &&
                            sized.Nodes()[sized.Pipes()[i].b].step == explicitSteps.Nodes()[explicitSteps.Pipes()[i].b].step;
        }
    }
    Check(equalProfile, "match %.0f (want %.0f)", equalProfile, 1, "drawn bore cells match explicit step pipes");

    const auto tee = from({"path = port1 j | -1 0 0 40 0 | 0 0 0 40 0",
                           "path = j port2 | 0 0 0 40 0 | 0 1 0 40 0",
                           "path = j tail | 0 0 0 40 0 | 1 0 0 40 0"});
    std::vector<std::string> teeRows = {"pipe = port1 j 1 40", "pipe = j port2 1 40",
                                        "pipe = j tail 1 40", "open = tail 1 0 0"};
    auto entries = [&](float straight, float side) {
        for (size_t i = 0; i < drawn.Nodes().size(); ++i) {
            if (drawn.Nodes()[i].name != "j") continue;
            const auto& pipes = drawn.Pipes();
            return pipes[0].LossAt((int)i).entry == straight &&
                   pipes[2].LossAt((int)i).entry == straight && pipes[1].LossAt((int)i).entry == side;
        }
        return false;
    };
    bool merge = drawn.Parse(teeRows, 2, err, 0, kFs, &tee) && entries(0, 0.5f);
    teeRows.push_back("loss = j 2 0.25");
    merge &= drawn.Parse(teeRows, 2, err, 0, kFs, &tee) && entries(0.25f, 0.25f);
    teeRows.back() = "volume = j 1";
    merge &= drawn.Parse(teeRows, 2, err, 0, kFs, &tee) && entries(0.5f, 0.5f);
    Check(merge, "merge %.0f (want %.0f)", merge, 1, "straight and right-angle entry losses, explicit loss and volume precedence");
}

// The plugin reads the game ~174 times a second (a 5 ms sleep) and the audio renders 5 ms blocks: taken at the block,
// the input steps by 0, 1 or 2 readings per block in a ~26 Hz pattern. With captureTime the engine places the readings
// on its clock a fixed lead behind their capture (live 12 ms, replay the poses' 40 ms) and interpolates between them (A);
// a replay's recorded pedal, which moves only every ~17 ms, between its moves (C).
// Measured on the engine's smoothed rpm and throttle at each block: the spread of their per-block steps on a steady ramp.
void ControlGlide()
{
    es::Preset p;
    std::string err;
    if (!es::LoadPreset(L"presets/lancia_stratos_hf.ini", p, err)) { Check(false, "loaded %.0f (want %.0f)", 0, 1, "Stratos preset"); return; }
    struct Run { double rpmSd = 0, thrSd = 0, lag = 0; bool finite = true; };
    auto run = [&](bool timed, int source) {
        Run r;
        Engine e(kFs);
        if (!e.setPreset(p)) { r.finite = false; return r; }
        const int kBlock = 240, blocks = 600;               // 3 s
        const double read = 0.00575;                        // the worker's measured cadence
        double nextRead = 0;
        std::vector<double> rpm, thr;
        float buf[2 * 240];
        for (int b = 0; b < blocks; ++b) {
            const double t = (double)b * kBlock / kFs;
            while (nextRead <= t) {                         // every reading since the last block, in order (the last one wins)
                es::EngineInput in;
                in.active = true; in.source = source; in.throttleConf = 1; in.gear = 4; in.speedKph = 120;
                in.rpm = (float)(5000.0 + 1500.0 * nextRead);
                // The recorded pedal: a 0 -> 1 ramp over 0.5 s from 1 s on, held in 17 ms steps.
                const double held = std::floor(nextRead / 0.017) * 0.017;
                in.throttle = (float)std::min(std::max((held - 1.0) / 0.5, 0.0), 1.0);
                in.captureTime = timed ? 100.0 + nextRead : -1.0;   // any clock origin
                e.setInput(in);
                nextRead += read + ((int)(nextRead / read) % 2 ? 0.0002 : -0.0002);   // Sleep's jitter
            }
            e.render(buf, kBlock);
            for (float v : buf) r.finite &= std::isfinite(v);
            const es::EngineStatus s = e.status();
            rpm.push_back(s.rpm); thr.push_back(s.throttle);
        }
        auto spread = [](const std::vector<double>& x, size_t a, size_t b) {
            double m = 0, q = 0; const size_t n = b - a - 1;
            for (size_t i = a + 1; i < b; ++i) m += x[i] - x[i - 1];
            m /= n;
            for (size_t i = a + 1; i < b; ++i) q += (x[i] - x[i - 1] - m) * (x[i] - x[i - 1] - m);
            return std::sqrt(q / n);
        };
        r.rpmSd = spread(rpm, 100, 180);                    // 0.5 - 0.9 s: the rpm ramp alone
        r.thrSd = spread(thr, 210, 290);                    // 1.05 - 1.45 s: the pedal ramp
        r.lag = (5000.0 + 1500.0 * (179 * kBlock + kBlock) / kFs - rpm[179]) / 1500.0;   // s behind the true ramp
        return r;
    };
    const Run oldLive = run(false, 0), live = run(true, 0), oldReplay = run(false, 1), replay = run(true, 1);
    const bool finite = oldLive.finite && live.finite && oldReplay.finite && replay.finite;
    Check(finite, "finite %.0f (want %.0f)", finite, 1, "control glide: finite output");
    Check(live.rpmSd < 0.25 * oldLive.rpmSd, "rpm step spread %.3f rpm per block (stepping: %.3f)", live.rpmSd, oldLive.rpmSd,
          "control glide, live: 174 Hz readings no longer step the rpm unevenly at the 200 Hz blocks");
    Check(replay.rpmSd < 0.25 * oldReplay.rpmSd, "rpm step spread %.3f rpm per block (stepping: %.3f)", replay.rpmSd,
          oldReplay.rpmSd, "control glide, replay: the same");
    Check(replay.thrSd < 0.25 * oldReplay.thrSd, "throttle step spread %.5f per block (stepping: %.5f)", replay.thrSd,
          oldReplay.thrSd, "control glide, replay: a recorded pedal's 17 ms steps are interpolated");
    Check(live.lag - oldLive.lag < 0.015, "%.4f s behind the true rpm (stepping: %.4f s)", live.lag, oldLive.lag,
          "control glide, live: the lead adds ~12 ms");
    Check(std::fabs(replay.lag - oldReplay.lag - 0.04) < 0.008, "%.4f s behind the true rpm (stepping: %.4f s)", replay.lag,
          oldReplay.lag, "control glide, replay: the camera poses' 40 ms lead, so sound and picture agree");
}

// The exhaust's walls: the modes against the tube formulas' known values, then the sound in the engine.
void PipeWallSound()
{
    using syn::PipeWalls;
    using syn::WallMaterial;
    constexpr double kPi = syn::kDrawingPi;
    const auto& steel = *WallMaterial::Find("steel");
    // A thin ring, R = 50 mm, h = 2 mm: Love's n = 2, f = 2.683 / (2 pi) sqrt(E h^2 / (12 rho R^4)).
    const double ring = 2.683 / (2 * kPi) * std::sqrt(205e9 * 4e-6 / (12 * 7850 * std::pow(0.05, 4)));
    { const double got = PipeWalls::RingHz(2, 0.05, 0.002, steel.young, steel.density), want = ring; Check(std::fabs(got - want) < 0.002 * ring, "%.4f (want %.4f)", got, want, "ovalling frequency of a steel ring (Hz)"); }
    // A clamped tube, L = 1 m, r = 25 mm: f1 = 22.37 / (2 pi L^2) r sqrt(E / (2 rho)).
    const double beam = 22.37 / (2 * kPi) * 0.025 * std::sqrt(205e9 / (2 * 7850));
    { const double got = PipeWalls::BendingHz(1, 0.025, 1, steel.young, steel.density), want = beam; Check(std::fabs(got - want) < 0.01 * beam, "%.4f (want %.4f)", got, want, "bending frequency of a clamped steel tube (Hz)"); }
    // Radiation of a slender oscillating cylinder: pi (k a)^3 / 2.
    { const double got = PipeWalls::Efficiency(1, 0.1), want = kPi * 0.001 / 2; Check(std::fabs(got - want) < 1e-5, "%.4f (want %.4f)", got, want, "radiation efficiency of an oscillating cylinder at k a = 0.1"); }

    es::Preset p;
    std::string err;
    if (!es::LoadPreset(L"presets/skoda_fabia_rs_rally2.ini", p, err)) { Check(false, "loaded %.0f (want %.0f)", 0, 1, "Fabia preset"); return; }
    auto render = [&](const char* material, float mm, std::vector<float>& exhaust) {
        p.exhaustMaterial = material; p.manifoldMaterial = "";
        p.exhaustWallMm = mm; p.manifoldWallMm = 0;
        Engine e(kFs);
        if (!e.setPreset(p)) return false;
        es::EngineInput in;
        in.active = true; in.rpm = 5000; in.throttle = 1; in.gear = 4;
        std::vector<float> out(960), stem(480);
        syn::Stems st;
        st.source[syn::Stems::kExhaust] = stem.data();
        exhaust.clear();
        for (int i = 0; i < 150; ++i) {
            e.setInput(in);
            e.render(out.data(), 480, &st);
            for (float x : out) if (!std::isfinite(x)) return false;
            if (i >= 50) exhaust.insert(exhaust.end(), stem.begin(), stem.end());
        }
        return true;
    };
    std::vector<float> silent, thin, thick, light;
    const bool ok = render("", 1, silent) && render("stainless", 1, thin) && render("stainless", 3, thick) && render("titanium", 1, light);
    Check(ok, "rendered %.0f (want %.0f)", ok, 1, "Fabia with silent, thin, thick and titanium walls");
    if (!ok) return;
    auto level = [&](const std::vector<float>& x) {   // what the walls add to the exhaust, dB re its level
        double add = 0, all = 0;
        for (size_t i = 0; i < x.size(); ++i) { add += std::pow((double)x[i] - silent[i], 2); all += (double)silent[i] * silent[i]; }
        return 10 * std::log10(add / all + 1e-30);
    };
    const double a = level(thin), b = level(thick), c = level(light);
    Check(b < a - 3, "%.1f dB (1 mm: %.1f dB)", b, a, "a 3 mm wall radiates less than a 1 mm one");
    Check(c > a + 1, "%.1f dB (stainless: %.1f dB)", c, a, "a lighter titanium wall radiates more than a stainless one");
    Check(a > -60 && a < 0, "%.1f dB (under %.0f)", a, 0, "the walls stay under the exhaust's open end");

    // With shape off the drawing only places the walls: the open ends sound as without it.
    es::Preset plain;
    if (es::LoadPreset(L"presets/toyota_gr_yaris_rally2.ini", plain, err)) {
        p = plain;
        std::vector<float> bare, walled;
        const bool built = plain.shape == 0 && render("", 1, bare) && render("stainless", 1, walled);
        double add = 0, all = 0;
        for (size_t i = 0; built && i < bare.size(); ++i) { add += std::pow((double)walled[i] - bare[i], 2); all += (double)bare[i] * bare[i]; }
        Check(built && add > 0 && add < 0.1 * all, "%.1f dB (under %.0f)", 10 * std::log10(add / (all + 1e-30) + 1e-30), -10, "the Yaris' walls sound with its shape off");
    }

    p.exhaustMaterial = "cheese";
    Engine refused(kFs);
    const bool taken = refused.setPreset(p);
    Check(!taken, "taken %.0f (want %.0f)", taken, 0, "an unknown exhaust material is refused");
}

// The recording for the sound view: the pressure at the pipes' ends is the network's own, a pulse in a pipe moves at the
// speed of sound, and the sound is the same with and without.
void WaveRecording()
{
    es::Preset p;
    std::string err;
    if (!es::LoadPreset(L"presets/skoda_fabia_rs_rally2.ini", p, err)) { Check(false, "loaded %.0f (want %.0f)", 0, 1, "Fabia preset"); return; }
    Engine plain(kFs), recorded(kFs);
    const bool built = plain.setPreset(p) && recorded.setPreset(p);
    Check(built, "built %.0f (want %.0f)", built, 1, "two Fabias");
    if (!built) return;
    auto waves = std::make_shared<syn::WaveCapture>(kFs);
    bool same = true;
    es::EngineInput in;
    in.active = true; in.rpm = 3000; in.throttle = 1; in.gear = 4; in.speedKph = 60;
    for (int i = 0; i < 100; ++i) {
        if (i == 60) recorded.captureWaves(waves);
        float x[960], y[960];
        plain.setInput(in); recorded.setInput(in);
        plain.render(x, 480); recorded.render(y, 480);
        same &= std::memcmp(x, y, sizeof(x)) == 0;
    }
    Check(same, "same %.0f (want %.0f)", same, 1, "recording the waves changes no output sample");
    const int frames = (int)waves->frames;
    Check(waves->described && !waves->ended && frames == 9600, "%.0f frames (want %.0f)", frames, 9600, "0.4 s is recorded at 24 kHz");
    if (!waves->described || frames != 9600 || waves->room < frames) return;
    { const double got = waves->start + (double)frames / waves->rate; Check(std::fabs(got - recorded.clock()) < 1e-6, "%.6f s (want %.6f)", got, recorded.clock(), "the recording keeps the engine's clock"); }
    for (auto kind : {syn::WaveCapture::kExhaustEnd, syn::WaveCapture::kIntakeEnd, syn::WaveCapture::kWall, syn::WaveCapture::kTurbo,
                      syn::WaveCapture::kGearbox, syn::WaveCapture::kPump, syn::WaveCapture::kFrontTyres, syn::WaveCapture::kRearTyres}) {
        double power = 0;
        for (const auto& s : waves->sources) if (s.kind == kind && s.gain > 0) for (int i = 0; i < frames; ++i) power += std::pow(waves->Frame(i)[s.offset], 2.0);
        Check(power > 1e-6, "power %.3g, part %.0f", power, (double)kind, "a running part sends out sound in the recording");
    }

    // The longest exhaust pipe: the delay between two points along the wave, from the cross-correlation's peak.
    const syn::WaveCapture::Line* line = nullptr;
    for (const auto& l : waves->lines) if (l.exhaust && (!line || l.points > line->points)) line = &l;
    const int from = line->points / 4, to = 3 * line->points / 4;
    double best = -1e300;
    int lag = 0;
    for (int d = -300; d <= 300; ++d) {
        double sum = 0, n1 = 0, n2 = 0;
        for (int i = 301; i + 300 < frames; ++i) {
            const double u = waves->Frame(i)[line->offset + from] - waves->Frame(i - 1)[line->offset + from];
            const double v = waves->Frame(i + d)[line->offset + to] - waves->Frame(i + d - 1)[line->offset + to];
            sum += u * v; n1 += u * u; n2 += v * v;
        }
        sum /= std::sqrt(n1 * n2);
        if (sum > best) { best = sum; lag = d; }
    }
    const double metres = (to - from) * 0.05, speed = metres / (std::max(lag, 1) / (double)waves->rate);
    Check(lag > 0 && speed > 340 && speed < 900, "%.0f m/s over %.2f m", speed, metres, "the pulses run down the exhaust at the hot gas's speed of sound");
    double crank = 0;
    for (int i = 1; i < frames; ++i) crank += std::remainder(waves->Frame(i)[waves->motionOffset] - waves->Frame(i - 1)[waves->motionOffset], 720.0);
    { const double got = crank / 360, want = 3000.0 / 60 * 0.4; Check(std::fabs(got - want) < 0.05, "%.4f (want %.4f)", got, want, "crank turns in the recording"); }
}

// The app's clock: at real time the engine's own sound, slowed down the same sound lower, without a click or an overload.
void SlowMotion()
{
    es::Preset p;
    std::string err;
    if (!es::LoadPreset(L"presets/skoda_fabia_rs_rally2.ini", p, err)) { Check(false, "loaded %.0f (want %.0f)", 0, 1, "Fabia preset"); return; }
    auto plain = std::make_unique<Engine>(kFs), slowed = std::make_unique<Engine>(kFs);
    const bool built = plain->setPreset(p) && slowed->setPreset(p);
    Check(built, "built %.0f (want %.0f)", built, 1, "two Fabias");
    if (!built) return;
    es::EngineInput in;
    in.active = true; in.rpm = 4000; in.throttle = 1; in.gear = 0;
    plain->setInput(in); slowed->setInput(in);
    for (Engine* e : {plain.get(), slowed.get()}) { e->setInteriorMix(0); e->setLoudness(110); }
    auto player = std::make_unique<app::Player>(*slowed, (int)kFs);
    static constexpr int block = 480;
    const auto play = [&](double seconds, std::vector<float>& left) {
        float x[2 * block];
        for (int i = 0; i < (int)(seconds * kFs / block); ++i) {
            slowed->setInput(in);
            player->Render(x, block);
            for (int k = 0; k < block; ++k) left.push_back(x[2 * k]);
        }
    };
    std::vector<float> straight, real;
    for (int i = 0; i < 200; ++i) {
        float x[2 * block];
        plain->setInput(in);
        plain->render(x, block);
        for (int k = 0; k < block; ++k) straight.push_back(x[2 * k]);
    }
    play(2, real);
    // The player reads a little behind what is made: the same samples, some later.
    double least = 1e300;
    for (int late = 0; late < 64; ++late) {
        double off = 0, all = 1e-30;
        for (int i = 48000; i < 90000; ++i) { off += std::pow(real[i] - straight[i - late], 2.0); all += std::pow(straight[i - late], 2.0); }
        least = std::min(least, off / all);
    }
    Check(10 * std::log10(least + 1e-30) < -60, "%.0f dB (want < %.0f)", 10 * std::log10(least + 1e-30), -60, "at real time the player changes nothing");

    const auto steepest = [](const std::vector<float>& x, size_t from) {
        double most = 0;
        for (size_t i = std::max<size_t>(from, 1); i < x.size(); ++i) most = std::max(most, std::fabs((double)x[i] - x[i - 1]));
        return most;
    };
    const double usual = steepest(real, 48000);
    const double firing = 4000.0 / 60 * p.cylinders() / 2;
    for (double speed : {0.5, 0.2, 0.05}) {
        std::vector<float> x;
        player->SetSpeed(speed);
        const double from = player->Made().time;
        play(2, x);
        const double passed = player->Made().time - from;
        Check(std::fabs(passed - 2 * speed) < 0.1, "%.3f s (want %.3f)", passed, 2 * speed, "engine time gone by in 2 s");
        double most = 0;
        for (float v : x) most = std::max(most, (double)std::fabs(v));
        Check(most < 0.99, "%.2f (want < %.2f)", most, 0.99, "slowed sound stays below full scale");
        Check(steepest(x, 0) < 1.5 * usual, "%.4f (want < %.4f)", steepest(x, 0), 1.5 * usual, "no click while time slows down");
        if (speed < 0.3) continue;
        const std::vector<float> tail(x.end() - 36000, x.end());
        const double tone = Peak(tail, firing * speed * 0.8, firing * speed * 1.2);
        Check(std::fabs(tone / (firing * speed) - 1) < 0.02, "%.1f Hz (want %.1f)", tone, firing * speed, "the firing tone at half speed is an octave lower");
    }
    std::vector<float> x;
    player->SetSpeed(0);
    play(1.5, x);
    double rest = 0;
    for (size_t i = x.size() - 4800; i < x.size(); ++i) rest = std::max(rest, (double)std::fabs(x[i]));
    const double stood = player->Made().time;
    Check(rest < 1e-3, "%.5f (want < %.5f)", rest, 1e-3, "paused it is silent");
    player->Nudge(0.0001);
    play(0.02, x);
    Check(std::fabs(player->Made().time - stood - 0.0001) < 1e-6, "%.6f s (want %.6f)", player->Made().time - stood, 0.0001, "a step moves the engine on");
}

// The engine's vibrating masses (Structure.h) against what can be worked out by hand.
void VibratingMasses()
{
    // An engine of n cylinders with no gas in it: the pistons' inertia alone.
    const auto shaken = [](int n, float rpm, auto change, double hz) {
        es::Preset P;
        P.firingAngles.clear();
        for (int i = 0; i < n; ++i) P.firingAngles.push_back(n == 4 ? std::vector<float>{0, 540, 180, 360}[i] : 720.0f * i / n);
        P.bore = 0.086f; P.stroke = 0.086f; P.conrod = 0.145f; P.pistonMass = 0.5f; P.engineMass = 140;
        P.blockResHz = {420, 1150, 2600};
        change(P);
        Geometry g;
        g.Build(P);
        Structure s;
        s.Init(P, g, kFs);
        std::vector<Cylinder> cyls(n);
        double re = 0, im = 0;
        const int run = 96000;
        for (int i = 0; i < 2 * run; ++i) {
            const double turns = i * (double)rpm / 60 / kFs;
            const float y = s.Run(cyls, (float)std::fmod(turns * 360, 720.0), rpm);
            if (i >= run) { re += y * std::cos(2 * kPiD * hz * i / kFs); im += y * std::sin(2 * kPiD * hz * i / kFs); }
        }
        return 2 * std::hypot(re, im) / run;
    };
    const auto same = [](es::Preset&) {};
    // A four's pistons leave 4 m r w^2 (r / l) at twice the crank's speed. A shaking body of volume V sends out
    // p = rho V a w / (4 pi c) along its axis, 1 / sqrt 3 of it on average; it weakens past 280 Hz.
    const double w = 6000 * kPiD / 30, force = 4 * 0.5 * 0.043 * w * w * (0.043 / 0.145), f2 = 200;
    const double want = 1.2 * (1.5 / 1900) * force * 2 * w / (4 * kPiD * 343 * std::sqrt(3.0)) / std::hypot(1.0, f2 / 280);
    const double four = shaken(4, 6000, same, f2);
    Check(std::fabs(20 * std::log10(four / want)) < 0.5, "%.3f Pa at 1 m (want %.3f)", four, want, "a four's second-order shake against the hand calculation");
    Check(shaken(4, 6000, same, 100) < 0.01 * four, "%.5f Pa (want < %.5f)", shaken(4, 6000, same, 100), 0.01 * four, "a four's first order cancels");
    const double heavy = shaken(4, 6000, [](es::Preset& P) { P.pistonMass = 1.0f; }, f2);
    Check(std::fabs(heavy / four - 2) < 0.01, "x%.3f (want x%.0f)", heavy / four, 2, "pistons twice as heavy shake twice as hard");
    const double faster = shaken(4, 3000, same, 100);
    Check(four / faster > 6 && four / faster < 8, "x%.2f (want x%.1f)", four / faster, 7.2, "the shake grows with the cube of the speed, less the engine's own size");

    // The castings under the same pressure every cycle: a block keeps its shape, so each cycle sounds much like the last.
    // Drawn anew every cycle the likeness was 0.3, and a bonnet camera heard a badly tuned radio.
    {
        es::Preset P;
        P.firingAngles = {0, 540, 180, 360};
        P.pistonMass = 0.001f;
        P.blockResHz = {440, 1200, 2700};
        Geometry g;
        g.Build(P);
        Structure s;
        s.Init(P, g, kFs);
        std::vector<Cylinder> cyls(4);
        const int cycle = 960, cycles = 100;   // 6000 rpm
        std::vector<double> y(cycle * cycles);
        for (int i = 0; i < (int)y.size(); ++i) {
            for (int c = 0; c < 4; ++c) {
                const double deg = std::fmod(i * 0.75 - P.firingAngles[c] + 1440, 720.0);
                if (deg < 0.75) s.Redraw(c);
                cyls[c].p = (float)(1e5 + 1e7 * std::exp(-std::pow((deg - 40) / 12, 2)));
            }
            y[i] = s.Run(cyls, (float)std::fmod(i * 0.75, 720.0), 6000);
        }
        double both = 0, own = 0;
        for (int i = 10 * cycle; i + cycle < (int)y.size(); ++i) { both += y[i] * y[i + cycle]; own += y[i] * y[i]; }
        Check(both / own > 0.75 && both / own < 0.98, "%.2f (want %.2f)", both / own, 0.88, "the castings sound alike from one cycle to the next");
    }

    // In the running engine: every part of it can be switched off, and is silent then.
    es::Preset p;
    std::string err;
    if (!es::LoadPreset(L"presets/skoda_fabia_rs_rally2.ini", p, err)) { Check(false, "loaded %.0f (want %.0f)", 0, 1, "Fabia preset"); return; }
    const auto block = [&](es::Preset q) {
        auto e = std::make_unique<Engine>(kFs);
        if (!e->setPreset(q)) return -1.0;
        es::EngineInput in;
        in.active = true; in.rpm = 5500; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        std::vector<float> out(960), stem(480);
        double sum = 0;
        for (int i = 0; i < 200; ++i) {
            Stems st;
            st.source[2] = stem.data();
            e->setInput(in);
            e->render(out.data(), 480, &st);
            if (i >= 100) for (float v : stem) sum += (double)v * v / 48000;
        }
        return 10 * std::log10(sum + 1e-30) + q.fullScaleDb;
    };
    const double on = block(p);
    es::Preset q = p;
    q.engineMass = 4 * (50 + 45 * 1.62f);
    const double iron = block(q);
    Check(on > 90 && on < 104, "%.1f dB (want about %.0f)", on, 97, "the engine's castings at full load, 1 m away");
    Check(iron < on - 8 && iron > on - 14, "%.1f dB against %.1f", iron, on, "an engine four times as heavy is some 12 dB quieter");
}

void LoadEveryPreset()
{
    int loaded = 0, count = 0;
    for (const auto& entry : std::filesystem::directory_iterator("presets")) {
        if (entry.path().extension() != ".ini") continue;
        ++count;
        es::Preset p;
        std::string err;
        if (es::LoadPreset(entry.path().wstring(), p, err) && err.empty()) ++loaded;   // a warning (an unknown key) fails too
        else std::printf("      %s: %s\n", entry.path().string().c_str(), err.c_str());
    }
    Check(count > 0 && loaded == count, "%.0f of %.0f presets", loaded, count, "all presets load without a warning");
}

// Preset values went in unchecked (atof: "0.08x" read as 0.08, "nan" as NaN), and bore = 0 or a NaN
// firing angle built an engine that played NaN. Now LoadPreset refuses them, and so does setPreset, which keeps the
// last good engine playing.
void AuditBoundaries()
{
    const auto file = L"presets/skoda_fabia_rs_rally2.ini";
    es::Preset p;
    p.name = "previous preset";
    std::string err;
    bool atomic = true;
    for (const char* setting : {"roadNoiseDb=1e9", "rsfCarIds=1e20", "rsfCarIds=2.5", "cabinEq=500,300",
                                "torqueRpm=1000,500", "gearTorque=invalid", "roadSurface=invalid"}) {
        atomic &= !es::LoadPreset(file, p, err, {setting}) && p.name == "previous preset";
    }
    Check(atomic, "%.0f", atomic, 1, "invalid overrides are refused atomically");
    Limiter lim;
    lim.Set(kFs);
    bool finite = true;
    for (int i = 0; i < 500; ++i) {
        float l = i == 0 ? std::numeric_limits<float>::infinity() : 0.2f;
        float r = i == 0 ? std::numeric_limits<float>::quiet_NaN() : -0.2f;
        lim.Run(l, r);
        finite &= std::isfinite(l) && std::isfinite(r);
        if (i > lim.Delay()) finite &= l == 0.2f && r == -0.2f;
    }
    Check(finite, "%.0f", finite, 1, "limiter contains invalid channels and recovers on finite input");
    Network pipe = Make({"pipe = port1 tip 5 50", "open = tip 0 0 0"}, 1, 0, 900);
    float before = pipe.Pipes()[0].fwd.d;
    pipe.SetGas(300, 300, 1, kAtm, 1.4f);
    pipe.Arrive();
    float delta = pipe.Pipes()[0].fwd.d - before;
    Check(delta > 0 && delta < 0.901f, "%.5f", delta, 0.9, "ordinary pipe cooling keeps the read head moving forward");
    Network net;
    bool serial = net.Parse({"pipe = port1 itb 0.2 40", "pipe = itb thr 0.3 50", "pipe = thr mouth 0.3 50",
                             "open = mouth 0 0 0", "plate = itb", "throttle = thr"}, 1, err);
    if (serial) net.SplitIntake();
    Check(serial && !net.SetupPlates(true, err), "%.0f", serial, 1, "serial throttle plates require a separate pressure zone");
    bool port = net.Parse({"pipe = port1junk tip 0.2 50", "open = tip 0 0 0"}, 1, err);
    Check(!port, "%.0f", port, 0, "network rejects an incomplete port number");
}

void BadPreset()
{
    namespace fs = std::filesystem;
    const fs::path file = fs::temp_directory_path() / "SynthTest_BadPreset.ini";
    auto load = [&](const char* text) {
        { std::ofstream f(file); f << text; }
        es::Preset p; std::string err;
        return es::LoadPreset(file.wstring(), p, err);
    };
    const bool good = load("firingAngles = 0, 180, 360, 540\nbore = 0.086\n");
    const bool junk = load("firingAngles = 0, 180, 360, 540\nbore = 0.086x\n");
    const bool nanNum = load("firingAngles = 0, 180, 360, 540\nbore = nan\n");
    const bool zero = load("firingAngles = 0, 180, 360, 540\nbore = 0\n");
    const bool nanList = load("firingAngles = 0, 180, nan, 540\n");
    fs::remove(file);
    Check(good && !junk && !nanNum && !zero && !nanList, "refused %.0f of 4 bad files (want %.0f), the good one taken",
          (double)(!junk + !nanNum + !zero + !nanList), 4, "LoadPreset: trailing junk, NaN, bore 0 and a NaN firing angle refused");

    Engine e(48000);
    e.setPreset(SmallEngine());
    es::EngineInput in; in.rpm = 4000; in.throttle = 1; in.active = true;
    e.setInput(in);
    std::vector<float> buf(2 * 480);
    for (int b = 0; b < 50; ++b) e.render(buf.data(), 480);
    es::Preset bore0 = SmallEngine(); bore0.bore = 0;
    es::Preset nanAngle = SmallEngine(); nanAngle.firingAngles[2] = std::numeric_limits<float>::quiet_NaN();
    int taken = e.setPreset(bore0) + e.setPreset(nanAngle);
    long nonFinite = 0;
    double sum = 0;
    for (int b = 0; b < 50; ++b) {
        e.render(buf.data(), 480);
        for (float s : buf) { nonFinite += !std::isfinite(s); sum += (double)s * s; }
    }
    Check(taken == 0 && nonFinite == 0 && sum > 0, "%.0f taken, %.0f non-finite samples (want 0)", taken, (double)nonFinite,
          "setPreset refuses bore 0 and a NaN firing angle and keeps playing the last good engine");

    // A step (a head/manifold joint) is a change of section between two pipes: on a three-pipe node, on a plate or
    // on the throttle it is refused.
    Network net;
    std::string nerr;
    const bool three = net.Parse({"pipe = port1 j 0.2 40", "pipe = j a 0.2 40", "pipe = j b 0.2 40", "step = j"}, 1, nerr);
    const std::string threeErr = nerr;
    const bool plate = net.Parse({"pipe = port1 j 0.2 40", "pipe = j a 0.2 40", "plate = j", "step = j"}, 1, nerr);
    const bool thr = net.Parse({"pipe = port1 j 0.2 40", "pipe = j a 0.2 40", "throttle = j", "step = j"}, 1, nerr);
    const bool one = net.Parse({"pipe = port1 j 0.2 40", "step = j"}, 1, nerr);
    Check(!three && !plate && !thr && !one, "%.0f of 4 bad graphs taken (want %.0f)", (double)(three + plate + thr + one), 0,
          "network: a step on a three-pipe node, on a plate, on the throttle or on one pipe is refused");
    if (three) std::printf("      %s\n", threeErr.c_str());
}

// A hot reload kept the tester's gear, and a preset with fewer ratios then indexed past them.
void DriveSimReload()
{
    es::Preset P;
    P.simGearRatios = {3.0f, 2.0f, 1.5f, 1.2f, 1.0f, 0.9f};
    es::DriveSim s;
    s.reset(P);
    for (int g = 0; g < 6; ++g) {
        s.shiftUp();
        for (int k = 0; k < 100; ++k) s.step(0.001f);
    }
    const int before = s.gear();
    es::Preset Q = P;
    Q.simGearRatios = {3.0f, 2.0f, 1.5f};
    s.shiftDown();   // a shift pending as the preset changes
    s.setPreset(Q);
    for (int k = 0; k < 100; ++k) s.step(0.001f);
    Check(before == 7 && s.gear() <= 4 && std::isfinite(s.rpm()), "gear %.0f after the reload (want <= %.0f)", s.gear(), 4,
          "tester: a reload to fewer gear ratios moves the gear into them");
}

// An intake with no open end reaching the ports was taken. Its supply capacity is 0, the restrictor cap
// divided by it (0/0: NaN, which every comparison then ignored), and the manifold breathed from the boost map anyway:
// a sealed engine at full power. It must be refused.
void SealedIntake()
{
    es::Preset P = SmallEngine();
    for (auto& kv : P.network)
        if (kv.first == "network.intake" && kv.second.rfind("open = mouth", 0) == 0) kv.second = "closed = mouth";
    Engine e(48000);
    const bool taken = e.setPreset(P);
    Check(!taken, "taken %.0f (want %.0f)", taken, 0, "an intake no air can reach the ports from is refused");
    if (!taken) std::printf("      %s\n", e.error().c_str());
}

// The burn's angle wraps from +360 to -360 at gas-exchange TDC before the next cycle begins, and an
// unfinished burn then read a burned fraction of 0: the heat it had released was taken back out of the gas. With the
// valves shut and no wall heat, internal energy plus work done can only grow over a burn.
void BurnNeverReturns()
{
    es::Preset P;
    P.bore = 0.086f; P.stroke = 0.086f; P.conrod = 0.145f; P.compressionRatio = 10.0f;
    P.exhaustValveDiam = 0; P.intakeValveDiam = 0;   // valves never open
    P.heatTransfer = 0; P.octane = 0;
    P.wiebeA = 1; P.wiebeM = 0;                      // slow: ~41% burned by gas-exchange TDC
    Geometry g;
    g.Build(P);
    Cylinder cy;
    float th = 600.1f;   // the step that crosses 360 lands past it (not on it, where the angle hasn't wrapped yet)
    cy.V = Geometry::At(g.vol, th);
    cy.T = 400; cy.p = kAtm; cy.m = cy.p * cy.V / (kR * cy.T);
    cy.pr = cy.p; cy.Vr = cy.V; cy.Tr = cy.T;
    cy.fire = true; cy.started = false; cy.xb = 0; cy.fresh = 1; cy.fuel = 1;
    cy.spark = -18; cy.burn = 720;
    cy.thPrev = th;
    Port e, in;
    const float rpm = 3000, dt = 1.0f / kFs;
    double worst = 0, released = 0;
    bool wrapped = false;
    for (int s = 0; s < 4000 && !wrapped; ++s) {   // through firing TDC to just past gas-exchange TDC
        th += rpm / 60.0f * 360.0f * dt;
        if (th >= 720.0f) th -= 720.0f;
        const double u0 = (double)cy.m * kCv * cy.T, V0 = cy.V, p0 = cy.p;
        wrapped = cy.Step(g, P, th, rpm, dt, e, in);
        const double gain = (double)cy.m * kCv * cy.T - u0 + 0.5 * (p0 + cy.p) * (cy.V - V0);
        worst = std::min(worst, gain);
        released += gain;
    }
    Check(wrapped && worst > -1.0 && released > 100.0, "worst step %.2f J (want > -%.0f J)", worst, 1,
          "an unfinished burn keeps the heat it released across gas-exchange TDC");
}

// Stereo width, cabin reverb and the outdoor field rebuilt the whole engine: a fresh state, its cycle
// count, spool and manifold from rest, mid-pull. A spatial change must leave the engine running and still take effect
// (width 0: mono outside).
void SpatialKeepsEngine()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 8;
    Engine e(48000);
    e.setPreset(P);
    e.setInteriorMix(0);
    es::EngineInput in; in.rpm = 5000; in.throttle = 1; in.active = true;
    e.setInput(in);
    std::vector<float> buf(2 * 240);
    for (int b = 0; b < 400; ++b) e.render(buf.data(), 240);   // 2 s: spooled up
    const es::EngineStatus before = e.status();
    const bool taken = e.setSpatial(0, 0.2f, 12);   // was e.setPreset(P with these three keys), as the plugin did
    for (int b = 0; b < 10; ++b) e.render(buf.data(), 240);   // 50 ms
    const es::EngineStatus after = e.status();
    for (int b = 0; b < 100; ++b) e.render(buf.data(), 240);
    double side = 0, mid = 0;
    for (int b = 0; b < 20; ++b) {
        e.render(buf.data(), 240);
        for (int k = 0; k < 240; ++k) { side = std::max(side, (double)std::fabs(buf[2 * k] - buf[2 * k + 1])); mid += std::fabs(buf[2 * k]); }
    }
    const double mapDrop = 1.0 - after.map / before.map;
    Check(taken && after.cycles0 > before.cycles0 && std::fabs(mapDrop) < 0.03 && side == 0 && mid > 0,
          "manifold %.1f%% lower 50 ms after the change (want < %.0f%%)", 100 * mapDrop, 3,
          "a spatial change keeps the engine running (cycles, boost) and takes effect (width 0: mono)");
    std::printf("      cycles %d -> %d, L-R %.3g\n", before.cycles0, after.cycles0, side);
}

// A preset the engine can't build must be refused, and a good one taken after it.
void EngineRefuses()
{
    es::Preset bad = SmallEngine();
    bad.network.push_back({"network.exhaust", "bogus = coll"});
    es::Preset bore0 = SmallEngine(); bore0.bore = 0;
    Engine e(48000);
    const bool network = !e.setPreset(bad) && !e.error().empty(), range = !e.setPreset(bore0) && !e.error().empty();
    const bool good = e.setPreset(SmallEngine());
    Check(network && range && good, "%.0f of 3 right (want %.0f)", (double)(network + range + good), 3,
          "setPreset: false for a bad network or value, true for a good preset after them");
}

// ---- Realism upgrade: camera receivers, lifecycle, network directives, powertrain ----

// A world-space camera frame: the car at x along +x (heading +x), the mic at mic with its forward along fwd (z up).
es::CameraFrame Frame(double t, es::ListenerRole role, es::Vec3 car, es::Vec3 mic, double micYaw = 0, uint32_t cut = 0)
{
    es::CameraFrame f;
    f.valid = true; f.audioTime = t; f.captureTime = t; f.role = role; f.cutId = cut;
    f.car.p = car; f.car.q = es::Quat();
    f.mic.p = mic; f.mic.q = es::Quat::Yaw(micYaw);
    return f;
}

struct WorldRun {
    std::vector<float> out, src[Stems::kSources], rcv[Stems::kReceivers];
    std::vector<es::EngineStatus> st;
};
// Renders seconds of P with a constant engine input and the frame frameAt(t) given every block (the tester's way),
// capturing the stems when asked.
template <class F>
WorldRun RenderWorld(const es::Preset& P, const es::EngineInput& base, double seconds, F frameAt, bool stems = true, int blk = 240,
                     float mix = -1)
{
    Engine e(48000);
    e.setPreset(P);
    if (mix >= 0) e.setInteriorMix(mix);
    WorldRun w;
    const int total = (int)(seconds * 48000);
    std::vector<float> buf(2 * blk), s[Stems::kSources], r[Stems::kReceivers];
    Stems st;
    for (int i = 0; i < Stems::kSources; ++i) { s[i].resize(blk); st.source[i] = s[i].data(); }
    for (int i = 0; i < Stems::kReceivers; ++i) { r[i].resize(2 * blk); st.receiver[i] = r[i].data(); }
    for (int k = 0; k < total; k += blk) {
        es::EngineInput in = base;
        in.camera = frameAt(k / 48000.0);
        e.setInput(in);
        e.render(buf.data(), blk, stems ? &st : nullptr);
        w.out.insert(w.out.end(), buf.begin(), buf.end());
        if (stems) {
            for (int i = 0; i < Stems::kSources; ++i) w.src[i].insert(w.src[i].end(), s[i].begin(), s[i].end());
            for (int i = 0; i < Stems::kReceivers; ++i) w.rcv[i].insert(w.rcv[i].end(), r[i].begin(), r[i].end());
        }
        w.st.push_back(e.status());
    }
    return w;
}

// The same on the Fabia preset, with every voice live: what the outside mic's place
// does to the mix it actually plays. Ahead the engine sources stay within reach of the exhaust, behind they are far
// under it.
void OutsideBalanceFabia()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    es::EngineInput base; base.active = true; base.rpm = 6000; base.throttle = 1; base.gear = 4; base.speedKph = 100;
    base.coolantC = 90;
    const wchar_t* name[6] = {L"exhaust", L"intake", L"block", L"turbo", L"gearbox", L"ancillary"};
    double pw[6][2] = {};
    for (int v = 0; v < 6; ++v) {
        Engine e(48000);
        e.setPreset(P);
        e.setInteriorMix(0);
        es::MixTrim t;
        t.exhaust = v == 0; t.intake = v == 1; t.mech = v == 2;
        t.turbo = v == 3; t.gearbox = v == 4; t.ancillary = v == 5;
        e.setMixTrim(t);
        for (int side = 0; side < 2; ++side) {
            es::EngineInput q = base;
            q.listenerSet = true;
            q.listenerX = side == 0 ? 6.0f : -6.0f;
            q.listenerY = 0; q.listenerZ = 1.5f; q.listenerYawDeg = side == 0 ? 180.0f : 0.0f;
            q.listenerJump = true;
            e.setInput(q);
            std::vector<float> buf(480);
            double sum = 0;
            for (int b = 0; b < 200; ++b) {
                e.render(buf.data(), 240);
                if (b >= 100) for (float x : buf) sum += (double)x * x;
            }
            pw[v][side] = sum;
        }
    }
    double total[2] = {0, 0};
    for (int v = 0; v < 6; ++v) for (int s = 0; s < 2; ++s) total[s] += pw[v][s];
    for (int v = 0; v < 6; ++v)
        std::printf("      %-9ls front %6.1f dB  rear %6.1f dB  (front %5.1f%% / rear %5.1f%% of the mix)\n", name[v],
                    10 * std::log10(std::max(pw[v][0], 1e-30)), 10 * std::log10(std::max(pw[v][1], 1e-30)),
                    100 * pw[v][0] / std::max(total[0], 1e-30), 100 * pw[v][1] / std::max(total[1], 1e-30));
    const double frontEngine = pw[1][0] + pw[2][0] + pw[3][0] + pw[4][0] + pw[5][0];
    const double rearEngine = pw[1][1] + pw[2][1] + pw[3][1] + pw[4][1] + pw[5][1];
    Check(frontEngine > 0.1 * pw[0][0] && pw[0][1] > 10 * rearEngine, "engine %.1f dB over the exhaust ahead, exhaust %.1f dB over the engine behind",
          10 * std::log10(frontEngine / std::max(pw[0][0], 1e-30)), 10 * std::log10(pw[0][1] / std::max(rearEngine, 1e-30)),
          "Fabia outside: the front mic hears the engine with the exhaust, the rear one the exhaust");
}

// intakeRadiationDb trims the intake mouth's exterior radiation only: the cabin keeps the source the preset was fitted
// with. -12 dB on the outside paths; the in-car render is the same sample for sample.
void IntakeRadiationTrim()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140;
    auto run = [&](float db, bool inside) {
        es::Preset Q = P; Q.intakeRadiationDb = db;
        Engine e(48000);
        e.setPreset(Q);
        es::MixTrim t; t.exhaust = 0; t.intake = 1; t.mech = 0; t.turbo = 0; t.gearbox = 0; t.ancillary = 0;
        e.setMixTrim(t);
        e.setInteriorMix(inside ? 1.0f : 0.0f);
        es::EngineInput in;
        in.active = true; in.rpm = 5000; in.throttle = 0.7f; in.gear = 4; in.speedKph = 80;
        if (!inside) {
            in.listenerSet = true; in.listenerX = 4; in.listenerY = 0; in.listenerZ = 1.5f;
            in.listenerYawDeg = 180; in.listenerJump = true;
        }
        e.setInput(in);
        std::vector<float> buf(480);
        double sum = 0;
        for (int b = 0; b < 200; ++b) {
            e.render(buf.data(), 240);
            if (b >= 100) for (float x : buf) sum += (double)x * x;
        }
        return sum;
    };
    const double out0 = run(0, false), out12 = run(-12, false);
    const double in0 = run(0, true), in12 = run(-12, true);
    const double dOut = 10 * std::log10(out12 / std::max(out0, 1e-30));
    const double dIn = 10 * std::log10(in12 / std::max(in0, 1e-30));
    Check(std::fabs(dOut + 12) < 0.5, "outside %.2f dB (want -12)", dOut, -12, "intakeRadiationDb trims the intake's outside paths");
    Check(std::fabs(dIn) < 0.2, "in-car %.2f dB (want 0)", dIn, 0, "intakeRadiationDb leaves the cabin as built");
}

// The block's modes are kicked one way only (each seating valve), and a two-pole resonator passes the mean of its kicks:
// in the car the block stood on a constant pressure larger than its own sound (Fabia: 4% of full scale, 8% with the
// loudness compensation), which took headroom and thumped on every fade. A source radiates no constant pressure.
void BlockNoDc()
{
    es::Preset P = SmallEngine();
    P.valvetrainPa = 1; P.stereoWidth = 0; P.fullScaleDb = 120; P.cabinFullScaleDb = 110;
    for (int inside = 0; inside < 2; ++inside) {
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim t; t.exhaust = 0; t.intake = 0; t.mech = 1; t.turbo = 0; t.gearbox = 0; t.ancillary = 0; t.road = 0; t.wind = 0;
        e.setMixTrim(t);
        e.setInteriorMix(inside ? 1.0f : 0.0f);
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        std::vector<float> buf(480);
        double sum = 0, sq = 0;
        long n = 0;
        for (int b = 0; b < 600; ++b) {
            e.render(buf.data(), 240);
            if (b >= 200) for (float x : buf) { sum += x; sq += (double)x * x; ++n; }
        }
        const double mean = sum / n, ac = std::sqrt(std::max(sq / n - mean * mean, 0.0));
        Check(ac > 1e-6 && std::fabs(mean) < 0.02 * ac, "mean %.2g of an rms of %.2g", mean, ac,
              inside ? "block in the car: no constant pressure under its sound" : "block outside: no constant pressure under its sound");
    }
}

// The engine load (MixTrim::load, the app's slider): at 1 the output is the plain one sample for sample, with the foot flat
// less load is less charge, boost or fuel and less sound at every step, petrol or diesel, and a closed throttle stays.
void EngineLoad()
{
    es::Preset P = SmallEngine();
    struct R { std::vector<float> out; double power = 0; es::EngineStatus st; };
    auto run = [&](float load, float rpm, float throttle) {
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim t;
        t.load = load;
        if (load >= 0) e.setMixTrim(t);
        e.setInteriorMix(0);
        es::EngineInput in; in.active = true; in.rpm = rpm; in.throttle = throttle; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        R r;
        std::vector<float> buf(480);
        for (int b = 0; b < 400; ++b) {
            e.render(buf.data(), 240);
            if (b < 200) continue;
            for (int k = 0; k < 240; ++k) { r.out.push_back(buf[2 * k]); r.power += (double)buf[2 * k] * buf[2 * k]; }
        }
        r.st = e.status();
        return r;
    };
    const auto db = [](const R& a, const R& b) { return 10 * std::log10(a.power / b.power); };
    const bool same = run(-1, 5000, 1).out == run(1, 5000, 1).out, shut = run(0, P.idleRpm, 0).out == run(1, P.idleRpm, 0).out;
    Check(same && shut, "foot flat %.0f, idle %.0f (want 1, 1)", same, shut, "engine load: 100% is the plain output, and idle doesn't move with it");
    for (int diesel = 0; diesel < 2; ++diesel) {
        P.dieselIdleFuel = diesel ? 0.2f : 0.0f;
        const R all = run(1, 5000, 1), half = run(0.5f, 5000, 1), none = run(0, 5000, 1);
        Check(db(half, all) < -1 && db(none, half) < -1, "half load %+.1f dB, none %+.1f dB", db(half, all), db(none, all),
              diesel ? "engine load on a diesel, foot flat: less load, less sound" : "engine load, foot flat: less load, less sound");
        Check(none.st.imep > 0 && none.st.imep < 0.5f * all.st.imep && none.st.load < half.st.load && half.st.load < all.st.load,
              "IMEP %.2f of full, charge %.2f of full", none.st.imep / all.st.imep, none.st.load, "engine load 0%: it still fires, on a small charge");
    }
}

// High fidelity (MixTrim::hifi, the plugin's [Settings] HiFi): off, the output is the fitted one sample for sample; on,
// the exhaust's pulses carry their own highs (the 5.6 kHz band up, the band under 1 kHz and the level unmoved), those
// highs come and go with the pulse, and the cabin loses its recording-chain treble trim.
void HighFidelity()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140; P.cabinFullScaleDb = 130;
    P.outsideLowpassHz = 5000; P.cabinEq = {4000, -2, 8000, -6};
    struct R { std::vector<float> out; double lo = 0, hi = 0, total = 0; };
    auto run = [&](float hifi, bool setTrim, bool inside, bool exhaustOnly) {
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim t;
        if (exhaustOnly) { t.intake = 0; t.mech = 0; t.turbo = 0; t.gearbox = 0; t.ancillary = 0; t.road = 0; t.wind = 0; }
        t.hifi = hifi;
        if (setTrim) e.setMixTrim(t);
        e.setInteriorMix(inside ? 1.0f : 0.0f);
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        es::ac::BandPass lo[4], hi[4];
        for (int j = 0; j < 4; ++j) { lo[j].Set(500, 2.0f, kFs); hi[j].Set(5600, 2.0f, kFs); }
        R r;
        std::vector<float> buf(480);
        for (int b = 0; b < 400; ++b) {
            e.render(buf.data(), 240);
            if (b < 200) continue;
            for (int k = 0; k < 240; ++k) {
                float x = buf[2 * k], l = x, h = x;
                for (int j = 0; j < 4; ++j) { l = lo[j].Run(l); h = hi[j].Run(h); }
                r.lo += (double)l * l; r.hi += (double)h * h; r.total += (double)x * x;
                r.out.push_back(x);
            }
        }
        return r;
    };
    const R plain = run(0, false, false, false), off = run(0, true, false, false);
    double diff = 0;
    for (size_t k = 0; k < plain.out.size(); ++k) diff = std::max(diff, (double)std::fabs(plain.out[k] - off.out[k]));
    Check(diff == 0, "largest difference %.2g (want 0)", diff, 0, "high fidelity off: the output is the fitted one, sample for sample");
    const R on = run(1, true, false, false);
    P.hifi = 1;
    const bool inherits = run(0, false, false, false).out == on.out && run(0, true, false, false).out == off.out;
    Check(inherits, "match %.0f (want %.0f)", inherits, 1, "preset high fidelity is used unless the mix overrides it");
    P.hifi = 0;
    const R e0 = run(0, true, false, true), e1 = run(1, true, false, true);
    const double dHi = 10 * std::log10(e1.hi / std::max(e0.hi, 1e-30)), dLo = 10 * std::log10(e1.lo / std::max(e0.lo, 1e-30));
    const double dTot = 10 * std::log10(e1.total / std::max(e0.total, 1e-30));
    Check(dHi > 3 && std::fabs(dLo) < 0.3 && std::fabs(dTot) < 1.0, "5.6 kHz band %+.1f dB (want > 3), 500 Hz band %+.2f dB", dHi, dLo,
          "high fidelity on, exhaust outside: the pulses carry highs, the note below them and the level stay");
    // The added highs follow the pulse: the 5.6 kHz band's power is modulated at the firing rate (200 Hz at 6000 rpm).
    {
        es::ac::BandPass hi[4];
        for (int j = 0; j < 4; ++j) hi[j].Set(5600, 2.0f, kFs);
        double re = 0, im = 0, mean = 0;
        for (size_t k = 0; k < e1.out.size(); ++k) {
            float h = e1.out[k];
            for (int j = 0; j < 4; ++j) h = hi[j].Run(h);
            const double p = (double)h * h, a = 2 * 3.14159265358979 * 200.0 * k / kFs;
            re += p * std::cos(a); im += p * std::sin(a); mean += p;
        }
        const double depth = 2 * std::sqrt(re * re + im * im) / std::max(mean, 1e-30);
        Check(depth > 0.3, "modulated %.0f%% at the firing rate (want > %.0f%%)", 100 * depth, 30, "high fidelity on: the highs come and go with the pulse");
    }
    const R c0 = run(0, true, true, false), c1 = run(1, true, true, false);
    const double cHi = 10 * std::log10(c1.hi / std::max(c0.hi, 1e-30)), cLo = 10 * std::log10(c1.lo / std::max(c0.lo, 1e-30));
    Check(cHi > 2 && std::fabs(cLo) < 0.3, "5.6 kHz band %+.1f dB (want > 2), 500 Hz band %+.2f dB", cHi, cLo,
          "high fidelity on, in the car: the recording chain's treble trim is lifted, the rest stays");
}

// Voicing ([voicing.exhaust], src/synth/Voicing.h): a table of zeros plays the physical sound sample for sample; a gain
// on one order moves that order by its dB and leaves its neighbours; rows interpolate in rpm and by load; a malformed
// table is refused.
void Voicing()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.cycleVariance = 0; P.idleVariance = 0; P.crankRipple = 0;
    const std::string orders = "orders = 0.5 1 1.5 2 2.5 3 3.5 4";
    auto run = [&](const std::vector<std::string>& table, float thr, bool* built = nullptr) {
        es::Preset Q = P;
        for (const std::string& l : table) Q.network.push_back({"voicing.exhaust", l});
        Engine e(48000);
        const bool ok = e.setPreset(Q);
        if (built) *built = ok;
        es::MixTrim t; t.intake = 0; t.mech = 0; t.turbo = 0; t.gearbox = 0; t.ancillary = 0; t.road = 0; t.wind = 0;
        e.setMixTrim(t);
        e.setInteriorMix(0.0f);
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = thr; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        std::vector<float> out, buf(480);
        for (int b = 0; b < 800; ++b) {
            e.render(buf.data(), 240);
            if (b >= 200) for (int k = 0; k < 240; ++k) out.push_back(buf[2 * k]);
        }
        return out;
    };
    // Order h at 6000 rpm is 100 h Hz: a Hann-windowed DFT bin there (dB).
    auto level = [](const std::vector<float>& x, double order) {
        const double f = 100.0 * order, n = (double)x.size();
        double re = 0, im = 0;
        for (size_t k = 0; k < x.size(); ++k) {
            const double w = 0.5 - 0.5 * std::cos(2 * 3.14159265358979 * k / n), a = 2 * 3.14159265358979 * f * k / kFs;
            re += w * x[k] * std::cos(a); im -= w * x[k] * std::sin(a);
        }
        return 10 * std::log10(re * re + im * im + 1e-30);
    };
    const std::vector<float> plain = run({}, 1);
    const std::vector<float> zero = run({orders, "on 3000 = 0 0 0 0 0 0 0 0", "off 3000 = 0 0 0 0 0 0 0 0"}, 1);
    double diff = 0;
    for (size_t k = 0; k < plain.size(); ++k) diff = std::max(diff, (double)std::fabs(plain[k] - zero[k]));
    Check(diff == 0, "largest difference %.2g (want 0)", diff, 0, "voicing of 0 dB: the physical sound, sample for sample");

    const std::vector<float> up = run({orders, "on 3000 = 0 0 0 6 0 0 0 0"}, 1);
    const double d2 = level(up, 2) - level(plain, 2);
    double dn = 0;
    for (double h : {1.5, 2.5, 4.0}) dn = std::max(dn, std::fabs(level(up, h) - level(plain, h)));
    Check(std::fabs(d2 - 6) < 0.5, "order 2 %+.2f dB (want %+.0f)", d2, 6, "voicing: +6 dB on order 2 raises it 6 dB");
    Check(dn < 0.5, "neighbours moved up to %.2f dB (want < %.1f)", dn, 0.5, "voicing: the orders beside it stay");

    const std::vector<float> mid = run({orders, "on 4000 = 0 0 0 0 0 0 0 0", "on 8000 = 0 0 0 12 0 0 0 0"}, 1);
    const double dm = level(mid, 2) - level(plain, 2);
    Check(std::fabs(dm - 6) < 0.5, "order 2 %+.2f dB at 6000 rpm (want %+.0f)", dm, 6, "voicing: rows interpolate in rpm");

    const std::vector<float> offPlain = run({}, 0), off = run({orders, "on 3000 = 0 0 0 0 0 0 0 0", "off 3000 = 0 0 0 -6 0 0 0 0"}, 0);
    const double dOff = level(off, 2) - level(offPlain, 2);
    Check(std::fabs(dOff + 6) < 0.5, "order 2 %+.2f dB on overrun (want %+.0f)", dOff, -6, "voicing: the off rows play on overrun");

    for (const auto& bad : std::vector<std::vector<std::string>>{
             {"orders = 0.7", "on 3000 = 0"}, {orders, "on 3000 = 0 0"}, {"on 3000 = 0"}, {orders, "off 3000 = 0 0 0 0 0 0 0 0"}, {orders, "bogus = 1"}}) {
        bool built = true;
        run(bad, 1, &built);
        Check(!built, "built %.0f (want %.0f)", built, 0, "voicing: a malformed table is refused");
    }
}

// A stage restart drops the rpm to 0 and brings it back. The voicing's order trackers then ran at ~1 Hz bandwidth, where
// float coefficients put their poles past z = 1: the output ran to full scale and stayed there, and the limiter held the
// engine silent until the stage was left. Voiced or not, the engine must come back as it was.
void VoicingRestart()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0;
    auto run = [&](bool voiced) {
        es::Preset Q = P;
        if (voiced)
            for (const char* l : {"orders = 0.5 1 1.5 2 2.5 3 3.5 4", "on 1000 = 6 6 6 6 6 6 6 6", "off 1000 = 6 6 6 6 6 6 6 6"})
                Q.network.push_back({"voicing.exhaust", l});
        Engine e(48000);
        e.setPreset(Q);
        e.setInteriorMix(0.0f);
        std::vector<double> rms;
        std::vector<float> buf(480);
        for (int seg = 0; seg < 5; ++seg) {   // 1 s each: idle, stopped, stopped, idle, idle
            es::EngineInput in; in.active = true; in.rpm = seg == 1 || seg == 2 ? 0.0f : 1000.0f; in.gear = 1;
            e.setInput(in);
            double sq = 0;
            for (int b = 0; b < 200; ++b) {
                e.render(buf.data(), 240);
                for (float x : buf) sq += (double)x * x;
            }
            rms.push_back(10 * std::log10(sq / (200.0 * 480) + 1e-30));
        }
        return rms;
    };
    const std::vector<double> plain = run(false), voiced = run(true);
    const double dStop = voiced[2] - plain[2], dBack = voiced[4] - plain[4];
    Check(voiced[2] < plain[0] - 10, "stopped: %.1f dB (idle %.1f)", voiced[2], plain[0], "voicing: a stopped engine stays quiet");
    Check(std::fabs(dBack) < 8 && std::isfinite(dBack), "after the restart %+.1f dB re the unvoiced engine (stopped %+.1f)", dBack, dStop,
          "voicing: the engine comes back after a restart");
}

// Brakes (src/synth/Brakes.h): renders the brakes' stem for a held pedal and speed.
std::vector<float> BrakeStem(es::Preset P, float brake, float kph, float conf, int blocks = 600)
{
    Engine e(48000);
    e.setPreset(P);
    es::EngineInput in; in.active = true; in.rpm = 3000; in.throttle = 0; in.gear = 4; in.speedKph = kph;
    in.brake = brake; in.brakeConf = conf;
    e.setInput(in);
    std::vector<float> out, buf(480), s(240);
    Stems st;
    st.source[Stems::kBrakes] = s.data();
    for (int b = 0; b < blocks; ++b) {
        e.render(buf.data(), 240, &st);
        if (b >= 100) out.insert(out.end(), s.begin(), s.end());
    }
    return out;
}

// Off the pedal the brakes make nothing; on it, the slotted discs whirr: the brakes' power is carried at the slots'
// passing rate (brakeGrooves x the wheel's revolutions; an axle's two wheels turn ~1% apart, so the line sits within a
// couple of percent of it), which follows the road speed. brakeWhirr 0 leaves the grind's noise alone, unmodulated.
void BrakeGrind()
{
    es::Preset P = SmallEngine();
    P.brakeSquealProb = 0;
    double sq = 0;
    for (float x : BrakeStem(P, 0, 100, 1)) sq += (double)x * x;
    Check(sq == 0, "energy %.2g (want 0)", sq, 0, "brakes: silent off the pedal");
    // Depth of the power envelope's component at hz (2 x its amplitude re the mean power).
    auto depth = [](const std::vector<float>& x, double hz) {
        double re = 0, im = 0, mean = 0;
        for (size_t k = 0; k < x.size(); ++k) {
            const double p = (double)x[k] * x[k], a = 2 * 3.14159265358979 * hz * k / kFs;
            re += p * std::cos(a); im += p * std::sin(a); mean += p;
        }
        return 2 * std::sqrt(re * re + im * im) / std::max(mean, 1e-30);
    };
    // The strongest line between 0.5 and 2 x the slot rate, and where it lies re the slot rate.
    auto line = [&](const std::vector<float>& x, double f, double& at) {
        double best = 0;
        for (double r = 0.5; r <= 2.0; r += 0.002) {
            const double d = depth(x, r * f);
            if (d > best) { best = d; at = r; }
        }
        return best;
    };
    for (float kph : {100.0f, 50.0f}) {
        const std::vector<float> x = BrakeStem(P, 1, kph, 1, 400);
        const double f = P.brakeGrooves * kph / 3.6 / (2 * 3.14159265358979 * P.wheelRadius);
        double at = 0;
        const double d = line(x, f, at), off = depth(x, 1.37 * f);
        Check(!x.empty() && std::fabs(at - 1) < 0.025 && d > 3 * off, "line at %.3f x the slot rate, %.2f over %.2f beside it", at,
              d > 0 ? d / std::max(off, 1e-9) : 0,
              kph > 60 ? "brakes: the discs whirr at the slots' passing rate (100 km/h)" : "brakes: the whirr's rate follows the speed (50 km/h)");
    }
    es::Preset Q = P;
    Q.brakeWhirr = 0;
    const std::vector<float> x = BrakeStem(Q, 1, 100, 1, 400);
    const double f = P.brakeGrooves * 100 / 3.6 / (2 * 3.14159265358979 * P.wheelRadius);
    double at = 0;
    const double d = line(x, f, at);
    Check(!x.empty() && d < 0.15, "line depth %.2f (want under %.2f)", d, 0.15, "brakes: brakeWhirr 0 is the grind alone, no slot line");
}

// The exhaust's top end outside (outsideExhaustBrightDb / Rasp, the Outside brightness setting): the cabin is the same
// sample for sample with it on or off (an outside-only path, its own random draws); the setting at 0 is the keys at 0;
// more of it brightens a chase camera's 4 kHz octave and leaves 250 Hz alone.
double OctavePow(const std::vector<float>& x, float fc);
double DbOf(double p);

void OutsideBrightness()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    P.fullScaleDb = 140; P.cabinFullScaleDb = 140;
    if (!(P.outsideExhaustBrightDb > 0) || !(P.outsideExhaustRasp > 0)) {
        std::printf("FAIL  the Fabia ships no outside exhaust highs\n");
        ++g_fail;
        return;
    }
    auto run = [&](const es::Preset& Q, es::ListenerRole role, float bright) {
        Engine e(48000);
        e.setPreset(Q);
        es::MixTrim t; t.road = 0; t.wind = 0; t.bright = bright;
        e.setMixTrim(t);
        std::vector<float> buf(480), out;
        for (int b = 0; b < 300; ++b) {
            es::EngineInput in;
            in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 5; in.speedKph = 120; in.coolantC = 90;
            const double x = 120 / 3.6 * b * 240 / 48000.0;
            in.camera = Frame(b * 240 / 48000.0, role, {x, 0, 0}, {x - 6, 0, 1.4});
            in.camera.micFromMount = role != es::ListenerRole::Exterior;
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b >= 100) for (int k = 0; k < 240; ++k) out.push_back(buf[2 * k]);
        }
        return out;
    };
    es::Preset off = P;
    off.outsideExhaustBrightDb = 0; off.outsideExhaustRasp = 0;
    const std::vector<float> cabOn = run(P, es::ListenerRole::Driver, 1), cabOff = run(off, es::ListenerRole::Driver, 1);
    double diff = 0;
    for (size_t k = 0; k < cabOn.size(); ++k) diff = std::max(diff, (double)std::fabs(cabOn[k] - cabOff[k]));
    Check(!cabOn.empty() && diff == 0, "max difference %.3g (want %.0f)", diff, 0, "outside exhaust highs: the cabin is untouched");
    const std::vector<float> zero = run(P, es::ListenerRole::Exterior, 0), keysOff = run(off, es::ListenerRole::Exterior, 1);
    diff = 0;
    for (size_t k = 0; k < zero.size(); ++k) diff = std::max(diff, (double)std::fabs(zero[k] - keysOff[k]));
    Check(!zero.empty() && diff == 0, "max difference %.3g (want %.0f)", diff, 0, "Outside brightness 0: as the keys at 0");
    const std::vector<float> one = run(P, es::ListenerRole::Exterior, 1), two = run(P, es::ListenerRole::Exterior, 2);
    const double hi1 = DbOf(OctavePow(one, 4000)) - DbOf(OctavePow(keysOff, 4000)), hi2 = DbOf(OctavePow(two, 4000)) - DbOf(OctavePow(keysOff, 4000));
    const double lo2 = DbOf(OctavePow(two, 250)) - DbOf(OctavePow(keysOff, 250));
    std::printf("      chase camera, 4 kHz octave re the keys off: %+.1f dB at 100%%, %+.1f dB at 200%%; 250 Hz %+.2f dB at 200%%\n", hi1, hi2, lo2);
    Check(hi1 > 3 && hi2 > hi1 + 2, "%+.1f dB at 200%% (100%%: %+.1f)", hi2, hi1, "Outside brightness: the chase camera's 4 kHz octave rises with it");
    Check(std::fabs(lo2) < 0.5, "%+.2f dB (want %.0f)", lo2, 0, "Outside brightness: the 250 Hz octave stays");
}

// Wear (brakeWearKm): the brakes wear in with the braking done, a stage that starts again (its clock back to 0) is on
// fresh brakes, and an engine built in the middle of a stage (a replay seek) starts with the wear that far in.
void BrakeWear()
{
    es::Preset P = SmallEngine();
    P.brakeWearKm = 1;   // fast, for the test: 100 m on the brakes wears them in
    syn::Brakes b;
    b.Build(P, 48000, 1);
    syn::BrakeInput in;
    in.brake = 1; in.speedMs = 20; in.raceTime = 1;
    const float dt = 0.01f;
    for (int i = 0; i < 100; ++i) { in.raceTime += dt; b.Control(in, dt); }   // 20 m at full pedal
    const float w1 = b.Wear(0);
    // Full pedal at 20 m/s for 1 s on the front axle (0.65 of the braking) of a 1 km wear distance at a tenth braked.
    const float want = 2 * P.brakeBias * 20 * 1.0f / (0.1f * 1000);
    Check(std::fabs(w1 - want) < 0.02f, "front wear %.3f (want %.3f)", w1, want, "brake wear: grows with the braking done");
    in.brake = 0;
    for (int i = 0; i < 100; ++i) { in.raceTime += dt; b.Control(in, dt); }
    Check(b.Wear(0) == w1, "front wear %.3f (want %.3f)", b.Wear(0), w1, "brake wear: none off the pedal");
    in.raceTime = 0.5f;   // the stage restarted
    b.Control(in, dt);
    Check(b.Wear(0) == P.brakeWear, "front wear %.3f (want %.3f)", b.Wear(0), P.brakeWear, "brake wear: a restart is on fresh brakes");
    syn::Brakes c;
    c.Build(P, 48000, 1);
    in.raceTime = 120;   // built two minutes into a stage
    c.Control(in, dt);
    Check(c.Wear(0) > 0.9f && c.DiscC(0) > 300, "front wear %.2f, disc %.0f C", c.Wear(0), c.DiscC(0),
          "brake wear: an engine built two minutes into a stage starts worn in, discs hot");
    es::Preset Q = P;
    Q.brakeWearKm = 0; Q.brakeWear = 0.3f;
    syn::Brakes d;
    d.Build(Q, 48000, 1);
    in.brake = 1; in.raceTime = 1;
    for (int i = 0; i < 300; ++i) { in.raceTime += dt; d.Control(in, dt); }
    Check(d.Wear(0) == 0.3f, "front wear %.3f (want %.3f)", d.Wear(0), 0.3f, "brake wear: brakeWearKm 0 keeps brakeWear");
}

// Squeal: only from the driver's pedal (not one inferred from a replay's motion), only at low speed, on an application
// that squeals (brakeSquealProb 1 here: every one).
void BrakeSqueal()
{
    es::Preset P = SmallEngine();
    P.brakePa = 0; P.brakeCabinPa = 0; P.brakeSquealProb = 1;
    auto energy = [&](float kph, float conf) {
        double s = 0;
        for (float x : BrakeStem(P, 0.3f, kph, conf)) s += (double)x * x;
        return s;
    };
    const double slow = energy(25, 1), fast = energy(90, 1), inferred = energy(25, 0.3f);
    Check(slow > 0, "energy %.2g (want > 0)", slow, 0, "brakes: an application squeals at 25 km/h");
    Check(fast == 0, "energy %.2g (want 0)", fast, 0, "brakes: no squeal at 90 km/h");
    Check(inferred == 0, "energy %.2g (want 0)", inferred, 0, "brakes: no squeal from an inferred pedal");
    double hard = 0;
    for (float x : BrakeStem(P, 0.6f, 25, 0.3f)) hard += (double)x * x;
    Check(hard > 0, "energy %.2g (want > 0)", hard, 0, "brakes: an inferred pedal clearly on the brakes squeals");
    P.brakeWearKm = 0; P.brakeWear = 1;
    const double worn = energy(90, 1);
    Check(worn > 0, "energy %.2g (want > 0)", worn, 0, "brakes: worn-in brakes squeal at 90 km/h");
}

// turboRadiationDb does the same for the turbo housing's sounds (here the wastegate's jet, flat out): the roadside and a
// replay's track camera hear the trim, the cabin keeps the housing as built.
void TurboRadiationTrim()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140;
    P.boostPressure = 1.8f; P.spoolStartRpm = 1500; P.spoolFullRpm = 3000; P.wastegatePa = 1;
    // where: 0 the legacy outside listener, 1 in the car, 2 a track camera in the world frame 15 m to the side.
    auto run = [&](float db, int where) {
        es::Preset Q = P; Q.turboRadiationDb = db;
        Engine e(48000);
        e.setPreset(Q);
        es::MixTrim t; t.exhaust = 0; t.intake = 0; t.mech = 0; t.turbo = 1; t.gearbox = 0; t.ancillary = 0; t.road = 0; t.wind = 0;
        e.setMixTrim(t);
        e.setInteriorMix(where == 1 ? 1.0f : 0.0f);
        std::vector<float> buf(480);
        double sum = 0;
        for (int b = 0; b < 400; ++b) {
            es::EngineInput in;
            in.active = true; in.rpm = 6500; in.throttle = 1; in.gear = 4; in.speedKph = 100;
            if (where == 0) {
                in.listenerSet = true; in.listenerX = 4; in.listenerY = 0; in.listenerZ = 1.5f;
                in.listenerYawDeg = 180; in.listenerJump = b == 0;
            } else if (where == 2) {
                in.camera = Frame(b * 240 / 48000.0, es::ListenerRole::Exterior, {0, 0, 0}, {0, -15, 1.6}, 1.5708);
            }
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b >= 200) for (float x : buf) sum += (double)x * x;
        }
        return sum;
    };
    const double out0 = run(0, 0), out14 = run(-14, 0), in0 = run(0, 1), in14 = run(-14, 1), cam0 = run(0, 2), cam14 = run(-14, 2);
    const double dOut = 10 * std::log10(out14 / std::max(out0, 1e-30));
    const double dCam = 10 * std::log10(cam14 / std::max(cam0, 1e-30));
    const double dIn = 10 * std::log10(in14 / std::max(in0, 1e-30));
    Check(out0 > 1e-12 && std::fabs(dOut + 14) < 0.5, "outside %.2f dB (want -14)", dOut, -14, "turboRadiationDb trims the turbo housing's outside paths");
    Check(cam0 > 1e-12 && std::fabs(dCam + 14) < 0.5, "track camera %.2f dB (want -14)", dCam, -14, "turboRadiationDb: the same at a replay's track camera");
    Check(in0 > 1e-12 && std::fabs(dIn) < 0.2, "in-car %.2f dB (want 0)", dIn, 0, "turboRadiationDb leaves the cabin as built");
}

// The shipped turbo presets at a replay's track camera, 15 m to the side, flat out at 6500 rpm (by ear in
// replays: turbo and intake far too loud from the track cameras). The housing's wastegate jet stood level with the
// exhaust there (A-weighted; 10-12 dB under it in plain power, as measured here); with turboRadiationDb -14 and
// intakeRadiationDb -20 both sit 24 dB or more under it.
void TurboOutsideShipping()
{
    namespace fs = std::filesystem;
    for (const char* name : {"skoda_fabia_rs_rally2.ini", "toyota_gr_yaris_rally2.ini"}) {
        es::Preset P;
        std::string err;
        if (!es::LoadPreset((fs::path("presets") / name).wstring(), P, err)) {
            std::printf("FAIL  %s: %s\n", name, err.c_str());
            ++g_fail;
            continue;
        }
        P.stereoWidth = 0; P.fullScaleDb = 140;
        double pw[3] = {};   // exhaust, turbo housing, intake mouth (without the whistle)
        for (int v = 0; v < 3; ++v) {
            Engine e(48000);
            e.setPreset(P);
            es::MixTrim t; t.exhaust = v == 0; t.turbo = v == 1; t.intake = v == 2; t.mech = 0; t.gearbox = 0; t.ancillary = 0; t.road = 0; t.wind = 0;
            e.setMixTrim(t);
            std::vector<float> buf(480);
            for (int b = 0; b < 240; ++b) {
                es::EngineInput in;
                in.active = true; in.rpm = 6500; in.throttle = 1; in.gear = 4; in.speedKph = 100; in.coolantC = 90;
                in.camera = Frame(b * 240 / 48000.0, es::ListenerRole::Exterior, {0, 0, 0}, {0, -15, 1.6}, 1.5708);
                e.setInput(in);
                e.render(buf.data(), 240);
                if (b >= 160) for (float x : buf) pw[v] += (double)x * x;
            }
        }
        const double turbo = 10 * std::log10(std::max(pw[1], 1e-30) / std::max(pw[0], 1e-30));
        const double intake = 10 * std::log10(std::max(pw[2], 1e-30) / std::max(pw[0], 1e-30));
        std::printf("      %s: turbo housing %+.1f dB, intake %+.1f dB re the exhaust\n", name, turbo, intake);
        Check(pw[0] > 1e-12 && turbo < -20 && intake < -16, "housing %.1f dB (want < -20), intake %.1f dB (want < -16) re the exhaust", turbo, intake,
              "track camera, flat out: the turbo housing and the intake stay well under the exhaust");
    }
}

// What the outside and car-mounted receivers hear of the layers that were too loud in replays:
// The tyres outside (Tyres.h), heard by a chase camera 6 m behind an otherwise silent car. Gravel is made of events
// (grains, stones), not steady noise: its crest is well over tarmac's. A car travelling sideways scrubs (tarmac) or
// ploughs and throws stones (gravel): louder than the same car running straight. A standing wheelspin on gravel sprays
// stones though the car does not move; in neutral the same revs turn no wheel.
void TyreSurfaceAndSlip()
{
    es::Preset P = SilentCar();
    auto run = [&](int surface, float kph, float sideMs, float rpm, int gear, double* crest = nullptr) {
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim quiet; quiet.mech = 0;   // the turning engine still shakes
        e.setMixTrim(quiet);
        e.setInteriorMix(0);
        std::vector<float> buf(2 * 48);
        double sum = 0, peak = 0; long cnt = 0;
        const double v = kph / 3.6;
        for (int b = 0; b < 3000; ++b) {   // 3 s in 1 ms blocks; the first second is skipped (speed glide, filters)
            const double t = b * 0.001;
            es::EngineInput in;
            in.rpm = rpm; in.gear = gear; in.speedKph = kph; in.surface = surface;
            const es::Vec3 car(v * t, sideMs * t, 0);
            in.camera = Frame(t, es::ListenerRole::Exterior, car, car + es::Vec3(-6, 0, 1.5));
            e.setInput(in);
            e.render(buf.data(), 48);
            if (b < 1000) continue;
            for (int k = 0; k < 48; ++k) { const double x = buf[2 * k]; sum += x * x; peak = std::max(peak, std::fabs(x)); ++cnt; }
        }
        const double rms = std::sqrt(sum / cnt);
        if (crest) *crest = rms > 0 ? 20 * std::log10(peak / rms) : 0;
        return rms;
    };
    auto db = [](double a, double b) { return 20 * std::log10(std::max(a, 1e-30) / std::max(b, 1e-30)); };
    double crestT = 0, crestG = 0;
    const double tar = run(0, 100, 0, 0, 1, &crestT), grav = run(1, 100, 0, 0, 1, &crestG);
    Check(tar > 1e-7 && grav > 1e-7 && crestG - crestT > 3, "gravel crest %.1f dB, tarmac %.1f dB (want 3 dB more)", crestG, crestT,
          "tyres: gravel is events, tarmac steady noise");
    const double tarStraight = run(0, 72, 0, 0, 1), tarSlide = run(0, 72, 6, 0, 1);
    const double gravStraight = run(1, 72, 0, 0, 1), gravSlide = run(1, 72, 6, 0, 1);
    Check(db(tarSlide, tarStraight) > 6 && db(gravSlide, gravStraight) > 3, "sideways at 6 m/s: tarmac %+.1f dB (want > 6), gravel %+.1f dB (want > 3)",
          db(tarSlide, tarStraight), db(gravSlide, gravStraight), "tyres: a sliding car is louder than a straight one");
    const double spin = run(1, 0, 0, 6000, 2), neutral = run(1, 0, 0, 6000, 1);
    Check(spin > 0.5 * grav && neutral < 1e-9, "standing wheelspin %+.1f dB re 100 km/h rolling (want > -6), in neutral %.2g (want 0)",
          db(spin, grav), neutral, "tyres: a standing wheelspin on gravel throws stones, neutral does not");
}

// A replay's pose still reports the car's ground speed while the brakes slow the wheels and engine.
void TyreRatioAfterBraking()
{
    auto run = [](float brake, float handbrake, float throttle, bool rpmDrop = true) {
        Engine e(48000);
        e.setPreset(SilentCar());
        es::EngineInput in;
        in.gear = 3;
        in.surface = 0;
        float out[480], tyres[240];
        Stems st;
        st.tyres = tyres;
        double power = 0;
        for (int b = 0; b < 400; ++b) {
            const bool dip = rpmDrop && b >= 100 && b < 180;
            in.speedKph = std::min(1.2f * b, 72.0f);
            in.rpm = dip ? 1500.0f : 3600.0f;
            in.throttle = dip ? throttle : 0.6f;
            in.brake = dip ? brake : 0.0f;
            in.handbrake = dip ? handbrake : 0.0f;
            e.setInput(in);
            e.render(out, 240, &st);
            if (b >= 280) for (float x : tyres) power += (double)x * x;
        }
        return power;
    };
    const double rolling = run(0, 0, 0, false);
    for (const double power : {run(0, 0, 0), run(0.9f, 0, 0.2f), run(0, 1, 0.2f)}) {
        const double delta = 10 * std::log10(power / rolling);
        Check(rolling > 0 && std::fabs(delta) < 1.5, "%+.2f dB once power returns (want within %.1f)", delta, 1.5,
              "tyres: a drop in wheel speed off power or under braking does not leave false wheelspin");
    }
}

// outsideRoadDb trims the road layer on the exterior paths only (the cabin keeps the onboard fit); mountWindDb scales the wind on the mount's mic.
void MountAndRoadLevels()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140; P.cabinFullScaleDb = 140;
    P.roadNoiseDb = 0; P.windNoiseDb = 0; P.mountWindDb = 0; P.outsideRoadDb = 0;
    // which: 0 exhaust, 1 intake, 2 road, 3 wind.
    auto run = [&](const es::Preset& Q, es::ListenerRole role, es::Vec3 at, int which, float kph) {
        Engine e(48000);
        e.setPreset(Q);
        es::MixTrim t;
        t.exhaust = which == 0; t.intake = which == 1; t.mech = t.turbo = t.gearbox = t.ancillary = 0;
        t.road = which == 2; t.wind = which == 3;
        e.setMixTrim(t);
        std::vector<float> buf(480);
        double sum = 0;
        for (int b = 0; b < 300; ++b) {
            es::EngineInput in; in.active = true; in.rpm = 5000; in.throttle = 0.7f; in.gear = 4; in.speedKph = kph;
            in.camera = Frame(b * 240 / 48000.0, role, {0, 0, 0}, at);
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b > 100) for (float x : buf) sum += (double)x * x;
        }
        return sum;
    };
    auto db = [](double a, double b) { return 10 * std::log10(std::max(a, 1e-30) / std::max(b, 1e-30)); };
    const es::Vec3 bonnet(1.6, 0, 1.15), side(0, 15, 1.5), head(0, 0.38, 1.0);
    es::Preset R = P; R.outsideRoadDb = -10;
    const double dRoad = db(run(R, es::ListenerRole::Exterior, side, 2, 100), run(P, es::ListenerRole::Exterior, side, 2, 100));
    const double dRoadIn = db(run(R, es::ListenerRole::Driver, head, 2, 100), run(P, es::ListenerRole::Driver, head, 2, 100));
    Check(std::fabs(dRoad + 10) < 0.3 && std::fabs(dRoadIn) < 0.1, "road layer outside %.2f dB (want -10), in-car %.2f dB (want 0)", dRoad, dRoadIn,
          "outsideRoadDb: the roadside's road layer only, the cabin as fitted");
    es::Preset Wn = P; Wn.mountWindDb = -12;
    const double w0 = run(P, es::ListenerRole::Bonnet, bonnet, 3, 100);
    const double dWind = db(run(Wn, es::ListenerRole::Bonnet, bonnet, 3, 100), w0);
    Check(w0 > 1e-12 && std::fabs(dWind + 12) < 0.3, "wind on the bonnet mic %.2f dB (want -12)", dWind, -12, "mountWindDb: the wind on a car-mounted camera");
}

// The turbo's own sounds on the map model (no compressor / turbine maps): the housing is silent without their keys; the
// wastegate hisses flat out past the spooled-up speed and not at part load; a sharp lift on boost flutters, but not with
// anti-lag holding the flow, nor from an inferred throttle; the Turbo trim scales them.
void TurboSounds()
{
    es::Preset P = SmallEngine();
    P.boostPressure = 1.8f; P.spoolStartRpm = 1500; P.spoolFullRpm = 3000; P.als = true; P.alsMinRpm = 2800;
    struct Run { double flatOut = 0, partLoad = 0, lift = 0; float wg = 0, wgPart = 0; bool finite = true; };
    // 2 s flat out at 6500 rpm, then a lift (0.5 s heard); partLoad: 2 s at 2000 rpm, 30% pedal.
    auto run = [&](const es::Preset& Q, bool als, float conf, float trim) {
        Run r;
        for (int part = 0; part < 2; ++part) {
            Engine e(48000);
            e.setPreset(Q);
            e.setAlsEnabled(als);
            es::MixTrim t; t.turbo = trim; e.setMixTrim(t);
            std::vector<float> buf(480), src(240);
            Stems st; st.source[Stems::kTurbo] = src.data();
            for (int b = 0; b < (part ? 400 : 500); ++b) {
                es::EngineInput in; in.active = true; in.gear = 4; in.speedKph = 100; in.throttleConf = conf;
                in.rpm = part ? 2000.0f : 6500.0f;
                in.throttle = part ? 0.3f : b < 400 ? 1.0f : 0.0f;
                e.setInput(in);
                e.render(buf.data(), 240, &st);
                double sum = 0;
                for (float x : src) { sum += (double)x * x; r.finite = r.finite && std::isfinite(x); }
                if (part) { if (b >= 200) r.partLoad += sum; }
                else if (b >= 200 && b < 400) r.flatOut += sum;
                else if (b >= 400) r.lift += sum;
                if (!part && b == 399) r.wg = e.status().wastegate;
            }
            if (part) r.wgPart = e.status().wastegate;
        }
        return r;
    };
    const Run none = run(P, false, 1, 1);
    Check(none.flatOut == 0 && none.lift == 0 && none.partLoad == 0, "housing %.2g flat out, %.2g on the lift (want 0)", none.flatOut, none.lift,
          "turbo sounds: nothing from the housing without their keys");
    es::Preset W = P; W.wastegatePa = 1;
    const Run wg = run(W, false, 1, 1);
    Check(wg.flatOut > 1e-12 && wg.partLoad < 1e-6 * wg.flatOut && wg.wg > 0.5f && wg.wgPart < 0.01f && wg.finite,
          "wastegate %.2f open flat out, %.2f at part load", wg.wg, wg.wgPart,
          "turbo sounds: the wastegate opens and hisses holding the boost, shut at part load");
    es::Preset F = P; F.surgePa = 1;
    const Run fl = run(F, false, 1, 1), flAls = run(F, true, 1, 1), flConf = run(F, false, 0.3f, 1), flMute = run(F, false, 1, 0);
    Check(fl.lift > 1e-12 && fl.flatOut == 0 && fl.finite, "flutter %.2g after the lift, %.2g before", fl.lift, fl.flatOut,
          "turbo sounds: a lift on boost flutters (no anti-lag)");
    Check(flAls.lift == 0 && flConf.lift == 0 && flMute.lift == 0, "with anti-lag %.2g, inferred throttle or Turbo trim 0 %.2g (want 0)", flAls.lift, flConf.lift + flMute.lift,
          "turbo sounds: no flutter with anti-lag, from an inferred throttle, or with the Turbo trim at 0");
    es::Preset M = F; M.alsSurge = 0.5f;
    es::Preset C = M; C.surgeHz = 3500;
    const Run flMild = run(M, true, 1, 1), chAls = run(C, true, 1, 1), chConf = run(C, true, 0.3f, 1), chMute = run(C, true, 1, 0);
    Check(flMild.lift > 1e-12 && flMild.lift < fl.lift && flMild.flatOut == 0 && flMild.finite, "%.2g with alsSurge 0.5 against %.2g without anti-lag", flMild.lift, fl.lift,
          "turbo sounds: alsSurge lets a mild anti-lag flutter, quieter than none");
    Check(chAls.lift > 1e-12 && chAls.flatOut == 0 && chAls.finite && chConf.lift == 0 && chMute.lift == 0, "chirps %.2g after the lift, muted cases %.2g (want 0)", chAls.lift, chConf.lift + chMute.lift,
          "turbo sounds: surgeHz chirps on a lift only, and not from an inferred throttle or with the Turbo trim at 0");
    es::Preset H = P; H.turboHousingPa = 1;
    const Run wh = run(H, false, 1, 1);
    Check(wh.flatOut > 1e-12 && wh.lift > 0.02 * wh.flatOut && wh.partLoad < 0.5 * wh.flatOut, "whine %.2g flat out, %.2g running down",
          wh.flatOut, wh.lift, "turbo sounds: the spool whine follows the spool, and runs down after a lift");
}

// The road/wind layer is not a source stem: roadTrims scale the tyre noise and the wind noise separately (the wind is
// heard on board and on a car-mounted camera only; outside there is rolling noise only). With every engine voice muted,
// the outside render is the rolling layer, the cabin render is rolling + wind.
// Idle is uneven: the crank speed wanders round the rpm asked (same mean), the block clatters. Off the throttle and near
// idle only: with a foot down, or in gear on the road, the new keys change nothing.
void IdleUnevenness()
{
    struct Out { std::vector<float> x; double mean = 0; };
    auto run = [&](bool on, float rpm, float thr, int gear, float kph, int blocks) {
        es::Preset P = SmallEngine();
        P.als = false;
        P.idleWander = on ? 0.015f : 0.0f; P.idleUneven = on ? 0.35f : 0.0f;
        P.idlePartialBurn = on ? 0.15f : 0.0f; P.idleBlockPa = on ? 0.5f : 0.0f;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = rpm; in.throttle = thr; in.gear = gear; in.speedKph = kph;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        Out o;
        for (int b = 0; b < 100; ++b) e.render(buf.data(), 480);
        const int c0 = e.status().cycles0;
        for (int b = 0; b < blocks; ++b) {
            e.render(buf.data(), 480);
            o.x.insert(o.x.end(), buf.begin(), buf.end());
        }
        o.mean = (e.status().cycles0 - c0) / (rpm / 120.0 * blocks / 100.0);
        return o;
    };
    auto rms = [](const std::vector<float>& a) { double s = 0; for (float v : a) s += (double)v * v; return std::sqrt(s / a.size()); };
    const float idle = SmallEngine().idleRpm;
    const Out on = run(true, idle, 0, 1, 0, 3000), pedal = run(true, idle, 0.06f, 1, 0, 1000), off = run(false, idle, 0, 1, 0, 1000);
    Check(std::fabs(on.mean - 1) < 0.012, "%.4f x the cycles the rpm asks for (want %.0f)", on.mean, 1, "idle: the wander keeps the mean rpm");
    bool finite = true;
    for (float v : on.x) finite &= std::isfinite(v) != 0;
    const double level = 20 * std::log10(rms(on.x) / rms(off.x));
    Check(finite && std::fabs(level) < 6, "level %.1f dB against an even idle (want within %.0f)", level, 6, "idle: uneven, not another loudness");
    auto apart = [&](const Out& a, const Out& b) {   // dB of the difference under b
        double d = 0;
        for (size_t i = 0; i < b.x.size(); ++i) d += std::pow((double)a.x[i] - b.x[i], 2);
        return 10 * std::log10(d / b.x.size() / std::pow(rms(b.x), 2) + 1e-20);
    };
    const double foot = apart(pedal, run(false, idle, 0.06f, 1, 0, 1000)), light = apart(run(true, idle, 0.3f, 1, 0, 300), run(false, idle, 0.3f, 1, 0, 300));
    Check(foot > -10 && light < -20, "difference %.0f dB with the pedal at 0.06, %.0f dB at 0.3", foot, light,
          "idle: uneven also with the pedal at the 0.06 RBR reports, not with a foot down");
    // The block chatters: a click jumps, so it reaches far past the block's modes.
    es::Preset B = SmallEngine();
    B.idleBlockPa = 0.5f;
    Engine e(48000);
    e.setPreset(B);
    es::EngineInput in; in.active = true; in.rpm = idle; in.gear = 1;
    e.setInput(in);
    std::vector<float> buf(960), b(480), block;
    Stems st; st.source[Stems::kBlock] = b.data();
    for (int k = 0; k < 500; ++k) { e.render(buf.data(), 480, &st); if (k >= 100) block.insert(block.end(), b.begin(), b.end()); }
    const double high = DbOf(OctavePow(block, 8000)) - DbOf(OctavePow(block, 2000));
    Check(rms(block) > 0 && high < -18, "8 kHz %.1f dB re 2 kHz (want under %.0f)", high, -18, "idle: the block's knocks are contacts, not clicks");
    const double d = apart(run(true, 5000, 1, 4, 100, 100), run(false, 5000, 1, 4, 100, 100));
    Check(d < -40, "difference %.0f dB (want under %.0f)", d, -40, "idle keys: a car being driven keeps its sound");
}

// blockRadiationDb: the block outside only; the cabin keeps it.
void BlockRadiationTrim()
{
    auto run = [&](float db, float inside) {
        es::Preset P = SmallEngine();
        P.valvetrainPa = 5; P.blockRadiationDb = db;
        Engine e(48000);
        e.setPreset(P);
        e.setInteriorMix(inside);
        es::EngineInput in; in.active = true; in.rpm = 5000; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        std::vector<float> buf(480), out;
        for (int b = 0; b < 100; ++b) { e.render(buf.data(), 240); out.insert(out.end(), buf.begin(), buf.end()); }
        return out;
    };
    auto diff = [](const std::vector<float>& a, const std::vector<float>& b) {
        double m = 0;
        for (size_t i = 0; i < a.size(); ++i) m = std::max(m, (double)std::fabs(a[i] - b[i]));
        return m;
    };
    const double in = diff(run(0, 1), run(-20, 1)), out = diff(run(0, 0), run(-20, 0));
    Check(in == 0 && out > 0, "cabin changes by %.3g (want 0), outside by %.3g", in, out, "blockRadiationDb: trims the block outside and leaves the cabin alone");
}

// The tester's Junction noise slider: its value must play exactly like a preset with that value, and < 0 leave the preset's.
void JunctionNoiseTrim()
{
    auto run = [&](float preset, float trim, float cabin = -1, float inside = 1) {
        es::Preset P = SmallEngine();
        P.junctionNoise = preset;
        P.cabinJunctionNoise = cabin;
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim t;
        t.junctionNoise = trim;
        e.setMixTrim(t);
        e.setInteriorMix(inside);
        es::EngineInput in;
        in.active = true; in.rpm = 5000; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        e.setInput(in);
        std::vector<float> buf(480), out;
        for (int b = 0; b < 100; ++b) {
            e.render(buf.data(), 240);
            out.insert(out.end(), buf.begin(), buf.end());
        }
        return out;
    };
    auto diff = [](const std::vector<float>& a, const std::vector<float>& b) {
        double m = 0;
        for (size_t i = 0; i < a.size(); ++i) m = std::max(m, (double)std::fabs(a[i] - b[i]));
        return m;
    };
    const std::vector<float> preset = run(0.01f, -1), slider = run(0.06f, 0.01f), other = run(0.06f, -1);
    Check(diff(preset, slider) == 0, "max |preset 0.01 - slider 0.01| %.3g, want %.3g", diff(preset, slider), 0.0,
          "junctionNoise trim: the slider plays exactly like a preset with that value");
    Check(diff(preset, other) > 0, "max |0.01 - 0.06| %.3g, want over %.3g", diff(preset, other), 0.0,
          "junctionNoise trim: < 0 leaves the preset's own value");
    const double in = diff(run(0.06f, -1, 0.01f, 1), preset), out = diff(run(0.06f, -1, 0.01f, 0), run(0.06f, -1, -1, 0));
    Check(in == 0 && out == 0, "in the car %.3g off junctionNoise 0.01, outside %.3g off 0.06 (want 0)", in, out,
          "cabinJunctionNoise: replaces junctionNoise in the car and leaves the outside alone");
}

void RoadWindTrim()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140; P.cabinFullScaleDb = 140;
    P.roadNoiseDb = 0; P.windNoiseDb = 0;
    auto run = [&](bool inside, float road, float wind) {
        Engine e(48000);
        e.setPreset(P);
        es::MixTrim t;
        t.exhaust = t.intake = t.mech = t.turbo = t.gearbox = t.ancillary = 0;
        t.road = road; t.wind = wind;
        e.setMixTrim(t);
        e.setInteriorMix(inside ? 1.0f : 0.0f);
        es::EngineInput in;
        in.active = true; in.rpm = 3000; in.throttle = 0; in.gear = 4; in.speedKph = 100;
        if (!inside) {
            in.listenerSet = true; in.listenerX = -6; in.listenerY = 0; in.listenerZ = 1.5f;
            in.listenerYawDeg = 0; in.listenerJump = true;
        }
        e.setInput(in);
        std::vector<float> buf(480);
        double sum = 0;
        for (int b = 0; b < 200; ++b) {
            e.render(buf.data(), 240);
            if (b >= 100) for (float x : buf) sum += (double)x * x;
        }
        return sum;
    };
    const double outRoad = run(false, 1, 1), outNoRoad = run(false, 0, 1), outNoWind = run(false, 1, 0);
    Check(outRoad > 1e-12 && outNoRoad < outRoad * 1e-6, "outside rolling %.2g, road muted %.2g", outRoad, outNoRoad,
          "roadTrim: the outside rolling layer is switched off");
    Check(std::fabs(outNoWind / std::max(outRoad, 1e-30) - 1) < 0.01, "outside wind muted / road %.3f x", outNoWind / std::max(outRoad, 1e-30), 1,
          "roadTrim: the wind has no outside path (on board only)");
    const double inRoad = run(true, 1, 0), inWind = run(true, 0, 1), inBoth = run(true, 1, 1), inNone = run(true, 0, 0);
    std::printf("      in-car road %.3g, wind %.3g, both %.3g, none %.3g\n", inRoad, inWind, inBoth, inNone);
    Check(inRoad > 1e-12 && inWind > 1e-12 && inBoth > inRoad && inBoth > inWind && inNone < inBoth * 1e-6,
          "in-car both %.2g, none %.2g", inBoth, inNone,
          "roadTrim / windTrim: the cabin hears both, each switch removes its own");
}

// A-weighted power of a mono signal (IEC 61672 A curve on a Hann-windowed spectrum): the balance as the ear has it.
double AWeightedPow(std::vector<float> x)
{
    size_t n = 1;
    while (n < x.size()) n <<= 1;
    std::vector<std::complex<double>> a(n);
    for (size_t k = 0; k < x.size(); ++k)
        a[k] = x[k] * (0.5 - 0.5 * std::cos(2 * kPiD * k / std::max<size_t>(x.size() - 1, 1)));
    for (size_t i = 1, j = 0; i < n; ++i) {   // iterative radix-2 FFT
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const std::complex<double> w = std::polar(1.0, -2 * kPiD / len);
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> z = 1;
            for (size_t k = 0; k < len / 2; ++k, z *= w) {
                const std::complex<double> u = a[i + k], v = a[i + k + len / 2] * z;
                a[i + k] = u + v; a[i + k + len / 2] = u - v;
            }
        }
    }
    double p = 0;
    for (size_t k = 1; k < n / 2; ++k) {
        const double f = (double)k * kFs / n, f2 = f * f;
        const double ra = 12194.0 * 12194.0 * f2 * f2 /
                          ((f2 + 20.6 * 20.6) * std::sqrt((f2 + 107.7 * 107.7) * (f2 + 737.9 * 737.9)) * (f2 + 12194.0 * 12194.0));
        p += std::norm(a[k]) * (ra / 0.7943) * (ra / 0.7943);
    }
    return p;
}

// A replay's trackside camera 37 m ahead of the car, as the plugin logs it (camera 7 in a Fabia replay), heard by the
// legacy listener in the physical profile (ReplayAcoustics=1: true distance, outsideReverbM 16) and the older replay
// profile (ReplayAcoustics=0: 0.15 past 5 m, outsideReverbM 32): ahead of the car the engine is heard
// with the exhaust, whose lows bend round the body. Each voice soloed with the road and wind layers off (left on, the engine's side
// would count the road five times and the exhaust's once), A-weighted as the ear weighs it.
void OutsideBalanceReplay()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    P.stereoWidth = 0; P.fullScaleDb = 140;
    es::EngineInput base; base.active = true; base.rpm = 6000; base.throttle = 1; base.gear = 4; base.speedKph = 100;
    base.coolantC = 90;
    base.listenerSet = true;
    base.listenerX = 36.9f; base.listenerY = -1.5f; base.listenerZ = 5.9f; base.listenerYawDeg = 2.3f;
    base.listenerJump = true;
    const wchar_t* name[6] = {L"exhaust", L"intake", L"block", L"turbo", L"gearbox", L"ancillary"};
    for (int profile = 0; profile < 2; ++profile) {
        es::Preset Q = P;
        Q.outsideReverbM = profile == 0 ? 16.0f : 32.0f;
        base.listenerNearer = profile == 0 ? 1.0f : 0.15f;
        double pw[6] = {};
        for (int v = 0; v < 6; ++v) {
            Engine e(48000);
            e.setPreset(Q);
            e.setInteriorMix(0);
            es::MixTrim t;
            t.exhaust = v == 0; t.intake = v == 1; t.mech = v == 2;
            t.turbo = v == 3; t.gearbox = v == 4; t.ancillary = v == 5;
            t.road = 0; t.wind = 0;
            e.setMixTrim(t);
            e.setInput(base);
            std::vector<float> buf(480), mono;
            for (int b = 0; b < 300; ++b) {
                e.render(buf.data(), 240);
                if (b >= 100) for (int k = 0; k < 240; ++k) mono.push_back(buf[2 * k]);
            }
            pw[v] = AWeightedPow(mono);
        }
        double total = 0;
        for (double p : pw) total += p;
        std::printf("      %ls, A-weighted:\n", profile == 0 ? L"physical (reverb 16 m, true distance)" : L"old replay (reverb 32 m, 0.15 past 5 m)");
        for (int v = 0; v < 6; ++v)
            std::printf("        %-9ls %5.1f%%\n", name[v], 100 * pw[v] / std::max(total, 1e-30));
        const double engine = pw[1] + pw[2] + pw[3] + pw[4] + pw[5];
        const double db = 10 * std::log10(std::max(engine, 1e-30) / std::max(pw[0], 1e-30));
        std::printf("        engine vs exhaust: %+5.1f dB\n", db);
        Check(db > -9, "engine %+.1f dB(A) over the exhaust (want > %.0f)", db, -9,
              profile == 0 ? "replay physical: a trackside camera 37 m ahead hears the engine with the exhaust"
                           : "replay old profile: the same balance survives the compressed distance");
    }
}

double OctavePow(const std::vector<float>& x, float fc);

// The GR Yaris coming at a trackside camera, with the mix it was heard with: engine and exhaust both present; going
// away, the exhaust.
void TracksideEngineBalance()
{
    es::Preset preset;
    std::string err;
    if (!es::LoadPreset(L"presets\\toyota_gr_yaris_rally2.ini", preset, err)) {
        std::printf("FAIL  GR Yaris preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    preset.fullScaleDb = 140;
    auto render = [&](double cameraX, bool engine) {
        Engine e(48000);
        e.setPreset(preset);
        e.setInteriorMix(0);
        es::MixTrim trim;
        trim.exhaust = engine ? 0.0f : 1.0f;
        trim.mech = trim.intake = trim.turbo = trim.gearbox = engine ? 1.0f : 0.0f;
        trim.ancillary = trim.brakes = trim.road = trim.wind = 0;
        e.setMixTrim(trim);
        es::EngineInput in;
        in.active = true;
        in.rpm = 6000; in.throttle = 0.9f; in.gear = 4; in.speedKph = 100; in.coolantC = 90;
        std::vector<float> mono, buf(480);
        for (int b = 0; b < 240; ++b) {
            const double t = b * 0.005;
            in.camera = Frame(t, es::ListenerRole::Exterior, {t * 100 / 3.6, 0, 0}, {cameraX, 4, 2}, cameraX > 0 ? kPiD : 0.0);
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b >= 100) for (int i = 0; i < 480; i += 2) mono.push_back(buf[i]);
        }
        return AWeightedPow(mono);
    };
    const double ahead = 10 * std::log10(render(53, true) / render(53, false)), behind = 10 * std::log10(render(-12, true) / render(-12, false));
    Check(std::fabs(ahead) < 14, "engine over exhaust %.1f dB(A) (within %.0f dB)", ahead, 14, "trackside approach: the engine and the exhaust are both present");
    Check(behind < -6, "engine over exhaust %.1f dB(A) (want < %.0f)", behind, -6, "trackside: going away the exhaust rules");
}


double Pow(const std::vector<float>& x, size_t from = 0, size_t to = 0, int stride = 1, int off = 0)
{
    if (!to) to = x.size();
    double s = 0;
    long n = 0;
    for (size_t k = from + off; k < to; k += stride) { s += (double)x[k] * x[k]; ++n; }
    return n ? s / n : 0;
}

// An engine whose only radiating source is its exhaust tail (no intake mouth sound, no block, gearbox, road, field):
// the exterior paths of one point source.
es::Preset OneSource()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0.25f; P.jetNoise = 0; P.junctionNoise = 0;
    return P;
}

// The central invariant: with the same telemetry, preset and seed, the sources (and the engine) are the same sample for
// sample whatever the camera does. Stems on or off changes no output sample either.
void CameraInvariance()
{
    es::Preset P = SmallEngine();
    P.valvetrainPa = 1; P.gearboxPa = 80; P.gearboxCabinPa = 10; P.roadNoiseDb = 0;
    es::EngineInput in; in.active = true; in.rpm = 5000; in.throttle = 1; in.gear = 4; in.speedKph = 80;
    auto orbit = [](double t) { return Frame(t, es::ListenerRole::Exterior, {30 * t, 0, 0}, {30 * t + 8 * std::cos(t * 3), 8 * std::sin(t * 3), 1.5}, t * 3 + 3.14); };
    auto driver = [](double t) { return Frame(t, es::ListenerRole::Driver, {30 * t, 0, 0}, {30 * t, 0.38, 1.0}, 0.4 * std::sin(t)); };
    auto cuts = [](double t) {
        int c = (int)(t / 0.25);
        es::ListenerRole r[6] = {es::ListenerRole::Driver, es::ListenerRole::Backseat, es::ListenerRole::Bonnet, es::ListenerRole::Bumper,
                                 es::ListenerRole::Exterior, es::ListenerRole::Exterior};
        return Frame(t, r[c % 6], {30 * t, 0, 0}, {30 * t - 6 + c, -3.0 * (c % 2), 1.4}, 0, c);
    };
    WorldRun a = RenderWorld(P, in, 1.5, orbit), b = RenderWorld(P, in, 1.5, driver), c = RenderWorld(P, in, 1.5, cuts);
    double worst = 0;
    for (int i = 0; i < Stems::kSources; ++i)
        for (size_t k = 0; k < a.src[i].size(); ++k)
            worst = std::max({worst, (double)std::fabs(a.src[i][k] - b.src[i][k]), (double)std::fabs(a.src[i][k] - c.src[i][k])});
    bool same = a.st.back().cycles0 == b.st.back().cycles0 && a.st.back().imep0 == c.st.back().imep0 && a.st.back().map == b.st.back().map;
    Check(worst == 0 && same, "max source difference %.2g (want %.0f)", worst, 0,
          "camera invariance: orbit, driver and a six-camera cut sequence leave every source stem and the engine identical");
    WorldRun d = RenderWorld(P, in, 0.5, orbit, false);
    double diff = 0;
    for (size_t k = 0; k < d.out.size(); ++k) diff = std::max(diff, (double)std::fabs(d.out[k] - a.out[k]));
    Check(diff == 0, "max output difference %.2g (want %.0f)", diff, 0, "stems: capturing them changes no output sample");
    // The receiver stems add up to their receivers' outputs: exterior (no High cut on SmallEngine). The output is the
    // limiter's, which looks ahead: it comes out a fixed delay after the stems (found here, a whole number of frames).
    double sumErr = 1e30, peak = 0;
    int lagFound = -1;
    for (int lag = 0; lag <= 200; ++lag) {
        double worst = 0, pk = 0;
        for (size_t k = a.out.size() * 3 / 4; k + 2 * lag < a.out.size(); ++k) {   // past the fade-in (0.1 s time constant)
            double ext = a.rcv[Stems::kDirect][k] + a.rcv[Stems::kGround][k] + a.rcv[Stems::kExteriorLate][k];
            worst = std::max(worst, std::fabs(ext - a.out[k + 2 * lag]));
            pk = std::max(pk, (double)std::fabs(a.out[k + 2 * lag]));
        }
        if (worst < sumErr) { sumErr = worst; peak = pk; lagFound = lag; }
    }
    std::printf("      the output follows the stems by %d samples (the limiter's look-ahead)\n", lagFound);
    Check(sumErr <= 1e-3 * peak, "%.2g of the peak (want < %.0g)", sumErr / peak, 1e-3, "stems: direct + ground + late = the exterior output (loudness and limiter off)");
}

// The outside mic's front / rear balance: each source has its own place, so a mic ahead of the car hears the front
// sources (intake, block, turbo) over the tailpipe, and one behind hears the tailpipe. Measured here per source with
// the trims (the geometry alone), so the engine's source levels don't hide it.
void OutsideBalance()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 16; P.stereoWidth = 0; P.fullScaleDb = 140;
    es::EngineInput base; base.active = true; base.rpm = 6000; base.throttle = 1; base.gear = 4; base.speedKph = 100;
    const wchar_t* name[6] = {L"exhaust", L"intake", L"block", L"turbo", L"gearbox", L"ancillary"};
    double pw[6][2] = {};
    for (int v = 0; v < 6; ++v) {
        Engine e(48000);
        e.setPreset(P);
        e.setInteriorMix(0);   // the outside listener only: the cabin paths would swamp the mic's geometry
        es::MixTrim t;
        t.exhaust = v == 0; t.intake = v == 1; t.mech = v == 2;
        t.turbo = v == 3; t.gearbox = v == 4; t.ancillary = v == 5;
        e.setMixTrim(t);
        for (int side = 0; side < 2; ++side) {
            es::EngineInput q = base;
            q.listenerSet = true;
            q.listenerX = side == 0 ? 6.0f : -6.0f;
            q.listenerY = 0; q.listenerZ = 1.5f; q.listenerYawDeg = side == 0 ? 180.0f : 0.0f;
            q.listenerJump = true;
            e.setInput(q);
            std::vector<float> buf(480);
            double sum = 0;
            for (int b = 0; b < 200; ++b) {
                e.render(buf.data(), 240);
                if (b >= 100) for (float x : buf) sum += (double)x * x;
            }
            pw[v][side] = sum;
        }
    }
    double total[2] = {0, 0};
    for (int v = 0; v < 6; ++v) for (int s = 0; s < 2; ++s) total[s] += pw[v][s];
    for (int v = 0; v < 6; ++v)
        std::printf("      %-9ls front %6.1f dB  rear %6.1f dB  (front %5.1f%% / rear %5.1f%% of the mix)\n", name[v],
                    10 * std::log10(std::max(pw[v][0], 1e-30)), 10 * std::log10(std::max(pw[v][1], 1e-30)),
                    100 * pw[v][0] / std::max(total[0], 1e-30), 100 * pw[v][1] / std::max(total[1], 1e-30));
    const double frontExh = 10 * std::log10(std::max(pw[0][0], 1e-30) / std::max(pw[1][0] + pw[2][0], 1e-30));
    const double rearExh = 10 * std::log10(std::max(pw[0][1], 1e-30) / std::max(pw[1][1] + pw[2][1], 1e-30));
    Check(rearExh - frontExh > 12.0, "exhaust over intake+block: %.1f dB ahead, %.1f dB behind", frontExh, rearExh,
          "outside: the mic's place moves the balance from the engine to the exhaust");
}

// ---- Listener position: the body's shadow and the front / side / rear balance ----

// Octave-band power of one channel around fc: two cascaded RBJ band-passes (Q 1.41), so the neighbouring engine
// orders don't leak in. The analysed span is 0.8 s past the fades.
double OctavePow(const std::vector<float>& x, float fc)
{
    es::ac::BandPass b1, b2;
    b1.Set(fc, 1.41f, 48000.0f);
    b2.Set(fc, 1.41f, 48000.0f);
    double s = 0;
    long n = 0;
    for (float v : x) {
        float y = b2.Run(b1.Run(v));
        s += (double)y * y;
        ++n;
    }
    return n ? s / n : 0;
}

double DbOf(double p) { return 10.0 * std::log10(std::max(p, 1e-30)); }

// One group of voices heard from one angle (0 = ahead, 90 = left, 180 = behind), 6 m out at 1.2 m height, dry:
// 0 = the exhaust, 1 = the engine sources (intake, block, turbo, gearbox, ancillaries), 2 = every voice.
std::vector<float> PolarRender(const es::Preset& P0, const es::EngineInput& base, int group, float angleDeg)
{
    es::Preset P = P0;
    P.stereoWidth = 0; P.outsideReverbM = 0; P.fullScaleDb = 140;
    Engine e(48000);
    e.setPreset(P);
    e.setInteriorMix(0);
    es::MixTrim t;
    t.exhaust = group == 0 || group == 2;
    t.intake = t.mech = t.turbo = t.gearbox = t.ancillary = group == 1 || group == 2;
    t.road = t.wind = 0;
    e.setMixTrim(t);
    es::EngineInput q = base;
    const double a = angleDeg * kPiD / 180.0;
    q.listenerSet = true;
    q.listenerX = 6.0f * (float)std::cos(a);
    q.listenerY = 6.0f * (float)std::sin(a);
    q.listenerZ = 1.2f;
    q.listenerYawDeg = angleDeg + 180.0f;
    q.listenerJump = true;
    e.setInput(q);
    std::vector<float> out, buf(480);
    for (int b = 0; b < 240; ++b) {
        e.render(buf.data(), 240);
        if (b < 80) continue;
        for (int k = 0; k < 480; k += 2) out.push_back(buf[k]);
    }
    return out;
}

// The simulated car on the Fabia: the engine is screened toward the rear and the tailpipe toward the front, more so in
// the highs, which do not bend round the body.
void PolarBalance()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    es::EngineInput base; base.active = true; base.rpm = 6000; base.throttle = 1; base.gear = 4; base.speedKph = 100;
    base.coolantC = 90;
    const float band[6] = {125, 250, 500, 1000, 2000, 4000};
    double eng[3][6], exh[3][6];
    for (int a = 0; a < 3; ++a) {
        const std::vector<float> e = PolarRender(P, base, 1, 90.0f * a), x = PolarRender(P, base, 0, 90.0f * a);
        for (int b = 0; b < 6; ++b) { eng[a][b] = DbOf(OctavePow(e, band[b])); exh[a][b] = DbOf(OctavePow(x, band[b])); }
    }
    std::printf("      dB re the same source from ahead: at the side, behind\n");
    for (int b = 0; b < 6; ++b)
        std::printf("      %5.0f Hz   engine %6.1f %6.1f    exhaust %6.1f %6.1f    engine over exhaust ahead %6.1f, behind %6.1f\n", band[b],
                    eng[1][b] - eng[0][b], eng[2][b] - eng[0][b], exh[1][b] - exh[0][b], exh[2][b] - exh[0][b], eng[0][b] - exh[0][b], eng[2][b] - exh[2][b]);
    Check(eng[2][3] - eng[0][3] < -2, "behind - ahead %.1f dB (want < %.0f)", eng[2][3] - eng[0][3], -2, "simulated car: the engine is screened toward the rear at 1 kHz");
    Check(exh[2][3] - exh[0][3] > 4, "behind - ahead %.1f dB (want > %.0f)", exh[2][3] - exh[0][3], 4, "simulated car: the tailpipe is screened toward the front at 1 kHz");
    Check(exh[2][5] - exh[0][5] > exh[2][0] - exh[0][0] + 2.5, "%.1f dB at 4 kHz, %.1f dB at 125 Hz", exh[2][5] - exh[0][5], exh[2][0] - exh[0][0],
          "simulated car: the tailpipe's lows bend round the body, its highs do not");
    double all[2][2] = {};   // ahead, behind; engine, exhaust
    for (int b = 0; b < 6; ++b) for (int a = 0; a < 2; ++a) { all[a][0] += std::pow(10, eng[2 * a][b] / 10); all[a][1] += std::pow(10, exh[2 * a][b] / 10); }
    const double ahead = 10 * std::log10(all[0][0] / all[0][1]), behind = 10 * std::log10(all[1][0] / all[1][1]);
    Check(ahead > -6 && behind < -6, "engine over exhaust %.1f dB ahead, %.1f dB behind", ahead, behind,
          "simulated car: ahead the engine is heard with the exhaust, behind the exhaust rules");
}

// The wave simulation against the exact answer: a point source over a rigid road and its mirror image, at listeners in
// different directions, up to the frequency it is used to.
void WaveFieldExact()
{
    syn::WaveField f;
    f.Build({-2.4, -2.4, 0}, {2.4, 2.4, 2.4}, 0.06, nullptr, 0.0f);
    const es::Vec3 from(0.1, -0.05, 0.6), at[3] = {{1.8, 0.2, 1.1}, {-1.0, 1.5, 0.4}, {0.6, -0.9, 1.9}};
    syn::WaveField::Point s, l[3];
    bool in = f.At(from, s);
    for (int i = 0; i < 3; ++i) in &= f.At(at[i], l[i]);
    f.Clear();
    const double dt = f.Dt();
    const int n = 1400;
    const double hz[4] = {120, 250, 450, 700};
    std::complex<double> got[3][4] = {}, sent[4] = {};
    for (int k = 0; k < n; ++k) {
        const double u = (k * dt - 0.004) / 0.0006, x = u * std::exp(-0.5 * u * u);
        f.Drive(s, (float)x);
        f.Step();
        for (int h = 0; h < 4; ++h) {
            const auto w = std::polar(1.0, -2 * kPiD * hz[h] * k * dt);
            sent[h] += x * w;
            for (int i = 0; i < 3; ++i) got[i][h] += (double)f.Read(l[i]) * w;
        }
    }
    double worst = 0;
    for (int i = 0; i < 3; ++i) for (int h = 0; h < 4; ++h) {
        const double k = 2 * kPiD * hz[h] / 343, r = (at[i] - from).Norm(), m = (at[i] - es::Vec3(from.x, from.y, -from.z)).Norm();
        const double want = std::abs(std::polar(1 / r, -k * r) + std::polar(1 / m, -k * m)), db = 20 * std::log10(std::abs(got[i][h] / sent[h]) / want);
        std::printf("      listener %d, %.0f Hz: %+.2f dB\n", i + 1, hz[h], db);
        worst = std::max(worst, std::fabs(db));
    }
    Check(in && worst < 3, "off by %.2f dB at most (want < %.0f)", worst, 3, "wave simulation: a source over the road, against the exact solution");
}

// What the simulation says about a car: mirror symmetric for a source on the centre line, an exhaust on the right side
// louder on the right, the bay's sources normalised over all directions.
void RadiationPatterns()
{
    using syn::Radiation;
    const syn::CarBody body;
    const auto r = Radiation::Of(body, {{{-2.0, 0, 0.30}, {-1, 0, 0}}, {{-0.5, -0.88, 0.22}, {0, -1, 0}}, {{1.3, 0, 0.5}, {1, 0, 0}, true}},
                                 {1.6, 0, 1.15}, {2.4, 0, 0.45});
    double uneven = 0;
    for (int i = 0; i < 12; ++i) {
        const double a = kPiD * i / 12;
        const auto left = r->Towards(0, {10 * std::cos(a), 10 * std::sin(a), 1.5}), right = r->Towards(0, {10 * std::cos(a), -10 * std::sin(a), 1.5});
        for (int b = 0; b < Radiation::kBands; ++b) uneven = std::max(uneven, std::fabs(20 * std::log10((double)left[b] / right[b])));
    }
    Check(uneven < 0.5, "left - right %.2f dB at most (want < %.1f)", uneven, 0.5, "simulated car: a central exhaust sounds the same on both sides");
    const auto db = [&](int place, es::Vec3 to, int band) { return 20 * std::log10((double)r->Towards(place, to)[band]); };
    const double low = db(0, {-10, 0, 1.5}, 0) - db(0, {10, 0, 1.5}, 0), high = db(0, {-10, 0, 1.5}, 3) - db(0, {10, 0, 1.5}, 3);
    Check(low > 0 && high > low + 4, "behind - ahead %.1f dB in the lows, %.1f dB in the highs", low, high, "simulated car: the shadow ahead of a tailpipe is deeper in the highs");
    const double side = db(1, {-0.5, -10, 1.5}, 3) - db(1, {-0.5, 10, 1.5}, 3);
    Check(side > 6, "right - left %.1f dB (want > %.0f)", side, 6, "simulated car: a side exhaust is heard on its own side");
    double level = 0;
    for (float g : r->Of(2).mean) level += 20 * std::log10((double)g) / Radiation::kBands;
    Check(std::fabs(level) < 0.05, "%.3f dB over all directions and bands (want %.0f)", level, 0, "simulated car: a fitted source keeps its level");
}

// A cab-over truck: the same both sides for a source on the centre line ahead of its one-sided tank, the cab's shadow
// ahead of an outlet behind it, and nothing the engine or the driver needs left inside a wall.
void TruckBody()
{
    using syn::Radiation;
    for (const wchar_t* path : {L"presets\\scania_770s_v8.ini", L"presets\\iveco_turbostar_19048.ini"}) {
        es::Preset P;
        std::string err;
        if (!es::LoadPreset(path, P, err)) { Check(false, "%.0f", 0, 1, "truck: preset loads"); continue; }
        const syn::CarBody body = syn::CarBody::Of(P);
        const es::Vec3 bonnet{P.bonnetMic[0], P.bonnetMic[1], P.bonnetMic[2]}, bumper{P.bumperMic[0], P.bumperMic[1], P.bumperMic[2]}, engine{P.engineX, 0, P.engineZ};
        Check(body.truck && !body.Solid(engine) && !body.Solid(bonnet) && !body.Solid(bumper) && body.Solid({0, 0, 2.0}) && !body.Solid({body.rearAxle + 1.5, 0, 0.9}),
              "%.0f (want %.0f)", 1, 1, "truck: engine and cameras in the open, the cab solid, the chassis open between its rails");
        const auto r = Radiation::Of(body, {{engine, body.BayOut(engine.x), true}, {{-2.35, -1.2, 0.5}, {0, -1, 0}}}, bonnet, bumper);
        const auto db = [&](int place, es::Vec3 to, int band) { return 20 * std::log10((double)r->Towards(place, to)[band]); };
        const double mid = 0.5 * (body.front + body.rear), ahead = std::fabs(db(0, {mid + 10, 3, 1.6}, 1) - db(0, {mid + 10, -3, 1.6}, 1));
        Check(ahead < 1.5, "left - right %.2f dB (want < %.1f)", ahead, 1.5, "truck: the engine is heard ahead alike on both sides");
        const double shadow = db(1, {mid - 10, -3, 1.6}, 3) - db(1, {mid + 10, 3, 1.6}, 3), side = db(1, {-2.35, -10, 1.6}, 3) - db(1, {-2.35, 10, 1.6}, 3);
        Check(shadow > 3, "behind right - ahead left %.1f dB (want > %.0f)", shadow, 3, "truck: the cab shades what is ahead from the exhaust");
        Check(side > 3, "right - left %.1f dB (want > %.0f)", side, 3, "truck: a side exhaust is heard on its own side");
    }
}

void ListenerHeading()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    P.stereoWidth = 0; P.outsideReverbM = 0; P.fullScaleDb = 140;
    auto render = [&](double yawDeg, double angleDeg) {
        Engine e(48000);
        e.setPreset(P);
        e.setInteriorMix(0);
        const es::Quat q = es::Quat::Yaw(yawDeg * kPiD / 180.0);
        es::EngineInput in;
        in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 100; in.coolantC = 90;
        in.camera.valid = true;
        in.camera.role = es::ListenerRole::Exterior;
        in.camera.car.p = es::Vec3(10, -20, 0);
        in.camera.car.q = q;
        const double a = angleDeg * kPiD / 180.0;
        in.camera.mic.p = in.camera.car.ToWorld(es::Vec3(8 * std::cos(a), 8 * std::sin(a), 1.2));
        in.camera.mic.q = q;
        std::vector<float> out, buf(480);
        for (int b = 0; b < 240; ++b) {
            in.camera.audioTime = in.camera.captureTime = b * 240 / 48000.0;
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b < 80) continue;
            for (int k = 0; k < 480; k += 2) out.push_back(buf[k]);
        }
        return out;
    };
    const double hi0 = DbOf(OctavePow(render(0, 0), 2000)), hiRear = DbOf(OctavePow(render(0, 180), 2000));
    // No edge at the side of the car: 10 degrees across it move the level little.
    const double hi85 = DbOf(OctavePow(render(0, 85), 2000)), hi95 = DbOf(OctavePow(render(0, 95), 2000));
    Check(std::fabs(hi85 - hi95) < 1.5, "85 - 95 deg %.2f dB", hi85 - hi95, 0.0, "listener position: the balance has no edge at the car's side");
    for (double yaw : {90.0, 180.0, -135.0}) {
        const double hi = DbOf(OctavePow(render(yaw, 0), 2000));
        Check(std::fabs(hi - hi0) < 0.5, "2 kHz ahead %.2f dB re heading 0", hi - hi0, 0.0, "listener position: the view from ahead doesn't depend on the car's heading");
    }
    Check(std::fabs(hi0 - hiRear) > 1.0, "ahead - behind %.1f dB (want a difference)", hi0 - hiRear, 1.0, "listener position: ahead and behind differ at 2 kHz");
}

// outsideFieldDecay: the field falls with distance past the critical distance, not nearer than it; 0 keeps it level.
void OutdoorFieldDecay()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    P.stereoWidth = 0; P.outsideReverbM = 5; P.fullScaleDb = 140;
    auto level = [&](float decay, float x) {
        es::Preset Q = P;
        Q.outsideFieldDecay = decay;
        Engine e(48000);
        e.setPreset(Q);
        e.setInteriorMix(0);
        es::EngineInput in;
        in.rpm = 3000; in.throttle = 1; in.speedKph = 0; in.active = true;
        in.listenerSet = true; in.listenerX = x; in.listenerY = 0; in.listenerZ = 0.3f; in.listenerJump = true;
        e.setInput(in);
        std::vector<float> buf(2 * 480);
        double sum = 0;
        long cnt = 0;
        for (int b = 0; b < 500; ++b) {
            e.render(buf.data(), 480);
            if (b < 300) continue;
            for (float s : buf) { sum += (double)s * s; ++cnt; }
        }
        return 10 * std::log10(sum / cnt + 1e-30);
    };
    const double kept = level(0, -102) - level(0, -202);
    const double fall = level(1, -102) - level(1, -202);
    Check(std::fabs(kept) < 2.5, "%.2f dB (want ~0)", kept, 0.0, "outside field: decay 0 keeps its level with distance");
    Check(std::fabs(fall - 6) < 1.5, "%.2f dB (want 6)", fall, 6.0, "outside field: decay 1 falls 6 dB per doubling");
    const double nearDiff = level(1, -3) - level(0, -3);
    Check(std::fabs(nearDiff) < 0.2, "%.2f dB (want 0)", nearDiff, 0.0, "outside field: nearer than the critical distance, decay changes nothing");
}

// The paths are linear in the source pressures: the six voices rendered alone add up sample for sample to the render
// with every voice on. Their power sum is not the same as their coherent sum at low frequency; that difference is the
// interference a listener at a given place hears (engine and exhaust are driven by the same firing events).
void CoherentSum()
{
    es::Preset P = SmallEngine();
    P.outsideReverbM = 0; P.stereoWidth = 0; P.fullScaleDb = 140;
    es::EngineInput base; base.active = true; base.rpm = 3000; base.throttle = 1; base.gear = 3; base.speedKph = 60;
    auto run = [&](const es::MixTrim& t, float angleDeg) {
        Engine e(48000);
        e.setPreset(P);
        e.setInteriorMix(0);
        e.setMixTrim(t);
        es::EngineInput q = base;
        const double a = angleDeg * kPiD / 180.0;
        q.listenerSet = true;
        q.listenerX = 6.0f * (float)std::cos(a);
        q.listenerY = 6.0f * (float)std::sin(a);
        q.listenerZ = 1.2f;
        q.listenerYawDeg = angleDeg + 180.0f;
        q.listenerJump = true;
        e.setInput(q);
        std::vector<float> out, buf(480), dir(480);
        Stems st;
        st.receiver[Stems::kDirect] = dir.data();
        for (int b = 0; b < 200; ++b) {
            e.render(buf.data(), 240, &st);
            if (b < 80) continue;
            for (int k = 0; k < 240; ++k) out.push_back(dir[2 * k]);
        }
        return out;
    };
    es::MixTrim one[6], all;
    for (int i = 0; i < 6; ++i) {
        one[i].exhaust = i == 0; one[i].intake = i == 1; one[i].mech = i == 2;
        one[i].turbo = i == 3; one[i].gearbox = i == 4; one[i].ancillary = i == 5;
        one[i].road = one[i].wind = 0;
    }
    all.road = all.wind = 0;
    std::vector<float> solo[6], every;
    for (int i = 0; i < 6; ++i) solo[i] = run(one[i], 0);
    every = run(all, 0);
    double maxDiff = 0, peak = 0;
    const size_t n = std::min(every.size(), solo[0].size());
    for (size_t k = 0; k < n; ++k) {
        double sum = 0;
        for (int i = 0; i < 6; ++i) sum += solo[i][k];
        maxDiff = std::max(maxDiff, std::fabs(sum - every[k]));
        peak = std::max(peak, (double)std::fabs(every[k]));
    }
    Check(maxDiff <= 1e-5 * std::max(peak, 1e-9), "max difference %.2g of the peak (want < %.0g)", maxDiff / std::max(peak, 1e-9), 1e-5,
          "source paths: the six solo renders add up to the all-voice render");
    // Coherent vs power sum at 125 / 250 Hz, ahead and at the side. Interference makes the coherent sum differ.
    double worst = 0;
    for (float ang : {0.0f, 90.0f}) {
        std::vector<float> m = run(all, ang);
        double s[6];
        for (int i = 0; i < 6; ++i) {
            const std::vector<float> v = run(one[i], ang);
            s[i] = OctavePow(v, 125.0f);
        }
        double pAll = OctavePow(m, 125.0f), pSum = 0;
        for (int i = 0; i < 6; ++i) pSum += s[i];
        double d = 10.0 * std::log10(std::max(pAll, 1e-30) / std::max(pSum, 1e-30));
        std::printf("      125 Hz, %.0f deg: coherent %.1f dB over the power sum\n", ang, d);
        worst = std::max(worst, std::fabs(d));
    }
    Check(worst > 0.5, "worst coherent-power difference %.1f dB (want > 0.5)", worst, 0.5,
          "source paths: engine and exhaust interfere at low frequency, they do not add as independent powers");
}

// Exterior: an isolated source loses 6.02 dB per doubling of distance; a stationary source arrives after its flight
// time (within 2 samples).
void WorldSpreading()
{
    es::Preset P = OneSource();
    P.stereoWidth = 0;   // one omni mic: no pattern
    es::EngineInput in; in.active = true; in.rpm = 3000; in.throttle = 0.5f;

    auto at = [&](double d) {
        // The tail is at (-2, 0.3, 0.3) in the car; the mic d metres behind it, on its axis' line, at its height.
        return RenderWorld(P, in, 1.0, [d](double t) { return Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, {-2 - d, 0.3, 0.3}, 0); });
    };
    WorldRun a = at(20), b = at(40);
    // The low band (no air absorption, no beaming there): 2-pole low-pass at 500 Hz of the direct stem.
    auto lowPow = [](const std::vector<float>& x) {
        es::ac::LowPass l1, l2; l1.Set(500, 48000); l2.Set(500, 48000);
        double s = 0; long n = 0;
        for (size_t k = 48000; k < x.size(); k += 2) { float y = l2.Run(l1.Run(x[k])); if (k > 72000) { s += (double)y * y; ++n; } }
        return s / n;
    };
    double db = 10 * std::log10(lowPow(a.rcv[Stems::kDirect]) / lowPow(b.rcv[Stems::kDirect]));
    Check(std::fabs(db - 6.02) < 0.25, "%.2f dB (want 6.02 +- 0.25)", db, 6.02, "world exterior: an isolated source loses 6 dB per doubling of distance");
    // Flight time: the direct stem against the exhaust source stem (the intake mouth sits elsewhere: intake trimmed off).

    double d = 30.0;
    Engine e(48000);
    es::Preset Q = OneSource(); Q.stereoWidth = 0;
    e.setPreset(Q);
    es::MixTrim t; t.intake = 0; t.mech = 0; t.gearbox = 0; e.setMixTrim(t);
    std::vector<float> buf(480), src(240), dir(480), xs, ys;
    Stems st; st.source[Stems::kExhaust] = src.data(); st.receiver[Stems::kDirect] = dir.data();
    for (int b = 0; b < 400; ++b) {
        es::EngineInput q = in;
        q.camera = Frame(b * 240 / 48000.0, es::ListenerRole::Exterior, {0, 0, 0}, {-2 - d, 0.3, 0.3}, 0);
        e.setInput(q);
        e.render(buf.data(), 240, &st);
        if (b < 100) continue;
        for (int k = 0; k < 240; ++k) { xs.push_back(src[k]); ys.push_back(dir[2 * k]); }
    }
    const double want = d / 343.0 * 48000;
    double best = -1e30; int bi = 0;
    for (int lag = (int)want - 20; lag <= (int)want + 20; ++lag) {
        double s = 0;
        for (size_t k = 0; k + lag < ys.size(); ++k) s += (double)xs[k] * ys[k + lag];
        if (s > best) { best = s; bi = lag; }
    }
    Check(std::fabs(bi - want) <= 2, "%.0f samples (flight time %.1f)", bi, want, "world exterior: a stationary source arrives after its flight time");
}

// Doppler from the moving delay alone: a car at 120 km/h towards a fixed mic, far approach ~343 / (343 - 33.3) = 1.108 x
// the emitted pitch, far departure ~0.911; a chase camera riding with the car hears no shift.
void WorldDoppler()
{
    es::Preset P = OneSource();
    P.stereoWidth = 0;
    es::EngineInput in; in.active = true; in.rpm = 3000; in.throttle = 0.6f;   // firing: 100 Hz
    const double v = 120 / 3.6;
    auto pass = [&](double t) { return Frame(t, es::ListenerRole::Exterior, {-150 + v * t, 0, 0}, {0, 3, 1.4}, 3.14159); };
    WorldRun w = RenderWorld(P, in, 9.0, pass);
    auto peak = [&](const std::vector<float>& x, double t0, double t1, int stride, double f0, double f1) {
        std::vector<float> seg;
        for (size_t k = (size_t)(t0 * 48000) * stride; k < (size_t)(t1 * 48000) * stride; k += stride) seg.push_back(x[k]);
        return Peak(seg, f0, f1);
    };
    // Source pitch (from the source stem), approach window t 1.0-2.0 s (car 117-83 m before), departure 7.5-8.5 s.
    double fs0 = peak(w.src[Stems::kExhaust], 1.0, 2.0, 1, 80, 120);
    double fa = peak(w.rcv[Stems::kDirect], 1.0 + 100 / 343.0, 2.0 + 100 / 343.0, 2, 95, 125);
    double fd = peak(w.rcv[Stems::kDirect], 7.6, 8.5, 2, 75, 105);
    Check(std::fabs(fa / fs0 - 1.108) < 0.008, "x %.4f (want %.3f)", fa / fs0, 1.108, "Doppler: far approach at 120 km/h");
    Check(std::fabs(fd / fs0 - 0.911) < 0.008, "x %.4f (want %.3f)", fd / fs0, 0.911, "Doppler: far departure");
    WorldRun c = RenderWorld(P, in, 3.0, [&](double t) { return Frame(t, es::ListenerRole::Exterior, {v * t, 0, 0}, {v * t - 6, 0, 1.4}, 0); });
    // A translating replay microphone supplies position updates at frame rate.
    // With the engine stationary its radial camera velocity alone shifts the note.
    in.source = 1;
    WorldRun movingMic = RenderWorld(P, in, 4.0, [&](double t) {
        const double x = 80.0 - 22.0 * std::min(t, 2.0) + 22.0 * std::max(0.0, t - 2.0);
        return Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, {x, 0, 1.5}, kPiD);
    });
    const double up = peak(movingMic.rcv[Stems::kDirect], 0.9, 1.9, 2, 100, 112);
    const double down = peak(movingMic.rcv[Stems::kDirect], 2.9, 3.9, 2, 88, 100);
    Check(std::fabs(up / fs0 - 1.064) < 0.008 && std::fabs(down / fs0 - 0.936) < 0.008,
          "approach %.1f Hz, departure %.1f Hz", up, down, "Doppler: a replay camera moving at 22 m/s shifts the pitch as much as a moving car");
    double fc = peak(c.rcv[Stems::kDirect], 1.5, 2.5, 2, 80, 120), fcs = peak(c.src[Stems::kExhaust], 1.5, 2.5, 1, 80, 120);
    Check(std::fabs(fc / fcs - 1) < 0.002, "x %.4f (want 1)", fc / fcs, 1, "Doppler: a chase camera riding with the car hears the emitted pitch");
}

// A cut: the old and new shots read the same history and fade over 15 ms with gains adding to one; no swept pitch (the
// output during the fade is exactly the blend of the two cameras held still).
void WorldCut()
{
    es::Preset P = OneSource();
    es::EngineInput in; in.active = true; in.rpm = 4000; in.throttle = 0.8f;
    es::Vec3 A(-8, 0, 1.4), B(5, -40, 1.5);
    WorldRun a = RenderWorld(P, in, 1.2, [&](double t) { return Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, A, 0); });
    WorldRun b = RenderWorld(P, in, 1.2, [&](double t) { return Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, B, 1.57); });
    WorldRun c = RenderWorld(P, in, 1.2, [&](double t) { return t < 1.0 ? Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, A, 0)
                                                                         : Frame(t, es::ListenerRole::Exterior, {0, 0, 0}, B, 1.57, 1); });
    // From the cut (the control block at or after 1.0 s), within 15 ms the output must be a blend w a + (1 - w) b with w
    // falling 1 -> 0; after it, b exactly.
    const size_t at = 48000 * 2;   // stereo index of t = 1.0
    double after = 0, worstBlend = 0;
    for (size_t k = at + 2 * 2000; k < at + 2 * 6000; ++k) after = std::max(after, (double)std::fabs(c.rcv[Stems::kDirect][k] - b.rcv[Stems::kDirect][k]));
    for (size_t k = at; k < at + 2 * 720; k += 2) {
        double x = c.rcv[Stems::kDirect][k], xa = a.rcv[Stems::kDirect][k], xb = b.rcv[Stems::kDirect][k];
        if (std::fabs(xa - xb) < 1e-4) continue;
        double w = (x - xb) / (xa - xb);
        if (w < -0.02 || w > 1.02) worstBlend = std::max(worstBlend, std::fabs(w - 0.5));
    }
    Check(after < 1e-6 && worstBlend == 0, "after the fade off the new camera by %.2g, blend outside 0..1: %.2g", after, worstBlend,
          "camera cut: a complementary fade of the two shots, then the new one exactly (no swept pitch)");
    Check(c.st.back().cuts == 1 && c.st.back().cycles0 == a.st.back().cycles0, "%.0f cut(s), engine as without (cycles)", c.st.back().cuts, 1,
          "camera cut: counted once, the engine untouched");
}

// The cabin: independent of where the car is in the world and of any exterior camera; mono collapses; turning the head
// swaps the ears; the backseat hears a different front / rear balance; bonnet and bumper hear different source balances.
void CabinReceivers()
{
    es::Preset P = SmallEngine();
    P.gearboxPa = 80; P.gearboxCabinPa = 10; P.valvetrainPa = 1;
    es::EngineInput in; in.active = true; in.rpm = 4000; in.throttle = 0.7f; in.gear = 4; in.speedKph = 60;
    WorldRun a = RenderWorld(P, in, 0.8, [](double t) { return Frame(t, es::ListenerRole::Driver, {0, 0, 0}, {0, 0.38, 1.0}); });
    WorldRun b = RenderWorld(P, in, 0.8, [](double t) {
        es::CameraFrame f = Frame(t, es::ListenerRole::Driver, {500, -300, 12}, {500, -299.62, 13.0});
        return f;
    });
    double diff = 0;
    for (size_t k = 0; k < a.out.size(); ++k) diff = std::max(diff, (double)std::fabs(a.out[k] - b.out[k]));
    Check(diff == 0, "max difference %.2g (want %.0f)", diff, 0, "cabin: the driver's output doesn't depend on where the car is in the world");
    // Mono.
    es::Preset M = P; M.stereoWidth = 0;
    WorldRun m = RenderWorld(M, in, 0.5, [](double t) { return Frame(t, es::ListenerRole::Driver, {0, 0, 0}, {0, 0.38, 1.0}, 0.7); });
    WorldRun mb = RenderWorld(M, in, 0.5, [](double t) { return Frame(t, es::ListenerRole::Backseat, {0, 0, 0}, {-0.9, 0, 1.1}); });
    double lr = 0;
    for (size_t k = 0; k < m.out.size(); k += 2) lr = std::max({lr, (double)std::fabs(m.out[k] - m.out[k + 1]), (double)std::fabs(mb.out[k] - mb.out[k + 1])});
    Check(lr == 0, "max L - R %.2g (want %.0f)", lr, 0, "cabin: stereoWidth 0 collapses the driver and the backseat to mono");
    // Head turned 90 deg left vs right: the ears' level difference swaps sign.
    es::Preset W = P; W.stereoWidth = 1; W.cabinReflections = 0;   // dry: the direct sound carries the cues
    auto ild = [&](double yaw) {
        WorldRun r = RenderWorld(W, in, 0.8, [yaw](double t) { return Frame(t, es::ListenerRole::Driver, {0, 0, 0}, {0, 0.38, 1.0}, yaw); });
        return 10 * std::log10(Pow(r.out, 2 * 9600, 0, 2, 0) / Pow(r.out, 2 * 9600, 0, 2, 1));
    };
    double l = ild(1.5708), r = ild(-1.5708);
    Check(l * r < 0 && std::fabs(l + r) < 0.5 * std::max(std::fabs(l), std::fabs(r)) + 0.3, "L-R %.2f dB facing left, %.2f facing right", l, r,
          "cabin: turning the head swaps the ears' level difference");
    // Move or pitch an already primed receiver, then switch to its fixed mount.
    for (auto role : {es::ListenerRole::Driver, es::ListenerRole::Backseat}) {
        auto run = [&](bool move, bool useMount) {
            return RenderWorld(W, in, 1.2, [&](double t) {
                const bool driver = role == es::ListenerRole::Driver;
                es::Vec3 center = driver ? es::Vec3(0, W.driverY, 1) : es::Vec3(-0.9, 0, 1.1);
                if (!driver && W.backseatMic.size() == 3)
                    center = {W.backseatMic[0], W.backseatMic[1], W.backseatMic[2]};
                auto f = Frame(t, role, {}, center);
                if (move && t >= 0.25 && (t < 0.6 || useMount)) {
                    if (driver) f.mic.p.x += 0.3;
                    else f.mic.q = {0, std::sin(0.25), 0, std::cos(0.25)};
                }
                f.micFromMount = useMount && t >= 0.6;
                return f;
            }, false);
        };
        const auto fixed = run(false, false), moving = run(true, true), explicitReturn = run(true, false);
        auto error = [&](const WorldRun& reference, int firstMs, int lastMs) {
            double peak = 0;
            for (int i = firstMs * 96; i < lastMs * 96; ++i)
                peak = std::max(peak, (double)std::fabs(moving.out[i] - reference.out[i]));
            return peak;
        };
        const double live = error(fixed, 350, 550), restored = error(explicitReturn, 650, 1150);
        Check(live > 1e-6 && restored < 1e-6, "live difference %.3g, mount vs explicit return %.3g", live, restored,
              role == es::ListenerRole::Driver ? "driver: translating the seat moves the ears, fixed mount restores them"
                                               : "backseat: pure pitch changes the mic response, fixed mount restores it");
    }
    // Backseat vs driver, with only the exhaust (rear) or only the intake (front): the backseat hears more of the rear.
    auto ratio = [&](es::ListenerRole role, es::Vec3 at) {
        double pw[2];
        for (int s = 0; s < 2; ++s) {
            Engine e(48000);
            es::Preset Q = P; Q.stereoWidth = 0; Q.gearboxPa = 0; Q.gearboxCabinPa = 0; Q.valvetrainPa = 0; Q.structurePa = 0;
            e.setPreset(Q);
            es::MixTrim t; t.exhaust = s == 0; t.intake = s == 1; t.mech = 0; t.gearbox = 0; e.setMixTrim(t);
            std::vector<float> buf(480);
            double sum = 0;
            for (int b = 0; b < 300; ++b) {
                es::EngineInput q = in; q.speedKph = 0;
                q.camera = Frame(b * 240 / 48000.0, role, {0, 0, 0}, at);
                e.setInput(q);
                e.render(buf.data(), 240);
                if (b > 100) for (float x : buf) sum += (double)x * x;
            }
            pw[s] = sum;
        }
        return 10 * std::log10(pw[0] / pw[1]);
    };
    double drv = ratio(es::ListenerRole::Driver, {0, 0.38, 1.0}), bs = ratio(es::ListenerRole::Backseat, {-0.9, 0, 1.1});
    Check(bs - drv > 0.5, "exhaust / intake %.2f dB in the backseat, %.2f at the driver", bs, drv, "cabin: the backseat hears a different front / rear balance (mono too)");
    // Bonnet vs bumper at zero road speed: different source balance.
    double bon = ratio(es::ListenerRole::Bonnet, {1.6, 0, 1.15}), bum = ratio(es::ListenerRole::Bumper, {2.4, 0, 0.45});
    Check(std::fabs(bon - bum) > 0.5, "exhaust / intake %.2f dB at the bonnet, %.2f at the bumper", bon, bum, "car-mounted cameras: bonnet and bumper hear different balances");
    // cabinEq: a 4 kHz cut on the cabin receiver only, with broadband road noise to carry the test band.
    auto high = [&](bool eq) {
        es::Preset Q = P; Q.roadNoiseDb = 10; Q.windNoiseDb = 10; Q.cabinEq = eq ? std::vector<float>{4000, -20} : std::vector<float>{};
        Engine e(48000);
        e.setPreset(Q);
        std::vector<float> buf(480);
        es::ac::BandPass bp; bp.Set(4000, 1.0f, 48000);
        double sum = 0;
        for (int b = 0; b < 400; ++b) {
            es::EngineInput q = in; q.camera = Frame(b * 240 / 48000.0, es::ListenerRole::Driver, {0, 0, 0}, {0, 0.38, 1.0});
            e.setInput(q); e.render(buf.data(), 240);
            if (b > 200) for (int k = 0; k < 240; ++k) { float y = bp.Run(0.5f * (buf[2 * k] + buf[2 * k + 1])); sum += (double)y * y; }
        }
        return sum;
    };
    double flat = high(false), cut = high(true);
    Check(cut < 0.6 * flat && cut > 0, "4 kHz power %.2g with the cut, %.2g flat", cut, flat, "cabinEq: the cabin receiver trim cuts its band");
}

// A seek drops the engine's history (a pending bang can't play after it) and starts again from the new state: after
// it, the output is the same as an engine that seeked at once with the same input. A camera cut keeps everything.
void SeekLifecycle()
{
    es::Preset P = SmallEngine();
    P.crackleRate = 60; P.crackleGain = 1;
    es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 100;
    es::EngineInput after = in; after.rpm = 3500; after.throttle = 0.3f; after.seekId = 1;
    std::vector<float> buf(480), ya, yb;
    Engine a(48000), b(48000);
    a.setPreset(P); b.setPreset(P);
    for (int k = 0; k < 200; ++k) {   // a: a second of history, then a lift (bangs queued), then the seek
        es::EngineInput q = in; if (k > 190) q.throttle = 0;
        a.setInput(q); a.render(buf.data(), 240);
    }
    b.setInput(in); b.render(buf.data(), 240);
    a.setInput(after); b.setInput(after);
    for (int k = 0; k < 100; ++k) {
        a.render(buf.data(), 240); ya.insert(ya.end(), buf.begin(), buf.end());
        b.render(buf.data(), 240); yb.insert(yb.end(), buf.begin(), buf.end());
    }
    double diff = 0, peak = 0;
    for (size_t k = 2 * 480; k < ya.size(); ++k) { diff = std::max(diff, (double)std::fabs(ya[k] - yb[k])); peak = std::max(peak, (double)std::fabs(ya[k])); }
    Check(diff == 0 && peak > 1e-4 && a.status().seeks == 1, "max difference %.2g after the seek (peak %.2g)", diff, peak,
          "seek: the history is dropped (no old bang plays), the engine starts again from the new state");
    // Pause: the sound fades and the engine stops advancing.
    es::EngineInput p = after; p.paused = true;
    a.setInput(p);
    for (int k = 0; k < 100; ++k) a.render(buf.data(), 240);
    int c0 = a.status().cycles0;
    double lvl = 0;
    for (int k = 0; k < 50; ++k) { a.render(buf.data(), 240); for (float x : buf) lvl = std::max(lvl, (double)std::fabs(x)); }
    Check(lvl == 0 && a.status().cycles0 == c0 && a.status().paused, "peak %.2g, cycles %d -> %d", lvl, c0,
          "pause: silent and frozen");
    (void)c0;
}

// Flat-shift gate: neutral -> first never cuts; an estimated (low-confidence) throttle makes no cut either.
void ShiftGate()
{
    auto lowest = [](int from, int to, float conf, float pedal = 1, bool flat = true) {
        es::Preset P = SmallEngine();
        P.flatShift = flat;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = from; in.speedKph = 80; in.throttleConf = conf;
        std::vector<float> buf(480);
        for (int b = 0; b < 300; ++b) { e.setInput(in); e.render(buf.data(), 240); }
        float before = e.status().imep;
        in.gear = to;
        in.throttle = pedal;
        float low = before;
        for (int b = 0; b < 40; ++b) { e.setInput(in); e.render(buf.data(), 240); low = std::min(low, e.status().imep); }
        return low / before;
    };
    double n1 = lowest(1, 2, 1), up = lowest(3, 4, 1), est = lowest(3, 4, 0.3f);
    Check(n1 > 0.7 && up < 0.3 && est > 0.7, "lowest IMEP share: N->1st %.2f, 2nd->3rd %.2f, estimated %.2f", n1, up,
          "flat-shift gate: only forward changes between driving gears on a credible load cut the ignition");
    const double lifting = lowest(3, 4, 1, 0.4f), manual = lowest(3, 4, 1, 0.4f, false);
    Check(lifting == manual, "minimum IMEP share %.3f vs %.3f", lifting, manual,
          "a driver lifting on the gear edge does not trigger a flat-shift cut");
    std::printf("      estimated throttle: %.2f\n", est);
}

// Signed mean flow: the waves travel at c + u downstream and c - u back; reversing the flow swaps the travel times.
void SignedFlow()
{
    for (int dir = -1; dir <= 1; dir += 2) {
        Network n = Make({"pipe = port1 tail 2.0 40", "open = tail 0 0 0"}, 1, 0.0f, 300.0f);
        const float c = std::sqrt(1.4f * 287.0f * 300.0f);
        // A steady mean flow from the port: a constant wave pushed in (or drawn), until the 3 Hz mean settles.
        for (int k = 0; k < 48000; ++k) {
            n.Arrive();
            n.SetPortOut(0, n.PortIncoming(0) + dir * 2000.0f);
            n.Scatter();
            if (k % 64 == 0) n.SetGas(300, 300, 1, kAtm, 1.4f);
        }
        const Pipe& p = n.Pipes()[0];
        const float u = p.machSigned * p.c;
        const float tf = (p.fwd.base + p.lf.delay) / kFs, tb = (p.bwd.base + p.lb.delay) / kFs;
        const float want = p.len / (c + u) + p.len / (c - u);
        std::printf("      u %+.1f m/s\n", u);
        Check(dir * u > 1 && (dir > 0 ? tf < tb : tf > tb) && std::fabs((tf + tb) / want - 1) < 1e-3,
              "round trip %.6f s (want %.6f)", tf + tb, want, dir > 0 ? "signed mean flow, outflow: downstream faster" : "signed mean flow, inflow: swapped");
    }
}

// The throttle plate two-port: transparent wide open (no reflection between equal pipes), reflecting shut, never
// adding energy; an absorb directive takes its loss per pass above ~300 Hz.
void PlateAndAbsorber()
{
    auto reflect = [](float ra, double& energyOut, double& energyIn) {
        Network n = Make({"pipe = port1 pl 1.0 40", "pipe = pl mouth 1.0 40", "open = mouth 0 0 0", "plate = pl"}, 1, 0.0f, 300.0f);
        std::string err;
        n.SplitIntake();
        n.SetupPlates(true, err);
        n.SetGas(300, 300, 1, kAtm, 1.4f);
        for (Node& nd : n.Nodes()) if (nd.plate) nd.plateRa = ra;
        double back = 0;
        energyIn = energyOut = 0;
        for (int k = 0; k < 4800; ++k) {
            n.Arrive();
            float x = k >= 10 && k < 50 ? 1000.0f * 0.5f * (1.0f - std::cos(2 * 3.14159265f * (k - 10) / 40.0f)) : 0.0f;   // a smooth pulse
            float inc = n.PortIncoming(0);
            if (k > 10 && k < 400) back += (double)inc * inc;
            n.SetPortOut(0, x + 0 * inc);   // the port absorbs what comes back (anechoic)
            n.Scatter();
            energyIn += (double)x * x;
        }
        energyOut = back;
        return std::sqrt(back / energyIn);
    };
    double eo, ei;
    double open = reflect(0, eo, ei);
    double shut = reflect(1e12f, eo, ei);
    double worst = 0;
    for (float ra : {1e3f, 1e5f, 1e6f, 1e7f}) { reflect(ra, eo, ei); worst = std::max(worst, eo / ei); }
    Check(open < 1e-3 && shut > 0.95 && worst <= 1.0 + 1e-6, "reflected %.3g open, %.3f shut, worst energy ratio %.4f", open, shut,
          "throttle plate: transparent open, reflecting shut, passive in between");
    // Absorber: a 2 kHz tone through an absorb = 20 dB pipe loses ~20 dB per pass; 100 Hz little.
    auto through = [](float hz, bool absorb) {
        std::vector<std::string> l = {"pipe = port1 a 0.5 40", "pipe = a b 1.0 40", "pipe = b mouth 0.5 40", "open = mouth 0 0 0"};
        if (absorb) l.push_back("absorb = a b 20");
        Network n = Make(l, 1, 0.0f, 300.0f);
        double s = 0;
        for (int k = 0; k < 24000; ++k) {
            n.Arrive();
            n.SetPortOut(0, std::sin(2 * kPiD * hz * k / kFs));
            n.Scatter();
            if (k > 12000) s += (double)n.Nodes()[n.Pipes()[2].b].q * n.Nodes()[n.Pipes()[2].b].q;
        }
        return s;
    };
    double hi = 10 * std::log10(through(2000, true) / through(2000, false)), lo = 10 * std::log10(through(100, true) / through(100, false));
    Check(hi < -12 && lo > -3, "%.1f dB at 2 kHz, %.1f dB at 100 Hz", hi, lo, "absorb directive (20 dB): high-frequency loss per pass, lows pass");
}

// Each new network directive parses, and each malformed one is refused with the element and the value.
void NewDirectives()
{
    struct Case { std::vector<std::string> lines; bool ok; const char* what; };
    const std::vector<std::string> base = {"pipe = port1 pl 0.2 40", "pipe = pl box 0.3 40", "pipe = box mouth 0.3 50", "open = mouth 1 0 0.5"};
    auto with = [&](std::vector<std::string> extra) { std::vector<std::string> l = base; l.insert(l.end(), extra.begin(), extra.end()); return l; };
    const Case cases[] = {
        {with({"plate = pl"}), true, "plate"},
        {with({"plate = mouth"}), false, "plate on an open end"},
        {with({"absorb = pl box 12"}), true, "absorb"},
        {with({"absorb = pl mouth 12"}), false, "absorb without a pipe between the nodes"},
        {with({"absorb = pl box -3"}), false, "absorb with a negative loss"},
        {with({"steepen = box mouth"}), true, "steepen"},
        {with({"steepen = box"}), false, "steepen with one node"},
        {with({"axis = mouth -1 0 0"}), true, "axis"},
        {with({"axis = box -1 0 0"}), false, "axis on a junction"},
        {with({"axis = mouth 0 0 0"}), false, "axis with a zero direction"},
    };
    int right = 0;
    for (const Case& c : cases) {
        Network n;
        std::string err;
        bool ok = n.Parse(c.lines, 1, err);
        if (ok == c.ok && (ok || err.find("'") != std::string::npos || err.find("plate") != std::string::npos)) ++right;
        else std::printf("      %s: %s (%s)\n", c.what, ok ? "taken" : "refused", err.c_str());
    }
    Check(right == (int)(sizeof(cases) / sizeof(cases[0])), "%.0f of %.0f right", right, (double)(sizeof(cases) / sizeof(cases[0])),
          "network: new directives taken, malformed ones refused naming the element");
    // A plate with nothing behind it (ITB plate at the mouth side) is refused by the engine with its section.
    es::Preset P = SmallEngine();
    P.network.push_back({"network.intake", "plate = compout"});
    Engine e(48000);
    bool refused = !e.setPreset(P);
    Check(refused && e.error().find("[network.intake]") != std::string::npos, "%.0f", refused, 1, "a plate on the wrong side of the throttle is refused, naming the section");
    if (!refused || e.error().empty()) std::printf("      %s\n", e.error().c_str());
}

// The small engine on a Roots blower (supercharger = 1) at its compressor's place: delivery compout, inlet up to the mouth.
es::Preset BlowerEngine()
{
    es::Preset P = SmallEngine();
    for (auto& kv : P.network) if (kv.second == "compressor = compout") kv.second = "blower = compin";
    P.turbo = false; P.als = false; P.supercharger = true; P.boostPressure = 1.6f;
    const float vEng = P.cylinders() * 0.25f * 3.14159265f * P.bore * P.bore * P.stroke * 1e3f;   // litres
    P.superchargerDisplacement = 0.8f * vEng; P.superchargerRatio = 1.2f;
    P.superchargerGearTeeth = 47; P.superchargerGearPa = 0.3f; P.superchargerHousingPa = 1.0f;
    return P;
}

// Holds rpm and throttle; returns the status after `blocks` x 240 samples, the last `keep` samples of the intake and the
// housing stems in the vectors.
es::EngineStatus BlowerHold(Engine& e, float rpm, float thr, int blocks, int keep = 0, std::vector<float>* intake = nullptr,
                            std::vector<float>* house = nullptr)
{
    es::EngineInput in; in.active = true; in.rpm = rpm; in.throttle = thr; in.gear = 4; in.speedKph = 120;
    std::vector<float> buf(480), si(240), sh(240);
    Stems st; st.source[Stems::kIntake] = si.data(); st.source[Stems::kTurbo] = sh.data();
    for (int b = 0; b < blocks; ++b) {
        e.setInput(in); e.render(buf.data(), 240, &st);
        if ((blocks - b) * 240 <= keep) {
            if (intake) intake->insert(intake->end(), si.begin(), si.end());
            if (house) house->insert(house->end(), sh.begin(), sh.end());
        }
    }
    return e.status();
}

double Rms(const std::vector<float>& x)
{
    double s = 0;
    for (float v : x) s += (double)v * v;
    return std::sqrt(s / std::max<size_t>(x.size(), 1));
}

// The Roots blower's boost: from its displacement, no lag; flat with rpm once the overpressure valve holds it, less at low
// rpm where the clearances leak a large share; its drive power reported (taken off the crank).
void BlowerBoost()
{
    const es::Preset P = BlowerEngine();
    double pr[3] = {};
    const float rpms[3] = {1200, 3000, 6000};
    bool built = true;
    float power = 0;
    for (int i = 0; i < 3; ++i) {
        Engine e(48000);
        built = built && e.setPreset(P);
        es::EngineStatus s = BlowerHold(e, rpms[i], 1, 400);
        pr[i] = s.compressorPr;
        if (i == 2) power = s.superchargerPower;
    }
    if (!built) { Engine e(48000); e.setPreset(P); std::printf("      %s\n", e.error().c_str()); }
    std::printf("      delivery ratio %.2f / %.2f / %.2f at 1200 / 3000 / 6000 rpm, drive %.1f kW at 6000\n", pr[0], pr[1], pr[2], power / 1000);
    Check(built && pr[1] > 1.3 && std::fabs(pr[2] / pr[1] - 1) < 0.15, "%.2f at 3000 rpm, %.2f at 6000", pr[1], pr[2],
          "blower: boosts flat out, about flat with rpm");
    Check(pr[0] < pr[1] && pr[0] > 1.0, "%.2f at 1200 rpm (%.2f at 3000)", pr[0], pr[1], "blower: less boost at low rpm (the clearances leak)");
    Check(power > 1000, "%.0f W", power, 0, "blower: its drive power is reported");
    // No lag: the manifold reaches 90% of its flat-out pressure within 0.2 s of the throttle opening.
    Engine e(48000);
    e.setPreset(P);
    BlowerHold(e, 5000, 0, 200);
    const float p0 = e.status().map;
    std::vector<float> map;
    for (int b = 0; b < 400; ++b) map.push_back(BlowerHold(e, 5000, 1, 1).map);
    const float fin = map.back();
    int k = 0;
    while (k < (int)map.size() && map[k] < p0 + 0.9f * (fin - p0)) ++k;
    const double t90 = k * 240.0 / 48000;
    Check(fin > 1.3f * kAtm && t90 < 0.2, "%.3f s to 90%% (manifold %.2f bar)", t90, fin / 1e5, "blower: boost without lag on a throttle step");
    // The bypass valve (the Eaton's): off the throttle it joins the delivery to the inlet, so the blower turns unloaded;
    // flat out it is shut and the boost is as without it.
    es::Preset B = P; B.superchargerBypassMm2 = 700;
    Engine with(48000), without(48000);
    with.setPreset(B); without.setPreset(P);
    const float shutWith = BlowerHold(with, 5000, 0, 300).compressorPr, shutWithout = BlowerHold(without, 5000, 0, 300).compressorPr;
    const float wotWith = BlowerHold(with, 5000, 1, 300).compressorPr, wotWithout = BlowerHold(without, 5000, 1, 300).compressorPr;
    Check(shutWith < 1.0f + 0.5f * (shutWithout - 1.0f) && std::fabs(wotWith / wotWithout - 1) < 0.01, "closed throttle %.2f (%.2f without)",
          shutWith, shutWithout, "blower: the bypass valve unloads it off the throttle, shut flat out");
    std::printf("      flat out %.3f with the bypass, %.3f without\n", wotWith, wotWithout);
}

// The pockets and the timing gears are crank-locked: their tones at rpm x ratio x pockets / 60 and x teeth, at any rpm.
// The casing's pulses grow with the boost; the gears whine on a closed throttle too.
void BlowerWhine()
{
    const es::Preset P = BlowerEngine();
    double worstPocket = 0, worstGear = 0;
    for (float rpm : {4000.0f, 6000.0f}) {
        Engine e(48000);
        e.setPreset(P);
        std::vector<float> in, ho;
        BlowerHold(e, rpm, 1, 300, 12000, &in, &ho);
        const double fp = rpm / 60 * 1.2 * 4, fg = rpm / 60 * 1.2 * 47;
        worstPocket = std::max(worstPocket, std::fabs(Peak(in, 0.85 * fp, 1.15 * fp) / fp - 1));
        worstGear = std::max(worstGear, std::fabs(Peak(ho, 0.9 * fg, 1.1 * fg) / fg - 1));
    }
    Check(worstPocket < 0.01, "%.4f off", worstPocket, 0, "blower: the pockets' tone at rpm x ratio x 4 / 60 (intake), at 4000 and 6000 rpm");
    Check(worstGear < 0.01, "%.4f off", worstGear, 0, "blower: the timing gears' tone at rpm x ratio x 47 / 60 (housing)");
    // A twincharged car on a combined boost map still has a crank-driven timing gear.
    es::Preset twin = SmallEngine();
    twin.turbo = true;
    twin.superchargerGearTeeth = 47; twin.superchargerRatio = 1.5f; twin.superchargerGearPa = 0.3f;
    Engine twinEngine(48000);
    twinEngine.setPreset(twin);
    for (float rpm : {3000.0f, 6000.0f}) {
        std::vector<float> housing;
        BlowerHold(twinEngine, rpm, 1, 300, 12000, nullptr, &housing);
        const double expected = rpm / 60 * 1.5 * 47;
        const double measured = Peak(housing, expected * 0.9, expected * 1.1);
        Check(Rms(housing) > 1e-6 && std::fabs(measured / expected - 1) < 0.01,
              "%.1f Hz (want %.1f)", measured, expected, "map turbo with a blower: timing gears follow crank speed");
    }
    // The gears on a closed throttle.
    es::Preset G = P; G.superchargerHousingPa = 0;
    Engine g(48000);
    g.setPreset(G);
    std::vector<float> on, off;
    BlowerHold(g, 6000, 1, 200, 12000, nullptr, &on);
    BlowerHold(g, 6000, 0, 200, 12000, nullptr, &off);
    Check(Rms(off) > 0.5 * Rms(on) && Rms(on) > 0, "%.2f of the flat-out level", Rms(off) / std::max(Rms(on), 1e-12), 0.5,
          "blower: the timing gears whine on a closed throttle too");
    // The casing: more boost, more pulse.
    double lv[2] = {};
    for (int i = 0; i < 2; ++i) {
        es::Preset C = P; C.superchargerGearPa = 0; C.boostPressure = i ? 1.8f : 1.2f; C.superchargerDisplacement *= 1.5f;
        Engine c(48000);
        c.setPreset(C);
        std::vector<float> h;
        BlowerHold(c, 6000, 1, 300, 12000, nullptr, &h);
        lv[i] = Rms(h);
    }
    Check(lv[1] > 2.0 * lv[0], "%.1f dB louder at 1.8 bar than at 1.2", 20 * std::log10(lv[1] / std::max(lv[0], 1e-12)), 6,
          "blower: the casing's pulses grow with the boost");
}

// The rotors seal the blower node: a pulse on its delivery side reaches the open end >= 20 dB down on the same graph with
// a plain compressor junction; its inlet side's own source goes out unhindered.
void BlowerSeals()
{
    auto run = [](const char* key, bool ahead) {
        Network n = Make({"pipe = port1 j 0.5 40", "pipe = j blk 0.5 40", std::string(key) + " = blk", "pipe = blk mouth 0.5 40",
                          "open = mouth 0 0 0"}, 1, 0.0f, 300);
        n.SplitIntake();
        std::string err;
        n.SetupPlates(false, err);
        if (n.Blower() >= 0) n.Nodes()[n.Blower()].plateRa = 1e12f;
        int j = -1, mouth = -1, blk = -1;
        for (int i = 0; i < (int)n.Nodes().size(); ++i) {
            if (n.Nodes()[i].name == "j") j = i;
            if (n.Nodes()[i].name == "mouth") mouth = i;
            if (n.Nodes()[i].name == "blk") blk = i;
        }
        double e = 0;
        for (int s = 0; s < 4800; ++s) {
            n.Arrive();
            n.SetPortOut(0, 0.0f);
            if (ahead) {
                if (n.Blower() >= 0) n.Nodes()[blk].qSrcAhead = s == 0 ? 1e-3f : 0.0f;
                else n.Nodes()[blk].qSrc = s == 0 ? 1e-3f : 0.0f;
            } else n.Nodes()[j].qSrc = s == 0 ? 1e-3f : 0.0f;
            n.Scatter();
            e += (double)n.Nodes()[mouth].q * n.Nodes()[mouth].q;
        }
        return e;
    };
    const double db = 10 * std::log10(run("blower", false) / run("compressor", false));
    Check(db < -20, "%.1f dB", db, -20, "blower: the rotors seal the delivery from the inlet (a pulse behind it, at the open end)");
    const double dbIn = 10 * std::log10(run("blower", true) / run("compressor", true));
    Check(dbIn > -6, "%.1f dB re a plain junction", dbIn, 0, "blower: its inlet side's source goes out to the open end");
}

// Refused: a blower with a compressor (twincharging), supercharger = 1 without a blower node and the reverse, with turbo = 1;
// a network parsed again forgets its blower.
void BlowerRefuses()
{
    Network n;
    std::string err;
    const bool both = !n.Parse({"pipe = port1 a 0.5 40", "pipe = a b 0.5 40", "pipe = b m 0.5 40", "open = m 0 0 0", "blower = a", "compressor = b"}, 1, err);
    es::Preset noNode = BlowerEngine();
    for (auto& kv : noNode.network) if (kv.second == "blower = compin") kv.second = "compressor = compout";
    es::Preset noFlag = BlowerEngine(); noFlag.supercharger = false;
    es::Preset twin = BlowerEngine(); twin.turbo = true;
    Engine a(48000), b(48000), c(48000);
    const int refused = both + !a.setPreset(noNode) + !b.setPreset(noFlag) + !c.setPreset(twin);
    Check(refused == 4, "%.0f of %.0f refused", refused, 4, "blower: with a compressor, without its node or flag, with a turbo: refused");
    if (refused != 4) std::printf("      %s | %s | %s | %s\n", err.c_str(), a.error().c_str(), b.error().c_str(), c.error().c_str());
    Network r;
    r.Parse({"pipe = port1 a 0.5 40", "pipe = a m 0.5 40", "open = m 0 0 0", "blower = a"}, 1, err);
    const bool first = r.Blower() >= 0 && r.Compressor() == r.Blower();
    r.Parse({"pipe = port1 a 0.5 40", "pipe = a m 0.5 40", "open = m 0 0 0"}, 1, err);
    Check(first && r.Blower() < 0 && r.Compressor() < 0, "%.0f", first, 1, "blower: the compressor node too; a network parsed again forgets it");
}

// Synthetic maps: a small turbo (speed lines 60k-180k rpm).
void AddMaps(es::Preset& P, bool tinyTurbine = false)
{
    P.turboModel = 1; P.turboInertia = 4e-5f; P.turboBlades = 11; P.turboMaxRpm = 220000;
    const float lines[4] = {60000, 100000, 140000, 180000};
    for (int i = 0; i < 4; ++i) {
        float n = lines[i], s = n / 180000;
        for (int j = 0; j < 5; ++j) {
            float flow = (0.02f + 0.05f * j) * s * 1.5f, pr = 1.0f + 1.6f * s * s * (1.0f - 0.15f * j);
            char row[96]; std::snprintf(row, sizeof row, "%.0f %.4f %.3f %.2f", n, flow, pr, 0.72f - 0.03f * std::fabs(j - 2.0f));
            P.network.push_back({"turbo.compressormap", row});
        }
        for (int j = 0; j < 5; ++j) {
            float er = 1.1f + 0.5f * j, flow = (tinyTurbine ? 0.004f : 0.04f) * std::sqrt(er - 1.0f) * (1.0f + 0.1f * s) * 2.2f;
            char row[96]; std::snprintf(row, sizeof row, "%.0f %.3f %.4f %.2f", n, er, flow, 0.70f);
            P.network.push_back({"turbo.turbinemap", row});
        }
    }
}

void TurboShaft()
{
    es::Preset P = SmallEngine();
    P.boostPressure = 1.8f; P.als = false;
    AddMaps(P);
    Engine e(48000);
    bool built = e.setPreset(P);
    es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 120;
    std::vector<float> buf(480);
    float rpm0 = 0, rpm1 = 0, wgMax = 0, prMax = 0;
    bool finite = true;
    for (int b = 0; b < 800; ++b) {   // 4 s flat out
        e.setInput(in); e.render(buf.data(), 240);
        es::EngineStatus s = e.status();
        if (b == 10) rpm0 = s.shaftRpm;
        wgMax = std::max(wgMax, s.wastegate); prMax = std::max(prMax, s.compressorPr);
        finite = finite && std::isfinite(s.shaftRpm) && s.shaftRpm >= 0;
    }
    rpm1 = e.status().shaftRpm;
    std::printf("      shaft %.0f -> %.0f rpm, pressure ratio up to %.2f\n", rpm0, rpm1, prMax);
    Check(built && rpm1 > rpm0 + 10000 && prMax > 1.3f, "%.0f rpm, ratio %.2f", rpm1, prMax,
          "turbo shaft: spools up on its maps at full throttle");
    Check(wgMax > 0.05f && prMax < 1.8f * 1.15f, "wastegate up to %.2f, ratio held at %.2f", wgMax, prMax, "turbo shaft: the wastegate holds the target");
    in.throttle = 0;
    float relief = 0;
    for (int b = 0; b < 600; ++b) {
        e.setInput(in); e.render(buf.data(), 240);
        relief = std::max(relief, 0.0f);
        finite = finite && std::isfinite(e.status().shaftRpm) && e.status().shaftRpm >= 0;
    }
    Check(e.status().shaftRpm < 0.8f * rpm1 && e.status().shaftRpm > 0 && finite, "%.0f rpm after 3 s off throttle (from %.0f)", e.status().shaftRpm, rpm1,
          "turbo shaft: coasts down, energy finite and non-negative");
    // Bypass: the valve vents on a sharp lift with boost.
    {
        Turbo t;
        std::string err;
        es::Preset Q = P;
        bool ok = t.Build(Q, err);
        Turbo::Input ti; ti.dt = 1.0f / 750; ti.mAir = 0.15f; ti.mExh = 0.16f; ti.t3 = 1150; ti.boostTarget = 1.8f * kAtm;
        for (int k = 0; k < 3000; ++k) t.Step(ti);
        ti.lift = true; ti.mAir = 0.01f; ti.mExh = 0.01f; ti.pMan = 0.4f * kAtm;
        t.Step(ti);
        Check(ok && t.ReliefFlow() > 0.01f, "%.3f kg/s through the bypass valve", t.ReliefFlow(), 0, "turbo shaft: the bypass valve vents a lift on boost");
        // Map edges and non-convergence: a turbine far too small for the flow.
        es::Preset R = SmallEngine();
        AddMaps(R, true);
        Turbo u;
        u.Build(R, err);
        Turbo::Input big = ti; big.lift = false; big.mAir = 0.3f; big.mExh = 0.32f;
        for (int k = 0; k < 100; ++k) u.Step(big);
        Check(u.NonConverged() > 0 && std::isfinite(u.ExpansionRatio()) && u.MapEdge() > 0, "%.0f non-converged steps, ratio %.2f", u.NonConverged(),
              u.ExpansionRatio(), "turbo shaft: a flow past the map holds the last solution and is counted");
    }
    // Refused: shaft without maps, or a map that isn't ordered.
    es::Preset bad = SmallEngine(); bad.turboModel = 1; bad.turboInertia = 4e-5f;
    es::Preset bad2 = P;
    bad2.network.push_back({"turbo.compressormap", "180000 0.01 1.5 0.7"});   // a speed line going back... same speed, flow decreasing
    Engine e2(48000), e3(48000);
    bool r1 = !e2.setPreset(bad), r2 = !e3.setPreset(bad2);
    Check(r1 && r2 && e3.error().find("[turbo.compressorMap]") != std::string::npos, "%.0f of 2 refused", (double)(r1 + r2), 2,
          "turbo shaft: incomplete or unordered maps refused, naming the section and row");
    if (!(r1 && r2)) std::printf("      %s | %s\n", e2.error().c_str(), e3.error().c_str());
    // A map-mode preset renders through its established path.
    Engine e4(48000);
    Check(e4.setPreset(SmallEngine()) && e4.status().shaftRpm == 0, "%.0f", 1, 1, "turbo: map mode is the default and unchanged");
}

int NodeNamed(const Network& n, const char* name)
{
    for (size_t i = 0; i < n.Nodes().size(); ++i) if (n.Nodes()[i].name == name) return (int)i;
    return -1;
}

// A smooth 1 Pa pulse meets a plate between two pipes, from either side, read at the plate. Series two-port with
// Z = 1 / Y (incident side I, far side T): r = (ZT + Ra - ZI) / S, t = 2 ZT / S, S = ZI + ZT + Ra. Reflected and
// transmitted energy are both counted (power = p^2 Y): a plate that added energy on either side shows up here.
struct PlatePulseResult { double r, t, rWant, tWant, energy, energyWant; };
PlatePulseResult PlatePulse(float dBehind, float dAhead, float raOverZ, bool fromAhead, float massTime = 0, float hz = 0)
{
    char a[64], b[64], c[64];
    std::snprintf(a, sizeof a, "pipe = port1 pl 1.0 %.0f", dBehind);
    std::snprintf(b, sizeof b, "pipe = pl j 0.5 %.0f", dAhead);
    std::snprintf(c, sizeof c, "pipe = j far 1.5 %.0f", dAhead);
    Network n = Make({a, b, c, "closed = far", "plate = pl"}, 1, 0.0f, 300.0f);
    std::string err;
    n.SplitIntake();
    n.SetupPlates(true, err);
    n.SetGas(300, 300, 1, kAtm, 1.4f);
    const int pl = NodeNamed(n, "pl"), j = NodeNamed(n, "j");
    const Pipe& behind = n.Pipes()[0], & ahead = n.Pipes()[1];
    const double zB = 1.0 / behind.Y(), zA = 1.0 / ahead.Y();
    const double zI = fromAhead ? zA : zB, zT = fromAhead ? zB : zA;
    const double ra = raOverZ * (zI + zT), s = zI + zT + ra;
    n.Nodes()[pl].plateRa = (float)ra;
    n.Nodes()[pl].plateMassFs = (float)((zI + zT) * massTime * 48000);
    double ei = 0, er = 0, et = 0, ri = 0, ti = 0;
    for (int k = 0; k < 440; ++k) {   // the pulse past the plate, before anything comes back from the closed end
        n.Arrive();
        const float x = k >= 10 && k < 90 ? 0.5f * (1.0f - std::cos(2 * 3.14159265f * (k - 10) / 80.0f)) : 0.0f;
        const float wave = hz > 0 ? x * std::cos(2 * 3.14159265f * hz * k / 48000) : x;
        n.SetPortOut(0, fromAhead ? 0.0f : wave);
        n.Nodes()[j].qSrc = fromAhead ? (float)(2.0 * wave / zA) : 0.0f;   // half of it heads for the plate: x Pa
        n.Scatter();
        const double in = fromAhead ? ahead.inA : behind.inB;
        const double re = fromAhead ? ahead.outA : behind.outB;
        const double tr = fromAhead ? behind.outB : ahead.outA;
        ei += in * in; er += re * re; et += tr * tr; ri += in * re; ti += in * tr;
    }
    PlatePulseResult o;
    o.r = ri / ei; o.t = ti / ei;
    o.rWant = (zT + ra - zI) / s; o.tWant = 2 * zT / s;
    o.energy = (er + et * zI / zT) / ei;
    o.energyWant = o.rWant * o.rWant + o.tWant * o.tWant * zI / zT;
    return o;
}

void PlateTwoPort()
{
    struct Cfg { float behind, ahead; bool fromAhead; const char* what; };
    const Cfg cfgs[] = {
        {40, 40, false, "throttle plate two-port: equal pipes, wave from the ports"},
        {40, 40, true, "throttle plate two-port: equal pipes, wave from the open side (reverse)"},
        {40, 60, false, "throttle plate two-port: unequal ports, narrow to wide"},
        {60, 40, false, "throttle plate two-port: unequal ports, wide to narrow"},
        {40, 60, true, "throttle plate two-port: unequal ports, reverse"},
    };
    const float ras[] = {0.0f, 0.1f, 1.0f, 5.0f, 50.0f};   // x (ZI + ZT); 50 is the solver's bound
    for (const Cfg& c : cfgs) {
        double errR = 0, errT = 0, errE = 0, most = 0, atZero = 0;
        for (float ra : ras) {
            PlatePulseResult o = PlatePulse(c.behind, c.ahead, ra, c.fromAhead);
            errR = std::max(errR, std::fabs(o.r - o.rWant));
            errT = std::max(errT, std::fabs(o.t - o.tWant));
            errE = std::max(errE, std::fabs(o.energy - o.energyWant));
            most = std::max(most, o.energy);
            if (ra == 0) atZero = o.energy;
        }
        std::printf("      r off by %.4f, t by %.4f, energy by %.4f; most energy out %.5f, %.5f with no resistance\n", errR, errT, errE, most, atZero);
        Check(errR < 0.02 && errT < 0.02 && errE < 0.03 && most <= 1.001 && std::fabs(atZero - 1) < 0.01, "most energy out %.5f of %.0f in", most, 1, c.what);
    }
    // A narrow opening should change the colour of a pressure burst in either direction.
    for (bool reverse : {false, true}) {
        const auto low = PlatePulse(40, 40, 0.5f, reverse, 0.0001f, 1000);
        const auto high = PlatePulse(40, 40, 0.5f, reverse, 0.0001f, 6000);
        Check(high.t < 0.6 * low.t && low.t > 0.3 && high.energy <= 1.001 && low.energy <= 1.001,
              "in-phase transmission %.3f at 1 kHz, %.3f at 6 kHz", low.t, high.t,
              "part-throttle aperture: high frequencies reflect more strongly, energy stays bounded");
    }
    // The mean flow, either way through the plate, passes it: its drop is the manifold's, not the plate's.
    auto meanFlow = [](float dir, float raOverZ) {
        Network n = Make({"pipe = port1 pl 1.0 40", "pipe = pl mouth 1.0 40", "open = mouth 0 0 0", "plate = pl"}, 1, 10.0f, 300.0f);
        std::string err;
        n.SplitIntake();
        n.SetupPlates(true, err);
        n.SetGas(300, 300, 1, kAtm, 1.4f);
        const int pl = NodeNamed(n, "pl");
        n.Nodes()[pl].plateRa = (float)(raOverZ * 2.0 / n.Pipes()[0].Y());
        double q = 0;
        for (int k = 0; k < 96000; ++k) {
            n.Arrive();
            n.SetPortOut(0, n.PortIncoming(0) + dir * 100.0f);
            n.Scatter();
            if (k >= 72000) q += n.Nodes()[pl].plateQ;
        }
        return q / 24000;
    };
    for (float dir : {1.0f, -1.0f}) {
        double free = meanFlow(dir, 0), resisted = meanFlow(dir, 20);
        Check(dir * free > 0 && std::fabs(resisted / free - 1) < 0.02, "mean flow %.4g with the plate's resistance, %.4g without", resisted, free,
              dir > 0 ? "throttle plate: the mean flow passes it, forward" : "throttle plate: the mean flow passes it, reversed");
    }
}

// Four individual throttle bodies into one box: the open area shared by bore area, passive as a whole, and each plate
// that closes cuts what one cylinder's pulse sends down the other runners.
void PlatesFourRunners()
{
    auto build = [](const float* d) {
        std::vector<std::string> l;
        char s[64];
        for (int i = 1; i <= 4; ++i) {
            std::snprintf(s, sizeof s, "pipe = port%d itb%d 0.14 %.0f", i, i, d[i - 1]); l.push_back(s);
            std::snprintf(s, sizeof s, "pipe = itb%d box 0.2 %.0f", i, d[i - 1]); l.push_back(s);
            std::snprintf(s, sizeof s, "plate = itb%d", i); l.push_back(s);
        }
        l.push_back("volume = box 5");
        l.push_back("pipe = box mouth 0.3 60");
        l.push_back("open = mouth 0 0 0");
        Network n = Make(l, 4, 0.0f, 300.0f);
        std::string err;
        n.SplitIntake();
        if (!n.SetupPlates(true, err)) std::printf("      %s\n", err.c_str());
        n.SetGas(300, 300, 1, kAtm, 1.4f);
        return n;
    };
    const float bores[4] = {40, 45, 50, 55};
    {
        Network n = build(bores);
        double sum = 0, worst = 0, area = 0;
        for (float d : bores) area += d * d;
        for (int i = 0; i < 4; ++i) {
            char name[8]; std::snprintf(name, sizeof name, "itb%d", i + 1);
            double share = n.Nodes()[NodeNamed(n, name)].openShare;
            sum += share;
            worst = std::max(worst, std::fabs(share - bores[i] * bores[i] / area));
        }
        Check(worst < 1e-3 && std::fabs(sum - 1) < 1e-3, "worst share off by %.4f, shares sum to %.4f", worst, sum, "four throttle bodies share the open area by bore area");
    }
    const float equal[4] = {45, 45, 45, 45};
    auto run = [&](float raOverZ, double& returned) {
        Network n = build(equal);
        const float ra = raOverZ / n.Pipes()[0].Y();
        for (int i = 0; i < 4; ++i) {
            char name[8]; std::snprintf(name, sizeof name, "itb%d", i + 1);
            n.Nodes()[NodeNamed(n, name)].plateRa = ra;
        }
        double in = 0, others = 0, back = 0;
        for (int k = 0; k < 9600; ++k) {
            n.Arrive();
            const float x = k >= 10 && k < 90 ? 0.5f * (1.0f - std::cos(2 * 3.14159265f * (k - 10) / 80.0f)) : 0.0f;
            for (int c = 0; c < 4; ++c) {
                const double w = n.PortIncoming(c);
                back += w * w;
                if (c) others += w * w;
                n.SetPortOut(c, c == 0 ? x : 0.0f);   // the ports absorb what comes back
            }
            n.Scatter();
            in += (double)x * x;
        }
        returned = back / in;
        return others / in;
    };
    double most = 0, r, last = 1e30;
    bool falls = true;
    double open = 0, shut = 0;
    for (float ra : {0.0f, 1.0f, 10.0f, 100.0f}) {
        double x = run(ra, r);
        std::printf("      Ra %.0f Z: %.4f of the pulse down the other runners, %.4f back at the ports\n", ra, x, r);
        most = std::max(most, r);
        falls = falls && x < last;
        last = x;
        if (ra == 0) open = x;
        shut = x;
    }
    Check(most <= 1.001, "most energy back at the ports %.4f of %.0f in", most, 1, "four throttle bodies: passive as a whole");
    Check(open > 0.02 && falls && shut < 0.1 * open, "%.4f of the pulse crosses shut, %.4f open", shut, open, "four throttle bodies: closing the plates cuts the crosstalk between runners");
}

// A pipe rigid at both ends at the shipping wall loss: the first four modes and the loss per round trip, measured
// between two successive arrivals of an impulse. The model: a round trip H(f) = F_f F_b e^(-i 2 pi f (D_f + D_b) / fs),
// the pipe's own wall-loss filters and delay lines (ac::WallLoss is minimum phase and delay() takes off only a straight
// line, so the extra damping keeps part of its causal lag: at x10 the first mode sits ~6% under n c / 2L, not ~1%). The
// port sees H / (1 - H); at this loss the modes are broad enough that its peaks sit well under n c / 2L too. So this
// checks that the network plays what its filters say; AcousticsTest bounds the filters' lag against the physics.
void PipeModesShipping()
{
    const float T = 300, L = 1.0f, d = 0.04f;
    for (const float wall : {1.0f, es::Preset().wallLoss}) {   // viscothermal alone (the method's own check), then shipping
    const int capture = wall > 1 ? 4800 : 24000;
    Network n = Make({"pipe = port1 far 1.0 40", "closed = far"}, 1, wall, T);
    const double c = n.Pipes()[0].c;
    const double kk = wall * 4.2e-5 / (0.5 * d) * L;   // alpha L / sqrt(f), as ac::WallLoss
    const Pipe& pipe = n.Pipes()[0];
    auto model = [&](double f) {
        const std::complex<double> z = std::polar(1.0, -2 * kPiD * f / kFs);
        std::complex<double> H = std::polar(1.0, -2 * kPiD * f * (2 * L / c * kFs - pipe.lf.delay - pipe.lb.delay) / kFs);
        for (const auto* w : {&pipe.lf, &pipe.lb})
            for (const auto& sh : w->s) H *= ((double)sh.b0 + (double)sh.b1 * z) / (1.0 + (double)sh.a1 * z);
        return std::abs(H / (1.0 - H));
    };
    std::vector<float> x;
    for (int s = 0; s < capture; ++s) {
        n.Arrive();
        float in = n.PortIncoming(0);
        x.push_back(in);
        n.SetPortOut(0, in + (s == 0 ? 1.0f : 0.0f));
        n.Scatter();
    }
    const int trip = (int)std::lround(2 * L / c * kFs);   // samples per round trip
    // Sealed at both ends the pipe keeps the impulse's mean for ever: cutting that off dead would ripple the spectrum at
    // 1 / capture. The modes are 60 dB down by the taper, which only fades the mean.
    std::vector<float> faded = x;
    for (int k = capture * 3 / 4; k < capture; ++k) faded[k] *= (float)(0.5 + 0.5 * std::cos(kPiD * (k - capture * 3 / 4) / (capture / 4.0)));
    auto band = [&](double f, int centre) {
        std::complex<double> acc = 0;
        for (int k = centre - trip / 2; k < centre + trip / 2; ++k) acc += (double)x[k] * std::polar(1.0, -2 * kPiD * f * k / kFs);
        return std::abs(acc);
    };
    for (int m = 1; m <= 4; ++m) {
        const double f0 = m * c / (2 * L);
        double want = 0.85 * f0, best = -1;
        for (double f = 0.85 * f0; f < 1.15 * f0; f += 0.05) if (model(f) > best) { best = model(f); want = f; }
        const double got = Peak(faded, 0.85 * f0, 1.15 * f0);
        const double lossWant = 2 * kk * std::sqrt(want) * 8.6859;     // dB per round trip
        const double lossGot = 20 * std::log10(band(want, trip) / band(want, 2 * trip));
        std::printf("      wall x%.0f, mode %d: %.1f Hz (want %.1f; no wall: %.1f), %.2f dB per round trip (want %.2f)\n", wall, m, got, want, f0, lossGot, lossWant);
        char what[96];
        std::snprintf(what, sizeof what, "pipe mode %d at wall loss x%.0f: frequency and decay", m, wall);
        Check(std::fabs(got / want - 1) < 0.01 && std::fabs(lossGot - lossWant) < 1.0, "%.1f Hz (want %.1f)", got, want, what);
    }
    }
}

// The longest pipe the parser takes, at the lowest sound speed its delay lines are sized for, with the mean flow at the
// Mach cap: the slow direction needs twice L / c, and must fit its delay line unclamped.
void LongestPipe()
{
    for (float dir : {1.0f, -1.0f}) {
        const float T = 225;
        Network n = Make({"pipe = port1 tail 50 40", "open = tail 0 0 0"}, 1, 0.0f, T);
        for (int k = 0; k < 480000; ++k) {
            n.Arrive();
            n.SetPortOut(0, n.PortIncoming(0) + dir * 100000.0f);
            n.Scatter();
            if (k % 64 == 0) n.SetGas(T, T, 1, kAtm, 1.4f);
        }
        const Pipe& p = n.Pipes()[0];
        const float m = std::min(std::max(p.machSigned, -Network::kMachCap), Network::kMachCap);
        const float u = m * p.c;
        const double wantF = kFs * p.len / (p.c + u), wantB = kFs * p.len / (p.c - u);
        const double gotF = p.fwd.base + p.lf.delay, gotB = p.bwd.base + p.lb.delay;
        const double slow = std::max(gotF, gotB), room = (dir > 0 ? p.bwd.b.size() : p.fwd.b.size()) - 4.0;
        std::printf("      Mach %.3f; delays %.1f / %.1f samples (want %.1f / %.1f), %.0f samples of room, %.0f kB for this pipe\n", p.machSigned, gotF, gotB, wantF, wantB, room,
                    (p.fwd.b.size() + p.bwd.b.size()) * sizeof(float) / 1024.0);
        Check(std::fabs(m) > 0.49f && slow < room && std::fabs(gotF / wantF - 1) < 1e-3 && std::fabs(gotB / wantB - 1) < 1e-3, "slow direction %.1f samples (room %.0f)", slow, room,
              dir > 0 ? "longest legal pipe at the Mach cap fits its delay line, outflow" : "longest legal pipe at the Mach cap fits its delay line, inflow");
    }
}

// The bypass valve's sound: a blip with no boost behind it makes none of what a lift from full boost makes.
void TurboBlipVersusLift()
{
    es::Preset P = SmallEngine();
    P.boostPressure = 1.8f; P.als = false; P.bypassPa = 1;
    AddMaps(P);
    // The energy of the turbo-housing stem after the throttle shuts: `before` seconds at the throttle first.
    auto liftEnergy = [&](es::EngineInput on, double before, float& prAtLift, double& peak50ms) {
        Engine e(48000);
        e.setPreset(P);
        const int blk = 240;
        std::vector<float> buf(2 * blk), s[Stems::kSources], r[Stems::kReceivers];
        Stems st;
        for (int i = 0; i < Stems::kSources; ++i) { s[i].resize(blk); st.source[i] = s[i].data(); }
        for (int i = 0; i < Stems::kReceivers; ++i) { r[i].resize(2 * blk); st.receiver[i] = r[i].data(); }
        double energy = 0, window = 0;
        int inWindow = 0;
        peak50ms = 0;
        const int blocksOn = (int)(before * 48000 / blk), blocksOff = 48000 / blk;
        for (int b = 0; b < blocksOn + blocksOff; ++b) {
            es::EngineInput in = on;
            if (b == blocksOn) prAtLift = e.status().compressorPr;
            if (b >= blocksOn) in.throttle = 0;
            e.setInput(in);
            e.render(buf.data(), blk, &st);
            if (b >= blocksOn) {
                double blockEnergy = 0;
                for (float v : s[Stems::kTurbo]) blockEnergy += (double)v * v;
                energy += blockEnergy;
                window += blockEnergy;
                if (++inWindow == 10) { peak50ms = std::max(peak50ms, window); window = 0; inWindow = 0; }
            }
        }
        return energy;
    };
    es::EngineInput loaded; loaded.active = true; loaded.rpm = 6000; loaded.throttle = 1; loaded.gear = 4; loaded.speedKph = 120;
    es::EngineInput blip; blip.active = true; blip.rpm = 3000; blip.throttle = 1; blip.gear = 1; blip.speedKph = 0;
    float prLift = 0, prBlip = 0;
    double peakLift = 0, peakBlip = 0;
    const double lift = liftEnergy(loaded, 4.0, prLift, peakLift), unloaded = liftEnergy(blip, 0.3, prBlip, peakBlip);
    // A full-throttle blip builds some boost too, so it vents as well: quieter by what the valve's orifice passes at each
    // pressure ratio (compressible flow to atmosphere, delivery temperature rising with the ratio).
    auto orifice = [](double pr) {
        const double r = std::max(1.0 / pr, 0.528);
        return pr * std::sqrt(std::pow(r, 2 / 1.4) - std::pow(r, 2.4 / 1.4)) / std::sqrt(std::pow(pr, 0.2857));
    };
    const double apart = 10 * std::log10(peakLift / std::max(peakBlip, 1e-30)), want = 20 * std::log10(orifice(prLift) / orifice(prBlip));
    std::printf("      pressure ratio at the lift: %.3f from full boost, %.3f on the blip; whole release %.1f dB apart\n", prLift, prBlip, 10 * std::log10(lift / std::max(unloaded, 1e-30)));
    Check(lift > 0 && prLift > prBlip + 0.3f && apart > 3 && std::fabs(apart - want) < 1.5, "loudest 50 ms %.1f dB apart (the valve's orifice: %.1f dB)", apart, want,
          "bypass valve: a stationary blip differs from a lift at full boost, by the flow the valve passes");
}

// afterfireCrack: noise on the bang let go at the outlet. Off it changes nothing; on it adds highs and no lasting noise.
void AfterfireCrack()
{
    auto run = [](float share, float db, float crack, bool bangs) {
        es::Preset P = SmallEngine();
        P.afterfireModel = 1; P.als = true; P.alsCutProb = 0.3f; P.cutBangProb = bangs ? 1.0f : 0.0f;
        if (!bangs) P.alsBangProb = P.alsPopProb = P.overrunPopProb = 0;   // the scheduled ones too
        P.afterfireOutletShare = share; P.afterfireOutletDb = db; P.afterfireCrack = crack; P.afterfireCrackHz = 2000;
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 120;
        std::vector<float> buf(480), out;
        for (int b = 0; b < 800; ++b) {
            if (b == 400) in.throttle = 0;
            e.setInput(in); e.render(buf.data(), 240);
            if (b >= 400) out.insert(out.end(), buf.begin(), buf.end());
        }
        return out;
    };
    auto highs = [](const std::vector<float>& x) {   // energy of the second difference: the top octaves
        double s = 0;
        for (size_t i = 4; i < x.size(); i += 2) { const double d = x[i] - 2.0 * x[i - 2] + x[i - 4]; s += d * d; }
        return s;
    };
    const auto pipe = run(0, 0, 0, true), unused = run(0, -18, 2.5f, true);
    Check(pipe == unused, "same samples: %.0f", pipe == unused, 1, "afterfireCrack does nothing without an outlet share");
    const auto quiet = run(0.98f, -18, 2.5f, false), off = run(0, 0, 0, false);
    Check(quiet == off, "same samples: %.0f", quiet == off, 1, "afterfireCrack is silent when nothing lights off");
    const double plain = highs(run(0.98f, 0, 0, true)), crack = highs(run(0.98f, 0, 2.5f, true));
    Check(crack > 1.5 * plain, "%.2f x the high-frequency energy (want over %.1f)", crack / std::max(plain, 1e-30), 1.5, "afterfireCrack adds highs to a bang");
}

void AfterfireInventory()
{
    es::Preset P = SmallEngine();
    P.afterfireModel = 1; P.als = true; P.alsCutProb = 0.3f;
    Engine e(48000);
    e.setPreset(P);
    es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4; in.speedKph = 120;
    std::vector<float> buf(480);
    bool ok = true;
    for (int b = 0; b < 400; ++b) { e.setInput(in); e.render(buf.data(), 240); }
    in.throttle = 0;   // anti-lag: rich, cut cycles
    unsigned ev0 = e.status().afterfireEvents;
    for (int b = 0; b < 400; ++b) {
        e.setInput(in); e.render(buf.data(), 240);
        es::EngineStatus s = e.status();
        ok = ok && std::isfinite(s.afterfireFuel) && s.afterfireFuel >= 0 && s.afterfireOxygen >= 0;
    }
    unsigned ev1 = e.status().afterfireEvents;
    Check(ok && ev1 > ev0, "%.0f events under anti-lag, inventories finite and >= 0", (double)(ev1 - ev0), 0, "afterfire inventory: anti-lag bangs burn what is there");
    // Sustained fuel cut without anti-lag: the fuel runs out.
    es::Preset Q = SmallEngine(); Q.afterfireModel = 1; Q.als = false; Q.overrunPopProb = 0.5f;
    Engine f(48000);
    f.setPreset(Q);
    in.throttle = 1;
    for (int b = 0; b < 300; ++b) { f.setInput(in); f.render(buf.data(), 240); }
    in.throttle = 0;
    for (int b = 0; b < 1000; ++b) { f.setInput(in); f.render(buf.data(), 240); }
    Check(f.status().afterfireFuel < 1e-7f, "%.3g kg fuel left after 5 s of fuel cut", f.status().afterfireFuel, 0, "afterfire inventory: a sustained fuel cut exhausts the fuel");
    // The Fabia's rich anti-lag gathers several charges before a light-off. Each event may only burn what the pipes
    // can pass: before the per-event cap, its 15-30 kJ events drove the exhaust network to NaN.
    es::Preset R;
    std::string err;
    const std::wstring fabia = (std::filesystem::path("presets") / "skoda_fabia_rs_rally2.ini").wstring();
    if (es::LoadPreset(fabia, R, err)) {
        R.afterfireModel = 1;
        Engine g(48000);
        g.setPreset(R);
        in.rpm = 5500; in.throttle = 1; in.gear = 4; in.speedKph = 100;
        for (int b = 0; b < 200; ++b) { g.setInput(in); g.render(buf.data(), 240); }
        long nonFinite = 0;
        unsigned ev = g.status().afterfireEvents;
        for (int cycle = 0; cycle < 8; ++cycle) {
            in.throttle = 1;
            for (int b = 0; b < 200; ++b) { g.setInput(in); g.render(buf.data(), 240); }
            in.throttle = 0;
            for (int b = 0; b < 200; ++b) {
                g.setInput(in); g.render(buf.data(), 240);
                for (float x : buf) nonFinite += !std::isfinite(x);
            }
        }
        unsigned events = g.status().afterfireEvents;
        Check(nonFinite == 0 && events > ev, "Fabia anti-lag: %.0f events, %.0f non-finite samples",
              (double)(events - ev), (double)nonFinite, "afterfire inventory: a big packet burns a charge per event, not a NaN");
    } else {
        std::printf("      presets\\skoda_fabia_rs_rally2.ini not found (run from the repository root)\n");
    }
}

// Ancillaries: the fan switches with hysteresis on the coolant; off ancillaries are silent; on, they move nothing else.
void Ancillaries()
{
    es::Preset P = SmallEngine();
    P.fanGain = 0.02f; P.fuelPumpGain = 0.005f; P.diffFanGain = 0;
    es::EngineInput in; in.active = true; in.rpm = 1000; in.throttle = 0; in.gear = 1; in.coolantC = 85;
    auto run = [&](const es::Preset& Q, std::vector<float> coolant) {
        Engine e(48000);
        e.setPreset(Q);
        std::vector<float> buf(480), anc(240), exh(240), a, x;
        Stems st; st.source[Stems::kAncillary] = anc.data(); st.source[Stems::kExhaust] = exh.data();
        for (size_t s = 0; s < coolant.size(); ++s)
            for (int b = 0; b < 600; ++b) {
                es::EngineInput q = in; q.coolantC = coolant[s];
                e.setInput(q); e.render(buf.data(), 240, &st);
                if (b >= 400) { a.insert(a.end(), anc.begin(), anc.end()); x.insert(x.end(), exh.begin(), exh.end()); }
            }
        return std::make_pair(a, x);
    };
    // 85 (off), 90 (on), 88 (still on: hysteresis), 86 (off).
    auto on = run(P, {85, 90, 88, 86});
    const size_t seg = on.first.size() / 4;
    double p[4];
    for (int i = 0; i < 4; ++i) p[i] = Pow(on.first, i * seg, (i + 1) * seg);
    std::printf("      ancillary stem power at 85 / 90 / 88 / 86 C: %.2g / %.2g / %.2g / %.2g\n", p[0], p[1], p[2], p[3]);
    Check(p[1] > 4 * p[0] && p[2] > 4 * p[0] && p[3] < 0.5 * p[2], "on / off %.1f, held %.1f", p[1] / p[0], p[2] / p[0],
          "ancillaries: the radiator fan follows the coolant with hysteresis (85 off, 90 on, 88 on, 86 off)");
    es::Preset off = P; off.fanGain = 0; off.fuelPumpGain = 0;
    auto none = run(off, {85, 90, 88, 86});
    double worst = 0;
    for (size_t k = 0; k < none.second.size(); ++k) worst = std::max(worst, (double)std::fabs(none.second[k] - on.second[k]));
    Check(Pow(none.first) == 0 && worst == 0, "exhaust difference %.2g (want %.0f)", worst, 0, "ancillaries: off is silent, on moves nothing else");
}

// Gearbox from the transmitted torque: neutral free-rev, clutch-in roll, loaded pull and in-gear coast are four
// different sounds; the camera changes only how they are heard.
void GearboxTorque()
{
    es::Preset P = SmallEngine();
    P.gearboxPa = 80; P.whineNoise = 0;
    auto power = [&](int gear, float clutch, float thr, float kph, float rpm) {
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = rpm; in.throttle = thr; in.gear = gear; in.clutch = clutch; in.speedKph = kph;
        std::vector<float> buf(480), g(240);
        Stems st; st.source[Stems::kGearbox] = g.data();
        double s = 0;
        for (int b = 0; b < 300; ++b) { e.setInput(in); e.render(buf.data(), 240, &st); if (b > 150) for (float x : g) s += (double)x * x; }
        return 10 * std::log10(s + 1e-30);
    };
    double neutral = power(1, 0, 0.5f, 0, 4000), roll = power(4, 1, 0, 60, 1200), pull = power(4, 0, 1, 80, 5000), coast = power(4, 0, 0, 80, 5000);
    double v[4] = {neutral, roll, pull, coast};
    double minGap = 1e9;
    for (int i = 0; i < 4; ++i) for (int j = i + 1; j < 4; ++j) minGap = std::min(minGap, std::fabs(v[i] - v[j]));
    std::printf("      neutral %.1f, roll %.1f dB\n", neutral, roll);
    Check(minGap > 1.0, "closest pair %.1f dB apart (want > %.0f)", minGap, 1, "gearbox: neutral free-rev, clutch-in roll, loaded pull, coast are distinct");
    std::printf("      pull %.1f dB, coast %.1f dB\n", pull, coast);
}

// The block with and without combustion; crank inertia keeps the mean firing pitch.
void CombustionAndCrank()
{
    auto block = [](float thr) {
        es::Preset P = SmallEngine();
        P.valvetrainPa = 0; P.als = false;
        P.blockAttenuationDb = 83;   // the castings well over the pistons' shake, which does not follow the fuel
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = 5000; in.throttle = thr; in.gear = 4; in.speedKph = 80;
        std::vector<float> buf(480), b(240), all;
        Stems st; st.source[Stems::kBlock] = b.data();
        for (int k = 0; k < 200; ++k) { e.setInput(in); e.render(buf.data(), 240, &st); all.insert(all.end(), b.begin(), b.end()); }
        return all;
    };
    // On overrun (fuel cut) the cylinders only compress and the pistons go on shaking the engine.
    std::vector<float> cut = block(0), fire = block(1);
    const double under = 10 * std::log10(Pow(cut, cut.size() / 2) / Pow(fire, fire.size() / 2));
    Check(under < -8 && under > -60, "%.1f dB under full load (want < %.0f)", under, -8, "the block is much quieter with the fuel cut, not silent");
    // Crank inertia: cycle count at the commanded rpm, and the same output in any render block size.
    es::Preset P = SmallEngine();
    P.crankInertia = 0.08f;
    std::vector<std::vector<float>> outs;
    int cycles[2] = {0, 0};
    for (int blk : {64, 960}) {
        Engine e(48000);
        e.setPreset(P);
        es::EngineInput in; in.active = true; in.rpm = 900; in.throttle = 0.05f; in.gear = 1;
        e.setInput(in);
        std::vector<float> buf(2 * blk), y;
        for (int k = 0; k < 48000 * 4; k += blk) { e.render(buf.data(), blk); y.insert(y.end(), buf.begin(), buf.end()); }
        outs.push_back(y);
        cycles[blk == 960] = e.status().cycles0;
    }
    double diff = 0;
    for (size_t k = 0; k < outs[0].size(); ++k) diff = std::max(diff, (double)std::fabs(outs[0][k] - outs[1][k]));
    const double want = 900.0 / 120.0 * 4;
    Check(std::fabs(cycles[0] - want) <= 1.5 && diff == 0, "%.0f cycles in 4 s (commanded %.0f)", cycles[0], want,
          "crank inertia: the mean firing pitch is the commanded rpm, independent of the render block");
}

// A preset with a bad acoustic element fails before any output, and the error names the section,
// element and value; the realism keys validate.
void RealismPresetErrors()
{
    es::Preset P = SmallEngine();
    P.network.push_back({"network.exhaust", "absorb = turbout tail x"});
    Engine s(48000);
    bool refused = !s.setPreset(P);
    Check(refused && s.error().find("[network.exhaust]") != std::string::npos && s.error().find("absorb") != std::string::npos &&
          s.error().find("'absorb = turbout tail x'") != std::string::npos, "%.0f", refused, 1,
          "a malformed acoustic element is refused naming section, element and value");
    std::printf("      %s\n", s.error().c_str());
    es::Preset Q = SmallEngine();
    Q.bonnetMic = {1.0f, 2.0f};
    std::string err;
    Check(!es::ValidatePreset(Q, err) && err.find("bonnetMic") != std::string::npos, "%.0f", 1, 1, "preset: a mount needs x y z");
    // The new listener-position keys parse as overrides (the tester's --set path).
    es::Preset R;
    const bool ok = es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", R, err,
                                   {"bodyLength=3.9", "bodyWidth=1.7", "bodyHeight=1.3"});
    Check(ok && std::fabs(R.bodyLength - 3.9f) < 1e-6f && std::fabs(R.bodyWidth - 1.7f) < 1e-6f && std::fabs(R.bodyHeight - 1.3f) < 1e-6f,
          "%.0f", ok, 1, "preset: bodyLength / bodyWidth / bodyHeight parse as overrides");
}

void ValveAndThrottleSpecs()
{
    const std::wstring file = L"presets\\lancia_stratos_hf.ini";
    es::Preset p, shared, mixed;
    std::string err;
    bool loaded = es::LoadPreset(file, p, err, {"intakeValveLift=0.0117", "exhaustValveLift=0.01025", "intakeValveCount=1", "exhaustValveCount=1"}) &&
                  es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", shared, err) &&
                  es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", mixed, err, {"exhaustValveCount=1"});
    Check(loaded && p.intakeValveLift == 0.01170f && p.exhaustValveLift == 0.01025f &&
          p.intakeValveCount == 1.0f && p.exhaustValveCount == 1.0f,
          "%.0f", loaded, 1, "intake and exhaust valves take their own lift and count");
    if (loaded) {
        syn::Geometry g, m;
        g.Build(shared);
        m.Build(mixed);
        bool splitCount = g.aInt == m.aInt;
        for (size_t i = 0; i < g.aExh.size(); ++i) splitCount &= g.aExh[i] == 2.0f * m.aExh[i];
        Check(splitCount, "%.0f", splitCount, 1, "one exhaust valve halves only the exhaust flow area");
    }
    bool bad = !es::LoadPreset(file, p, err, {"intakeValveCount=1.5"}) && err.find("intakeValveCount") != std::string::npos;
    Check(bad, "%.0f", bad, 1, "fractional explicit valve count is refused");

    Network net;
    const std::vector<std::string> rows = {"pipe = port1 a 0.12 40", "pipe = port2 b 0.12 40",
                                           "pipe = a airbox 0.14 40", "pipe = b airbox 0.14 40",
                                           "pipe = airbox mouth 0.30 80",
                                           "open = mouth 1 0 0", "plate = a 60", "plate = b"};
    bool built = net.Parse(rows, 2, err);
    if (built) { net.SplitIntake(); built = net.SetupPlates(true, err); }
    if (!built) std::printf("      %s\n", err.c_str());
    const float share = built ? net.Nodes()[net.Plates()[0]].openShare : 0;
    Check(built && std::fabs(share - 9.0f / 13.0f) < 1e-6f, "%.6f", share, 9.0 / 13.0,
          "an explicit throttle bore sets the flow split independently of runner diameter");
}

void OptionalHardwareSpecs()
{
    const std::wstring file = L"presets\\skoda_fabia_rs_rally2.ini";
    es::Preset p, defaults;
    std::string err;
    const bool loaded = es::LoadPreset(file, defaults, err) && es::LoadPreset(file, p, err, {
        "firingOrder=1,3,4,2", "firingIntervals=100,200,150,270", "intakeCloseDeg=45",
        "intakeCamLift=0:0,0.25:1,0.6:2,1:0"});
    Check(loaded && p.firingAngles == std::vector<float>{0, 450, 100, 300}, "%.0f", loaded, 1,
          "firing intervals are converted to physical cylinder angles");
    if (loaded) {
        syn::Geometry base, measured;
        base.Build(defaults); measured.Build(p);
        const float peak = *std::max_element(measured.aInt.begin(), measured.aInt.end());
        Check(measured.ivcDeg == 585.0f && measured.aExh == base.aExh &&
              peak > 0 && peak < 0.5f * *std::max_element(base.aInt.begin(), base.aInt.end()),
              "%.0f degrees", measured.ivcDeg, 585, "the measured intake lift and closing affect only intake");
    }
    es::Preset invalid;
    bool refused = !es::LoadPreset(file, invalid, err, {"firingOrder=1,3,3,2"}) && err.find("firingOrder") != std::string::npos;
    Check(refused, "%.0f", refused, 1, "a duplicate cylinder in firingOrder is refused");

    Network net;
    bool pipe = net.Parse({"pipeSpec = port1 tail - 42", "pipe = port1 tail 0.60 40", "open = tail 1 0 0"}, 1, err);
    Check(pipe && net.Pipes().size() == 1 && net.Pipes()[0].len == 0.60f && std::fabs(net.Pipes()[0].diam - 0.042f) < 1e-6f,
          "%.0f", pipe, 1, "a pipe bore measurement overrides only the bore and keeps the default length");

    es::Preset turbo = SmallEngine();
    bool automatic = !turbo.UseShaftTurbo();
    AddMaps(turbo);
    turbo.turboModel = -1;
    automatic &= turbo.UseShaftTurbo();
    turbo.turboModel = 0;
    automatic &= !turbo.UseShaftTurbo();
    Check(automatic, "%.0f", automatic, 1, "auto turbo uses full maps and respects an explicit spool map");

    auto renderGate = [&](const char* node, double& housing, std::vector<float>& exhaust) {
        es::Preset gate = SmallEngine();
        gate.wastegatePa = 20; gate.wastegateOutlet = node; gate.spoolUpTime = 0.1f;
        Engine e(kFs);
        if (!e.setPreset(gate)) return false;
        es::EngineInput in; in.active = true; in.rpm = 6000; in.throttle = 1; in.gear = 4;
        float out[480], bay[240];
        exhaust.resize(240);
        syn::Stems stems; stems.source[syn::Stems::kTurbo] = bay; stems.source[syn::Stems::kExhaust] = exhaust.data();
        for (int i = 0; i < 300; ++i) { e.setInput(in); e.render(out, 240, &stems); }
        for (float sample : bay) housing += (double)sample * sample;
        return e.status().wastegate > 0.2f;
    };
    double bay = 0, recirc = 0;
    std::vector<float> a, b;
    bool routed = renderGate("", bay, a) && renderGate("turbout", recirc, b) && bay > 0 && recirc == 0 && a != b;
    Check(routed, "%.0f", routed, 1, "routing the active wastegate moves its sound from the bay into the exhaust");
    es::Preset bad = SmallEngine(); bad.wastegateOutlet = "coll";
    Engine badGate(kFs);
    refused = !badGate.setPreset(bad) && badGate.error().find("wastegateOutlet") != std::string::npos;
    Check(refused, "%.0f", refused, 1, "a wastegate outlet upstream of the turbine is refused");
}

// Four of the presets (presets\*.ini, from the repository root as build.ps1 runs the tests): they build, run 1000-7000 rpm at three loads without state clamps or outflow limits, no pipe past Mach 1, no
// non-finite sample, the restrictor's cap over its floor, the engine breathing forward at full load; with the plates
// (Stratos) the full-load IMEP stays within 3% of the acoustically transparent plates (throttleAcoustic = 0).
void DistributedPresets()
{
    namespace fs = std::filesystem;
    int built = 0, count = 0;
    for (const char* name : {"lancia_stratos_hf.ini", "skoda_fabia_rs_rally2.ini", "toyota_gr_yaris_rally2.ini", "ford_escort_rs_cosworth_grpa.ini"}) {
        fs::path file = fs::path("presets") / name;
        if (!fs::exists(file)) { std::printf("      %s not found (run from the repository root)\n", name); continue; }
        ++count;
        auto run = [&](const std::vector<std::string>& ov, double& imepWot, std::string& why) {
            es::Preset P;
            std::string err;
            if (!es::LoadPreset(file.wstring(), P, err, ov)) { why = err; return false; }
            P.als = false;   // anti-lag can push the single zone past 4500 K (NoClamps)
            Engine s(48000);
            if (!s.setPreset(P)) { why = s.error(); return false; }
            std::vector<float> buf(2 * 480);
            long nonFinite = 0;
            float machMax = 0;
            bool floorHit = false, forward = true;
            for (float rpm : {1000.0f, 4000.0f, 7000.0f})
                for (float thr : {0.0f, 0.5f, 1.0f}) {
                    es::EngineInput in; in.rpm = std::min(rpm, P.limiterRpm - 300); in.throttle = thr; in.active = true; in.gear = 4; in.speedKph = 80;
                    s.setInput(in);
                    for (int b = 0; b < 100; ++b) { s.render(buf.data(), 480); for (float x : buf) nonFinite += !std::isfinite(x); }
                    es::EngineStatus st = s.status();
                    machMax = std::max(machMax, st.machMax);
                    floorHit = floorHit || st.restrictorFloor;
                    if (thr == 1.0f) forward = forward && st.intakeFlow > 0;
                    if (thr == 1.0f && rpm == 4000.0f) imepWot = st.imep;
                }
            es::EngineStatus st = s.status();
            bool ok = st.clamps == 0 && st.outflowLimits == 0 && machMax <= 1.0005f && nonFinite == 0 && !floorHit && forward;
            if (!ok) {
                char b[200];
                std::snprintf(b, sizeof b, "clamps %d, outflow limits %d, Mach %.3f, non-finite %ld, floor %d, forward %d", st.clamps,
                              st.outflowLimits, machMax, nonFinite, (int)floorHit, (int)forward);
                why = b;
            }
            return ok;
        };
        double imep = 0, imep0 = 0;
        std::string why;
        bool ok = run({}, imep, why);
        if (ok) ++built;
        else std::printf("      %s: %s\n", name, why.c_str());
        if (std::string(name).find("stratos") != std::string::npos) {
            std::string w2;
            run({"throttleAcoustic=0"}, imep0, w2);
            Check(std::fabs(imep / imep0 - 1) < 0.03, "IMEP at 4000 rpm full load %.3f x with transparent plates", imep / imep0, 1,
                  "Stratos: the throttle plates' acoustic resistance leaves the full-load torque");
        }
    }
    Check(count == 4 && built == 4, "%.0f of %.0f presets clean", built, count,
          "distributed presets: no clamps or outflow limits, Mach <= 1, finite, restrictor over its floor, forward flow");
}

// The plugin's replay recording, read back by the tester's own parsers and rendered: a pass with a camera cut, a seek, a
// short loss of the camera and a pause, starting from cut and seek generations that are not zero.
void ReplayRecording()
{
    namespace fs = std::filesystem;
    const fs::path base = fs::temp_directory_path() / "SynthTest_ReplayRec";
    const std::wstring tracePath = base.wstring() + L"_trace.csv", cameraPath = base.wstring() + L"_camera.csv";
    es::ReplayRecorder rec;
    if (!rec.Start(base.wstring(), "# recorded, a comment\n")) {
        std::printf("FAIL  cannot open the recording\n");
        ++g_fail;
        return;
    }
    float sim = 10;
    for (int i = 0; i <= 392; ++i) {   // 2 s polled about every 5 ms, off the renderer's 5 ms block grid
        const double t = i * 0.0051;
        es::ReplayRecordFrame f;
        f.wall = 5000 + t;
        if (t < 1.1) sim += 0.0051f;   // race clock stops before the replay actually pauses
        f.paused = i == 21 || t >= 1.9; // one poll inside the recorder's 10 ms rate limit
        f.simTime = sim;
        f.rpm = 5000 + 500 * (float)t; f.throttle = 1; f.speedKph = 100; f.gear = 4;
        f.interior = 0;
        f.seek = t < 1.5 ? 3 : 4;
        f.cut = t < 1.0 ? 7 : 8;
        f.cameraType = 7;
        f.branch = "recorded";
        f.placed = t < 0.2 || t >= 0.25;   // the game's poses unreadable for a moment
        f.role = es::ListenerRole::Exterior;
        f.car.p = es::Vec3(27.8 * t - 28, 0, 0);
        f.mic.p = t < 1.0 ? es::Vec3(0, 8, 1.5) : es::Vec3(30, -8, 1.5);
        f.mic.q = es::Quat::Yaw(-1.5708);
        rec.Add(f);
    }
    rec.Stop();
    auto slurp = [](const std::wstring& p) { std::ifstream f{fs::path(p)}; std::stringstream s; s << f.rdbuf(); return s.str(); };
    const std::string traceText = slurp(tracePath), cameraText = slurp(cameraPath);
    fs::remove(tracePath);
    fs::remove(cameraPath);

    const std::vector<es::TraceRow> rows = es::ParseTrace(traceText);
    Check(rows.size() >= 190 && rows.size() <= 205 && rows.front().t == 0 && std::fabs(rows.back().t - 2.0f) < 0.02f && rows.back().gear == 4,
          "%.0f trace rows over %.3f s", (double)rows.size(), rows.empty() ? 0.0 : rows.back().t, "recording: the drive parses, about 100 rows a second, from time 0");
    es::CameraTrack track;
    std::string err;
    const bool parsed = track.Parse(cameraText, err);
    if (!parsed) std::printf("      %s\n", err.c_str());
    Check(parsed && track.Rows().front().cut == 0 && track.Rows().front().seek == 0 && track.Rows().back().cut == 1 && track.Rows().back().seek == 1,
          "last cut %.0f, last seek %.0f (want 1)", parsed ? (double)track.Rows().back().cut : -1.0, parsed ? (double)track.Rows().back().seek : -1.0,
          "recording: the camera parses, generations count from 0");
    Check(parsed && !track.At(0).rollValid, "roll valid %.0f (want %.0f)", parsed && track.At(0).rollValid, 0,
          "recording preserves reconstructed orientation status");
    double gap = 0;
    for (const es::CameraTrackRow& r : track.Rows()) gap = r.audio >= 0.2 && r.audio < 0.25 ? 1 : gap;
    Check(parsed && gap == 0, "%.0f camera rows during the lost camera", gap, 0, "recording: a poll without a pose writes no camera row");

    es::MixTrim mix;
    std::string mixErr;
    const bool good = es::ParseMixTrim("exhaust=1.5,highcut=0.75", mix, mixErr), bad = es::ParseMixTrim("exhaust=x", mix, mixErr) ||
                      es::ParseMixTrim("nonsense=1", mix, mixErr) || es::ParseMixTrim("exhaust=-1", mix, mixErr);
    es::MixTrim parsedMix;
    es::ParseMixTrim("exhaust=1.5,highcut=0.75", parsedMix, mixErr);
    Check(good && !bad && parsedMix.exhaust == 1.5f && parsedMix.highCut == 0.75f && parsedMix.intake == 1, "exhaust %.2f, high cut %.2f", parsedMix.exhaust, parsedMix.highCut,
          "--mix: named levels taken, the rest stay at 1, bad items refused");

    es::Preset P;
    if (!parsed || !es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    Engine synth(48000);
    synth.setPreset(P);
    es::TraceOptions o;
    o.camera = &track;
    es::TraceResult res;
    bool pausedEarly = false, pausedLate = false, shortPause = false;
    const bool ok = es::RenderTrace(synth, rows, o, res, [&](float t, const es::EngineInput& in, const es::EngineStatus&) {
        if (t >= 0.107f && t < 0.1122f && in.paused) shortPause = true;
        if (t > 0.12f && t < 1.9f && in.paused) pausedEarly = true;
        if (t > 1.97f && in.paused) pausedLate = true;
    });
    double e = 0;
    for (float s : res.audio) e += (double)s * s;
    Check(ok && res.nonFinite == 0 && e > 0 && res.events >= 2, "%.0f camera events, energy %.3g", (double)res.events, e,
          "recording: renders through the tester, finite and audible, the cut and seek split the blocks");
    Check(!pausedEarly && pausedLate, "paused late %.0f, paused early %.0f", (double)pausedLate, (double)pausedEarly,
          "recording: explicit pause controls the render while the race clock is stationary");
    Check(shortPause, "short pause %.0f (want %.0f)", shortPause, 1, "recording keeps a pause shorter than the sampling interval");
}

// outsideLowpassFarHz: the outside high cut glides down to the far corner away from the car (the corner the distant
// roadside recordings were fitted at); a chase camera keeps the base corner.
void FarLowpassCut()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\skoda_fabia_rs_rally2.ini", P, err)) {
        std::printf("FAIL  Fabia preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    P.outsideReverbM = 0;
    P.hifi = 0; // measure the configured low-pass corners before the high-fidelity lift
    // Level of the firing fundamental (4200 rpm: 140 Hz) and of the 6 kHz third, dB, heard from x m along the car's axis.
    auto hear = [&](float farHz, double x, double out[2]) {
        es::Preset Q = P;
        Q.outsideLowpassHz = 5000; Q.outsideLowpassFarHz = farHz;
        Engine synth(48000);
        synth.setPreset(Q);
        char head[] = "audio_s,sim_s,role,car_x,car_y,car_z,car_qx,car_qy,car_qz,car_qw,mic_x,mic_y,mic_z,mic_qx,mic_qy,mic_qz,mic_qw,cut_id,seek_id\n";
        std::string text = head;
        for (int i = 0; i <= 30; ++i) {
            char row[200];
            std::snprintf(row, sizeof row, "%.2f,%.2f,exterior,0,0,0,0,0,0,1,%.2f,0,1.5,0,0,0,1,0,0\n", i * 0.1, i * 0.1, x);
            text += row;
        }
        es::CameraTrack track;
        std::string terr;
        track.Parse(text, terr);
        std::vector<es::TraceRow> rows(2);
        for (es::TraceRow& r : rows) { r.rpm = 4200; r.thr = 1; r.gear = 4; r.kph = 0; r.interior = 0; }
        rows[1].t = 3;
        es::TraceOptions o;
        o.camera = &track;
        es::TraceResult res;
        es::RenderTrace(synth, rows, o, res);
        es::ac::BandPass bp[4];
        for (es::ac::BandPass& b : bp) b.Set(140, 4.3f, 48000);
        es::ac::BandPass hi[4];
        for (es::ac::BandPass& b : hi) b.Set(6000, 4.3f, 48000);
        double sb = 0, sh = 0;
        for (size_t k = 0; k + 1 < res.audio.size(); k += 2) {
            float a = res.audio[k], h = a;
            for (es::ac::BandPass& b : bp) a = b.Run(a);
            for (es::ac::BandPass& b : hi) h = b.Run(h);
            if (k > res.audio.size() / 3) { sb += (double)a * a; sh += (double)h * h; }
        }
        out[0] = 10 * std::log10(sb + 1e-30); out[1] = 10 * std::log10(sh + 1e-30);
    };
    double off[2], far[2];
    hear(0, -6, off); hear(3500, -6, far);
    Check(std::fabs(far[0] - off[0]) < 0.2 && std::fabs(far[1] - off[1]) < 0.2, "%+.2f / %+.2f dB (want 0)",
          far[0] - off[0], far[1] - off[1], "far corner: a chase camera 6 m behind keeps the base corner");
    hear(0, -33, off); hear(3500, -33, far);
    Check(far[1] - off[1] < -4 && far[1] - off[1] > -8, "%+.2f dB (want -6)", far[1] - off[1], -6,
          "far corner: 33 m behind the car the 6 kHz third loses the base-to-far difference");
    Check(std::fabs(far[0] - off[0]) < 0.2, "%+.2f dB (want 0)", far[0] - off[0], 0,
          "far corner: the firing fundamental keeps its level 33 m behind the car");
}

// Replay distance loudness: at 60 m outside, ISO-226 loudness does not pump +10 dB of sub-bass (which only belongs in the
// cabin / right next to the car), and outsideDistanceExp + CameraAgc lift distant trackside cameras.
void ReplayDistanceLoudness()
{
    es::Preset P;
    std::string err;
    if (!es::LoadPreset(L"presets\\toyota_gr_yaris_rally2.ini", P, err)) {
        std::printf("FAIL  Yaris preset: %s\n", err.c_str());
        ++g_fail;
        return;
    }
    auto renderAt = [&](const es::Preset& Q, es::ListenerRole role, double distM, float loudnessDb, float agc, float nearer = 1.0f) {
        Engine e(48000);
        e.setPreset(Q);
        e.setVolume(0.9f);
        e.setLoudness(loudnessDb);
        es::MixTrim t; t.road = 0; t.wind = 0; t.cameraAgc = agc;
        e.setMixTrim(t);
        std::vector<float> mono, buf(480);
        for (int b = 0; b < 300; ++b) {
            es::EngineInput in;
            in.active = true; in.rpm = 5500; in.throttle = 1.0f; in.gear = 4; in.speedKph = 100; in.coolantC = 90;
            in.listenerNearer = nearer;
            in.camera = Frame(b * 240 / 48000.0, role, {0, 0, 0}, role == es::ListenerRole::Driver ? es::Vec3(0, 0.38, 1.0) : es::Vec3(0, -distM, 1.6), 1.5708);
            e.setInput(in);
            e.render(buf.data(), 240);
            if (b >= 150) for (int k = 0; k < 240; ++k) mono.push_back(buf[2 * k]);
        }
        return mono;
    };
    const auto extLoudOff = renderAt(P, es::ListenerRole::Exterior, 60.0, 0.0f, 0.0f);
    const auto extLoudOn = renderAt(P, es::ListenerRole::Exterior, 60.0, 95.0f, 0.0f);
    const double bassBoostExt = DbOf(OctavePow(extLoudOn, 63)) - DbOf(OctavePow(extLoudOff, 63));
    Check(std::fabs(bassBoostExt) < 1.0, "60 m exterior 63 Hz boost %+.2f dB (want ~0)", bassBoostExt, 0,
          "loudness outside: no artificial sub-bass boost on a distant 60 m trackside camera");
    const auto cabLoudOff = renderAt(P, es::ListenerRole::Driver, 60.0, 0.0f, 0.0f);
    const auto cabLoudOn = renderAt(P, es::ListenerRole::Driver, 60.0, 95.0f, 0.0f);
    const double bassBoostCab = DbOf(OctavePow(cabLoudOn, 63)) - DbOf(OctavePow(cabLoudOff, 63));
    Check(bassBoostCab > 5.0, "cabin 63 Hz boost %+.2f dB (want > %.0f)", bassBoostCab, 5,
          "loudness in-car: the cabin keeps its ISO-226 low-end compensation");

    es::Preset rawP = P;
    rawP.outsideDistanceExp = 1.0f;
    rawP.outsideFieldDecay = 1.0f;
    const double farOld = 10 * std::log10(std::max(AWeightedPow(renderAt(rawP, es::ListenerRole::Exterior, 80.0, 95.0f, 0.0f, 1.0f)), 1e-30));
    const double farNoAgc = 10 * std::log10(std::max(AWeightedPow(renderAt(P, es::ListenerRole::Exterior, 80.0, 95.0f, 0.0f, P.replayDistanceScale)), 1e-30));
    const double farNew = 10 * std::log10(std::max(AWeightedPow(renderAt(P, es::ListenerRole::Exterior, 80.0, 95.0f, 1.0f, P.replayDistanceScale)), 1e-30));
    Check(farNew - farNoAgc > 5.0 && farNew - farOld > 11.0, "80 m AGC %+.1f dB(A), total over 1/r %+.1f dB(A)", farNew - farNoAgc, farNew - farOld,
          "trackside distance law + camera AGC: lifts distant 80 m views to rally-video presence");
}

struct Test { const char* name; void (*run)(); };
#define TEST(n) {#n, n}
const Test kTests[] = {
    TEST(ControlGlide), TEST(PipeResonance), TEST(JunctionReflection), TEST(JunctionSource), TEST(Helmholtz), TEST(IntakeSides),
    TEST(PressureStep), TEST(ExhaustMean), TEST(ContractionBernoulli), TEST(CoolingJunction),
    TEST(StepTransparent), TEST(ShapePipes), TEST(StepReflection), TEST(StepMeanFlow),
    TEST(LossyJunctionBalance), TEST(HotColdReflection), TEST(MotoredCylinder), TEST(ValvePortConservation),
    TEST(TwoStageCa50), TEST(PortComposition), TEST(SlugMixing), TEST(CrankRippleMeanSpeed),
    TEST(BlockSizeIndependence), TEST(GearboxAndShift), TEST(RevLimiterBand), TEST(LaunchLimiter), TEST(PedalTransients), TEST(RestrictorCap), TEST(ManifoldMassBalance), TEST(GasGlideNoClicks), TEST(NoDeadCylinder), TEST(IdleUnevenness), TEST(BlockRadiationTrim),
    TEST(ChokedThroat), TEST(NoClamps), TEST(RoadLayer), TEST(RoadPath), TEST(TyreSurfaceAndSlip), TEST(InCar), TEST(CabinField), TEST(OutsideStereo), TEST(OutsideBalance), TEST(PolarBalance), TEST(ListenerHeading), TEST(WaveFieldExact), TEST(RadiationPatterns), TEST(TruckBody), TEST(OutdoorFieldDecay), TEST(CoherentSum), TEST(OutsideBalanceFabia), TEST(OutsideBalanceReplay), TEST(IntakeRadiationTrim), TEST(BlockNoDc), TEST(HighFidelity), TEST(EngineLoad), TEST(Voicing), TEST(VoicingRestart), TEST(BrakeGrind), TEST(BrakeWear), TEST(OutsideBrightness), TEST(BrakeSqueal), TEST(TurboRadiationTrim), TEST(TurboOutsideShipping), TEST(RoadWindTrim), TEST(MountAndRoadLevels), TEST(TurboSounds), TEST(JunctionNoiseTrim), TEST(HighCut),
    TEST(Threads), TEST(PeakLimiter), TEST(BadInput), TEST(BadListener), TEST(OpenEndFlow), TEST(EmitterSettles),
    TEST(BlowerBoost), TEST(BlowerWhine), TEST(BlowerSeals), TEST(BlowerRefuses),
    TEST(ParseReuse), TEST(TwinTurbos), TEST(GeometryPreset), TEST(DrawnNetwork), TEST(PipeWallSound), TEST(WaveRecording), TEST(SlowMotion), TEST(VibratingMasses), TEST(LoadEveryPreset), TEST(BadPreset), TEST(AuditBoundaries), TEST(DriveSimReload), TEST(SealedIntake),
    TEST(BurnNeverReturns), TEST(SpatialKeepsEngine), TEST(EngineRefuses),
    TEST(CameraInvariance), TEST(WorldSpreading), TEST(WorldDoppler), TEST(WorldCut), TEST(CabinReceivers), TEST(SeekLifecycle), TEST(TracksideEngineBalance),
    TEST(ShiftGate), TEST(SignedFlow), TEST(PlateAndAbsorber), TEST(NewDirectives), TEST(TurboShaft), TEST(AfterfireInventory), TEST(AfterfireCrack),
    TEST(Ancillaries), TEST(GearboxTorque), TEST(CombustionAndCrank), TEST(RealismPresetErrors), TEST(ValveAndThrottleSpecs),
    TEST(OptionalHardwareSpecs), TEST(DistributedPresets),
    TEST(PlateTwoPort), TEST(PlatesFourRunners), TEST(PipeModesShipping), TEST(LongestPipe), TEST(TurboBlipVersusLift),
    TEST(ReplayRecording), TEST(TyreRatioAfterBraking), TEST(FarLowpassCut), TEST(ReplayDistanceLoudness),
};
#undef TEST
constexpr int kTestCount = (int)(sizeof(kTests) / sizeof(kTests[0]));

// Runs every test as its own process of this exe, as many at once as there are logical processors, and prints their
// output in the table's order. Processes rather than threads: no check shares state or interleaves output with
// another, and a crash fails that test instead of ending the run. Returns the number of tests that failed.
int RunAllParallel(const char* self)
{
#ifdef _WIN32
    _get_pgmptr(const_cast<char**>(&self));   // the full path; argv[0] may not be one cmd can run
    const std::string prefix = std::string("\"\"") + self + "\" --only ";   // cmd /c strips the outermost quotes
    const std::string suffix = std::string(g_full ? " --full" : "") + " 2>&1\"";
#else
    const std::string prefix = std::string("\"") + self + "\" --only ", suffix = std::string(g_full ? " --full" : "") + " 2>&1";
#endif
    std::vector<std::string> output(kTestCount);
    std::vector<int> status(kTestCount, 1);
    std::atomic<int> next{0};
    auto worker = [&] {
        for (int i; (i = next++) < kTestCount;) {
            FILE* p = popen((prefix + kTests[i].name + suffix).c_str(), "r");
            if (!p) { output[i] = std::string("FAIL  could not start ") + kTests[i].name + "\n"; continue; }
            char line[1024];
            while (std::fgets(line, sizeof line, p)) output[i] += line;
            status[i] = pclose(p);
        }
    };
    std::vector<std::thread> pool;
    for (int i = std::min((int)std::max(std::thread::hardware_concurrency(), 1u), kTestCount); i > 0; --i) pool.emplace_back(worker);
    for (auto& t : pool) t.join();
    int failed = 0;
    for (int i = 0; i < kTestCount; ++i) {
        std::fputs(output[i].c_str(), stdout);
        if (status[i]) { std::printf("FAIL  %s (exit status %d)\n", kTests[i].name, status[i]); ++failed; }
    }
    return failed;
}

} // namespace

// SynthTest            all tests, in parallel
// SynthTest --serial   all tests, one after another in this process
// SynthTest --only X   one test
// --full               the stress tests at their full length (build.ps1 -Full)
int main(int argc, char** argv)
{
    const char* only = nullptr;
    bool serial = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--full") g_full = true;
        else if (a == "--serial") serial = true;
        else if (a == "--only" && i + 1 < argc) only = argv[++i];
        else { std::printf("usage: SynthTest [--serial | --only TEST] [--full]\n"); return 2; }
    }
    if (only) {
        for (const Test& t : kTests)
            if (!std::strcmp(t.name, only)) { t.run(); return g_fail ? 1 : 0; }
        std::printf("FAIL  no test named %s\n", only);
        return 2;
    }
    if (!serial) {
        const int failed = RunAllParallel(argv[0]);
        std::printf(failed ? "%d test(s) failed\n" : "all synth checks passed\n", failed);
        return failed ? 1 : 0;
    }
    for (const Test& t : kTests) t.run();
    std::printf(g_fail ? "%d check(s) failed\n" : "all synth checks passed\n", g_fail);
    return g_fail ? 1 : 0;
}
