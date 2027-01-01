// One cylinder of the engine: a 0-D charge (mass, temperature, ideal gas) over the slider-crank volume, Wiebe
// heat release from the spark, Woschni heat transfer to the walls, and compressible flow through the exhaust
// and intake valves, each solved together with the wave in its port pipe (Heywood, ch. 6, 9 and 12).
#pragma once
#include "../core/Preset.h"

#include <algorithm>
#include <vector>

namespace syn {

constexpr float kR = 287.0f, kGamma = 1.32f, kCv = kR / (kGamma - 1.0f), kCp = kCv + kR;
constexpr float kAtm = 101325.0f;

// Volume and effective valve areas over the 720 deg cycle (0 = firing TDC), 0.25 deg steps.
struct Geometry {
    static constexpr int kSteps = 2880;
    std::vector<float> vol, aExh, aInt, dx, d2x;
    float woschni = 0;               // 3.26 bore^-0.2
    float vDisp = 5e-4f, vClear = 5e-5f, pistonArea = 5e-3f, bore = 0.08f, stroke = 0.08f, recipMass = 0.5f;
    float ivcDeg = 0;                // intake valve closing, deg after firing TDC (-360..360 wrapped to 0..720)
    void Build(const es::Preset& P);
    static float At(const std::vector<float>& t, float deg);
};

// A valve's side of its port pipe, filled in by the engine before the step and read back after it.
struct Port {
    float incoming = 0;              // wave arriving at the port, Pa
    float pMean = kAtm, T = 300, c = 340, area = 1e-3f;   // the pressure the pipe's waves are about, gas temperature,
                                                         // sound speed, area
    float rho = 0;                   // the pipe gas's density (its mean pressure is pMean + the waves' DC); 0 = pMean / (R T)
    float gamma = kGamma;            // the pipe gas's ratio of specific heats: its flow through the valve into the cylinder
                                     // (1.4 for the intake's air)
    float vol = 0;                   // the port pipe's volume, m^3: how much gas pushed back into it stays near the valve
                                     // (see GasSlug); 0 = all of it
    float out = 0;                   // wave leaving the port into the pipe
    float mdot = 0;                  // mass flow out of the cylinder into this pipe, kg/s (< 0 = into the cylinder)
};

// The gas a valve has pushed back into its port pipe, as one well-mixed slug next to the valve: what flows
// back into the cylinder comes out of it first, with the composition it went in with (burned gas reverted
// into the intake is re-ingested burned, fresh charge short-circuited into the exhaust comes back fresh); only
// past it does the pipe's own gas follow (fresh air in the intake, burned gas in the exhaust). The slug holds
// at most the pipe's gas mass (cap): beyond that, outflow pushes the mixed slug on downstream.
// With a cap, the rest of the runner (cap - m) is tracked too, well mixed (restFresh): what the cylinder draws
// past the slug comes out of it, and the runner refills at its far end with the pipe's own gas. Mix() exchanges
// composition between the slug and the rest (turbulent dispersion); without it a cylinder that breathes no net
// flow through its port gets back only what it pushed, whatever the pipe beyond holds.
// The slug keeps its temperature as well (the gas pushed out at the cylinder's): what comes back from it brings that
// enthalpy, not the pipe's. Past the slug the runner's gas is at the pipe's temperature.
struct GasSlug {
    float m = 0, fresh = 0;
    float restFresh = 0;             // the rest of the runner's gas: set to the pipe's own composition at the start
    float T = 0;                     // the slug's temperature, K
    void Push(float dm, float f, float cap, float t)
    {
        if (dm <= 0) return;
        float tot = m + dm;
        fresh = (m * fresh + dm * f) / tot;
        T = (m * T + dm * t) / tot;
        m = cap > 0 ? std::min(tot, cap) : tot;
    }
    // dm (kg) back into the cylinder; returns its fresh mass. cap 0: past the slug the pipe's own gas. mT: if given,
    // the mass x temperature it brings (kg K), the slug's part at its own temperature, the rest at pipeT.
    float Pull(float dm, float pipeFresh, float cap = 0, float pipeT = 0, float* mT = nullptr)
    {
        if (dm <= 0) { if (mT) *mT = 0; return 0; }
        float a = std::min(dm, m);
        m -= a;
        float b = dm - a;   // past the slug
        if (mT) *mT = a * T + b * pipeT;
        if (cap <= 0) return a * fresh + b * pipeFresh;
        float rest0 = std::max(cap - m - a, 0.0f);   // the rest before this pull
        float got = a * fresh + std::min(b, rest0) * restFresh + std::max(b - rest0, 0.0f) * pipeFresh;
        float rest = std::max(rest0 - b, 0.0f), restNew = cap - m;   // dm of pipe gas comes in at the far end
        if (restNew > 0) restFresh = std::min(std::max((rest * restFresh + (restNew - rest) * pipeFresh) / restNew, 0.0f), 1.0f);
        return got;
    }
    // Moves the slug's and the rest's compositions a share k (0..1) of the way to their common mean; the slug's
    // temperature the same way towards the rest's, taken as the pipe's (pipeT).
    void Mix(float k, float cap, float pipeT)
    {
        float r = cap - m;
        if (k <= 0 || m <= 0 || r <= 0) return;
        float df = (fresh - restFresh) * k;
        fresh -= df * r / (m + r);
        restFresh += df * m / (m + r);
        T -= (T - pipeT) * k * r / (m + r);
    }
};

// Share of the charge burned sinceSpark degrees after the spark, from the preset's (one- or two-stage) Wiebe
// function over a main burn of burnDeg; and where that share crosses one half (CA50 after the spark).
float BurnFraction(const es::Preset& P, float sinceSpark, float burnDeg);
float BurnHalfDeg(const es::Preset& P, float burnDeg);

struct Cylinder {
    float m = 1e-4f, T = 330, p = kAtm, V = 1e-4f;
    float fresh = 1;                 // share of the charge that is fresh air
    float heat = 0, xb = 0, spark = -28, burn = 55, fuel = 1;
    float knock = 0;                 // Livengood-Wu integral of the end gas over this cycle (>= 1: it autoignites)
    bool knocked = false;            // this cycle knocked before 90% of the charge had burned
    float lnPu = 11.526f;            // ln pu
    float octane = -1, octaneDelay = 0;   // the fuel's share of the ignition delay, s, and the octane it is for
    float pu = kAtm, Tu = 330;       // unburned end gas at the spark: compressed isentropically from there on
    float retard = 0;                // knock controller's spark retard for this cylinder, deg
    bool fire = true, started = false;
    float pr = kAtm, Vr = 1e-4f, Tr = 330;   // state at intake valve closing (Woschni's motored reference)
    float mIvc = 0, residual = 0;    // charge mass at intake valve closing and its burned share (residual gas)
    float heatLoss = 0;              // wall heat over the current cycle, J
    float work = 0, pk = 0, imep = 0, pmax = 0, qLoss = 0;
    int cycles = 0;
    float thPrev = 0;
    float torque = 0;                // crank torque (gas + piston inertia), N m
    float released = 0;              // heat the burn released into the gas this step, J (0 on motored and cut cycles)
    int cutKind = 0;                 // this cycle: 0 fired, 1 fuel cut (overrun), 2 ignition cut (charge pumped through)
    GasSlug slugExh{0, 0, 0}, slugInt{0, 1, 1};   // gas pushed back into the exhaust / intake port, with its composition
    float dropExh = 0, dropInt = 0;  // last pressure drop across each valve (the valve solver's first guess)
    // Safety clamps on the state (mass floor, temperature range) are not conservative: count each one and what
    // it added, so a run can show they never fire (or by how much they bend the budget).
    int clamps = 0;
    double clampMass = 0, clampEnergy = 0;   // kg and J added by the clamps (signed), since the start
    int outflowLimits = 0;           // steps where the valves would have emptied more than kMaxOutflow of the charge

    // Advances one sample at crank angle th (deg after this cylinder's firing TDC). Returns true when a new
    // cycle starts (gas exchange TDC passed), so the caller can set fire, spark, burn and fuel for it.
    bool Step(const Geometry& g, const es::Preset& P, float th, float rpm, float dt, Port& exh, Port& in);
};

// Compressible valve flow against a pipe (see Cylinder.cpp). Exposed for the tests.
// drop (optional): the last pressure drop across this valve, Pa, as a first guess; updated with this one.
float ValvePort(float area, float pc, float tc, const Port& pipe, float& mdot, float* drop = nullptr);
// The wave leaving the port into the pipe when mass flow mdot (kg/s, + = into the pipe) enters it: the pipe
// carries exactly the volume flow mdot / rho.
float PortWave(const Port& pipe, float mdot);
// At most this share of the charge leaves through the valves in one step (the explicit flow step stays positive).
constexpr float kMaxOutflow = 0.5f;

}
