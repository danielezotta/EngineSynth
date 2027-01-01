// Turbocharger shaft of the engine (turboModel = shaft): one energy balance per control interval on the
// compressor and turbine maps, E = 1/2 J w^2, dE/dt = eta_m P_t - P_c - P_loss (NASA Glenn, "Compressor-turbine
// matching"). The engine's manifold and restrictor code still decide how much air flows; this owns the shaft speed,
// the compressor's pressure ratio, the turbine's expansion ratio, the wastegate and the bypass (blow-off) valve.
//
// Maps (preset sections, one row per line, numbers separated by spaces or commas):
//   [turbo.compressorMap]   corrected shaft rpm, corrected mass flow kg/s, pressure ratio, efficiency
//   [turbo.turbineMap]      corrected shaft rpm, expansion ratio, corrected mass flow kg/s, efficiency
//   [turbo.surgeLine]       corrected mass flow kg/s, pressure ratio   (optional: flutter below it)
// Corrected to 288.15 K and 101325 Pa: N_c = N / sqrt(T / T_ref), mdot_c = mdot sqrt(T / T_ref) / (p / p_ref).
// Rows of one speed line are consecutive, the speed lines in increasing speed, and within a line the lookup coordinate
// (compressor flow, turbine expansion ratio) strictly increasing; efficiencies in (0, 1]. Piecewise linear within and
// between speed lines; outside the map the nearest edge, counted (mapEdge).
#pragma once
#include "../core/Preset.h"

#include <string>
#include <vector>

namespace syn {

struct TurboMap {
    struct Line { float n = 0; std::vector<float> x, y, eff; };
    std::vector<Line> lines;
    float zeroSpeedY = -1;           // >= 0: below the lowest speed line y goes to this at standstill (a compressor's ratio 1)
    // rows: the section's raw lines. what: "[turbo.compressorMap]" or "[turbo.turbineMap]" for the messages.
    bool Parse(const std::vector<std::string>& rows, const char* what, std::string& err);
    // y and efficiency at corrected speed n and lookup coordinate x; edge: set when either was clamped.
    void At(float n, float x, float& y, float& eff, bool& edge) const;
    float MinX(float n) const;
    float MaxX(float n) const;
    float MaxN() const { return lines.empty() ? 0.0f : lines.back().n; }
    bool Empty() const { return lines.empty(); }
};

struct SurgeLine {
    std::vector<float> flow, pr;   // ordered by pressure ratio
    bool Parse(const std::vector<std::string>& rows, std::string& err);
    // Whether a point (corrected flow, pressure ratio) lies left of the line (surge side).
    bool Surging(float flow, float prNow) const;
    bool Empty() const { return flow.empty(); }
};

class Turbo {
public:
    // Parses the maps from the preset (its [turbo.*] rows); false with err naming the section and row when they are
    // incomplete or invalid, or the inertia isn't positive.
    bool Build(const es::Preset& P, std::string& err);

    struct Input {
        float dt = 0;          // s, the control interval
        float mAir = 0;        // kg/s through the compressor (the engine's intake flow)
        float mExh = 0;        // kg/s of exhaust reaching the turbine housing (before the wastegate)
        float t1 = 293, p1 = 101325;   // compressor inlet
        float t3 = 900;        // turbine inlet gas temperature, K
        float p4 = 101325;     // turbine outlet pressure
        float heat = 0;        // J released ahead of the turbine this interval (afterfire), counted once here
        float boostTarget = 0; // Pa absolute the wastegate controller holds; 0 = no control (gate shut)
        bool lift = false;     // the throttle closed sharply on boost: the bypass valve opens
        float pMan = 101325;   // manifold pressure behind the throttle (the bypass valve's reference)
    };
    void Step(const Input& in);
    void Reset();

    float ShaftRpm() const { return rpm_; }
    float PressureRatio() const { return pr_; }        // compressor delivery / inlet
    float ExpansionRatio() const { return er_; }       // turbine inlet / outlet
    float Wastegate() const { return wg_; }            // 0 shut .. 1 open
    float Energy() const { return energy_; }           // J in the shaft
    float ReliefFlow() const { return relief_; }       // kg/s through the bypass valve
    bool Surging() const { return surging_; }
    float WhistleHz(float blades) const { return rpm_ * blades / 60.0f; }
    unsigned MapEdge() const { return edge_; }
    unsigned NonConverged() const { return nonConv_; }
    bool OverSpeed() const { return overSpeed_; }
    float CompressorPower() const { return pc_; }
    float TurbinePower() const { return pt_; }

private:
    TurboMap comp_, turb_;
    SurgeLine surge_;
    float inertia_ = 1e-5f, mechEff_ = 0.95f, maxRpm_ = 250000;
    float energy_ = 0, rpm_ = 0, pr_ = 1, er_ = 1, wg_ = 0, relief_ = 0, pc_ = 0, pt_ = 0;
    float wgI_ = 0;            // the wastegate controller's integral
    float lastEr_ = 1;
    bool surging_ = false, overSpeed_ = false;
    unsigned edge_ = 0, nonConv_ = 0;
};

}
