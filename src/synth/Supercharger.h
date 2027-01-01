// Roots supercharger of the engine (supercharger = 1): a positive-displacement blower driven off the crank. No shaft
// of its own and no lag: it turns at superchargerRatio x the crank and moves superchargerDisplacement litres of air per
// revolution, less what leaks back through its clearances (superchargerLeakMm2, an orifice from the delivery to the
// inlet, so the boost sags at low rpm where the leak is a large share of the flow). The delivery pressure is where what
// it moves balances what the engine draws past the throttle and what the overpressure valve vents above boostPressure,
// followed over kLagS (the charge pipe filling). Its drive power is the isochoric work of a Roots blower, displacement
// rate x pressure rise, over superchargerMechEff: taken off the crank. A bypass valve (superchargerBypassMm2, the Eaton's)
// joins the delivery to the inlet as the throttle closes, so off the throttle the blower turns unloaded.
//
// The sound (Engine.cpp, render loop) comes from the same pockets: each time a lobe opens its pocket of inlet air to the
// delivery, gas at the delivery pressure flows back to compress it (the Roots's isochoric compression), so the
// delivery sees one backflow pulse per pocket, 2 x superchargerLobes per blower revolution, its volume Vpocket dp /
// (gamma p). The blower sits in the intake network as a blower node (Network.h): a two-port that passes the mean flow
// and next to no sound (the rotors seal it), with those pulses on its delivery side and the pockets' intake ripple on
// its inlet side. The casing and the rotor timing gears radiate in the engine bay through the turbo housing's path.
#pragma once
#include "../core/Preset.h"

#include <string>

namespace syn {

class Supercharger {
public:
    static constexpr float kLagS = 0.02f;           // the charge pipe's filling, s
    static constexpr float kReliefSpanPa = 15000;   // the overpressure valve opens fully this far over its setting
    static constexpr float kReliefArea = 15e-4f;    // m^2, fully open

    // From the preset's supercharger keys; false with err when one is out of its domain.
    bool Build(const es::Preset& P, std::string& err);
    void Reset();

    struct Input {
        float dt = 0;         // s, the control interval
        float rpm = 0;        // crank
        float open = 1;       // throttle opening share (0 shut .. 1 wide open), the map's
        float mThr = 0;       // kg/s through the throttle over the last block
        float kDraw = 0;      // kg/s per Pa: what the engine draws wide open per pascal of delivery (its pumping)
        float t1 = 293, p1 = 101325;   // inlet
        float rt = 287.0f * 320.0f;   // R T of the charge
    };
    void Step(const Input& in);

    float Delivery() const { return p2_; }                     // Pa absolute
    float PressureRatio() const { return p2_ / p1_; }
    float BlowerRpm() const { return rpmB_; }
    float Power() const { return power_; }                     // W taken off the crank
    float Relief() const { return relief_; }                   // kg/s through the overpressure valve
    float Leak() const { return leak_; }                       // kg/s back through the clearances
    float Bypass() const { return bypass_; }                   // kg/s back through the bypass valve
    float Delivered() const { return mDel_; }                  // kg/s net into the charge pipe
    float VolumeRate() const { return qVol_; }                 // m^3/s displaced (inlet volume)
    float Ratio() const { return ratio_; }
    int Pockets() const { return pockets_; }                   // pockets opened to the delivery per blower revolution
    float PocketLitres() const { return vd_ * 1e3f / pockets_; }

private:
    float ratio_ = 1, vd_ = 2e-3f, volEff_ = 0.95f, leakA_ = 1e-4f, bypassA_ = 0, mechEff_ = 0.9f, pSet_ = 2e5f;
    int pockets_ = 4;
    float p1_ = 101325, p2_ = 101325, rpmB_ = 0, power_ = 0, relief_ = 0, leak_ = 0, bypass_ = 0, mDel_ = 0, qVol_ = 0;
    bool primed_ = false;
};

}
