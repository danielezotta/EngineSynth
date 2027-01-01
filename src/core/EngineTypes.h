// What goes into the engine (telemetry, camera, level trims) and what it reports back.
#pragma once
#include "Camera.h"
#include "Preset.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace es {

// RBR/NGP gear convention: 0 = reverse, 1 = neutral, 2.. = 1st..
struct EngineInput {
    float rpm = 0;
    float throttle = 0;   // 0..1 pedal
    float clutch = 0;     // 0..1, 1 = pedal fully pressed
    float speedKph = 0;
    int   gear = 1;
    bool  active = true;  // false fades the sound out (menus, pause, no telemetry)
    float handbrake = 0;  // 0..1
    float coolantC = 85;  // engine coolant temperature, drives the radiator fan
    float brake = 0;      // foot brake pedal 0..1 (the brakes' sound)
    float brakeConf = 1;  // 1 = the driver's pedal (live, or a replay's recorded one), < 1 = inferred from the motion
    float discC[2] = {-1000, -1000};   // front / rear brake disc temperature (C) from telemetry; < -100 = not known
    float raceTime = -1;  // s on the stage's clock (live: the race time, replay: the replay clock), for the brakes' wear; < 0 = not known
    int   surface = -1;   // the tyres outside: 0 tarmac, 1 gravel, < 0 = the preset's roadSurface
    // Outside listener: where it stands relative to the car, metres from the driver's
    // head (x forward, y left), z above the ground, facing yaw (deg, 0 = the car's forward direction). Send it
    // every update while it moves. Unset = the preset's chase camera.
    bool  listenerSet = false;
    float listenerX = 0, listenerY = 0, listenerZ = 1.5f, listenerYawDeg = 0;
    bool  listenerJump = false;   // a camera cut: go to the new place at once instead of gliding (kept until rendered)
    // The outside listener's direct sound as loud as if each path past 5 m were this fraction as long
    // (0.1..1); paths up to 5 m (chase, bumper, bonnet cameras) and the travel times, so the Doppler, stay true.
    // Replays' trackside cameras sit 30-100 m off: 0.15 hears a car 40 m away as from 10 m.
    float listenerNearer = 1;
    // The camera in world space (src/core/Camera.h). Valid: the receiver is the frame's role at its pose
    // (driver's ears, a mic on the car, or an exterior receiver hearing every source over its true flight time); the
    // listener* fields and the interior mix are then not used for the role it names (Unknown blends by the mix).
    CameraFrame camera;
    // Lifecycle. A change of seekId is a replay seek: the engine's history (pressure waves, combustion events, gear
    // edges, tails, pose history) is dropped and it starts again from the new state, fading in. A camera cut is not a
    // seek and keeps everything. paused: fade to silence and freeze the sources (a paused replay).
    uint32_t seekId = 0;
    bool paused = false;
    int source = 0;               // 0 live telemetry, 1 replay (RBR's memory); for the status line
    // Confidence (0..1) that throttle, clutch and handbrake are the driver's real inputs (1 = recorded or live,
    // < 0.5 = estimated): one-shot events inferred from a low-confidence load (flat-shift cuts, lift-off crackle) are
    // not triggered.
    float throttleConf = 1, clutchConf = 1, handbrakeConf = 1;
    // When rpm and throttle were read, s on the caller's monotonic clock (the camera frames' captureTime clock).
    // Given, the engine measures the readings' cadence and glides to each new one over the gap to the next, instead of
    // stepping at its next render block (a 174 Hz reader against 200 Hz blocks steps unevenly); a replay's recorded
    // pedal, which moves only every ~17 ms, glides over its own step. < 0: taken as they come, at the block (the tester).
    double captureTime = -1;
};

// A camera frame with anything non-finite in it is dropped whole (the last good one stays).
inline bool FrameFinite(const CameraFrame& f)
{
    return f.car.p.Finite() && f.car.q.Finite() && f.mic.p.Finite() && f.mic.q.Finite() && std::isfinite(f.audioTime) &&
           std::isfinite(f.captureTime) && std::isfinite(f.simTime) && std::isfinite(f.groundZ) &&
           std::fabs(f.car.q.Norm() - 1.0) < 1e-2 && std::fabs(f.mic.q.Norm() - 1.0) < 1e-2;
}

// What the engine takes from setInput: a non-finite reading (a corrupt telemetry packet, a bad camera read) would
// poison the smoothed rpm, the pipes, the paths' delays and the output filters for good, so it keeps the last good
// value, and the rest is held to its range. The listener's place is taken whole or not at all.
inline void SanitizeInput(EngineInput& in, const EngineInput& last)
{
    auto keep = [](float& v, float good, float lo, float hi) { v = std::isfinite(v) ? std::min(std::max(v, lo), hi) : good; };
    keep(in.rpm, last.rpm, 0.0f, 30000.0f);
    keep(in.throttle, last.throttle, 0.0f, 1.0f);
    keep(in.speedKph, last.speedKph, 0.0f, 1000.0f);
    keep(in.clutch, last.clutch, 0.0f, 1.0f);
    keep(in.handbrake, last.handbrake, 0.0f, 1.0f);
    keep(in.coolantC, last.coolantC, -50.0f, 200.0f);
    keep(in.brake, last.brake, 0.0f, 1.0f);
    keep(in.brakeConf, last.brakeConf, 0.0f, 1.0f);
    for (int a = 0; a < 2; ++a) keep(in.discC[a], -1000.0f, -1000.0f, 1500.0f);
    keep(in.raceTime, -1.0f, -1.0f, 1e6f);
    if (!std::isfinite(in.listenerX) || !std::isfinite(in.listenerY) || !std::isfinite(in.listenerZ) || !std::isfinite(in.listenerYawDeg)) {
        in.listenerSet = last.listenerSet;
        in.listenerX = last.listenerX; in.listenerY = last.listenerY; in.listenerZ = last.listenerZ;
        in.listenerYawDeg = last.listenerYawDeg;
    }
    keep(in.listenerX, last.listenerX, -1e4f, 1e4f);
    keep(in.listenerY, last.listenerY, -1e4f, 1e4f);
    keep(in.listenerZ, last.listenerZ, -1e4f, 1e4f);
    keep(in.listenerNearer, last.listenerNearer, 0.1f, 1.0f);
    keep(in.throttleConf, last.throttleConf, 0.0f, 1.0f);
    keep(in.clutchConf, last.clutchConf, 0.0f, 1.0f);
    keep(in.handbrakeConf, last.handbrakeConf, 0.0f, 1.0f);
    if (!std::isfinite(in.captureTime)) in.captureTime = -1;
    if (in.camera.valid && !FrameFinite(in.camera)) in.camera = last.camera;
    if (in.camera.valid) { in.camera.car.q = in.camera.car.q.Normalized(); in.camera.mic.q = in.camera.mic.q.Normalized(); }
}

// A level setting from the UI: a non-finite one keeps the last.
inline void StoreFinite(std::atomic<float>& dst, float v) { if (std::isfinite(v)) dst.store(v); }

struct EngineMotion {
    struct Cylinder {
        float sparkDeg = 0, burnDeg = 0;
        bool fires = false;
    };
    std::array<Cylinder, 16> cylinders{};   // the preset loader allows up to 16 cylinders
    float crankDeg = 0, speedKph = 0, gearTurns = 0;
    float fanBladePhase = 0, diffFanBladePhase = 0, pumpPhase = 0;
    float fanSpeed = 0, diffFanSpeed = 0, pumpRun = 0;
    float brake = 0;
    unsigned exhaustPops = 0;
    bool bypass = false, surge = false;
};

struct EngineStatus {
    float rpm = 0, throttle = 0, boost = 0, level = 0;
    float load = 0;             // the charge as a share of full throttle's at this rpm (a diesel: the fuel)
    float imep = 0, pmax = 0, map = 0;   // physical excitation: mean indicated pressure, peak cylinder pressure, manifold pressure (Pa)
    float machRunner = 0, machOut = 0, machTail = 0;   // mean exhaust flow: fastest runner, collector outlet, tailpipe
    float pExh = 0, cExh = 0;   // exhaust manifold mean pressure (Pa), sound speed of the runner gas (m/s)
    float tExit = 0;            // mass-weighted temperature of the gas leaving the cylinders (K)
    float imep0 = 0;            // first cylinder's last cycle (Pa), with its cycle count: cycle-to-cycle scatter
    float ve = 0, residual = 0; // fresh air trapped per cycle / (manifold density x swept volume); burned share of the charge
    float residualMax = 0;      // the highest burned share of any one cylinder's charge (1 = it gets no fresh air)
    float spark = 0, knockRetard = 0;   // mean spark advance (deg before TDC) and its knock retard
    float machMax = 0;          // highest mean-flow Mach in any pipe, unclamped (the waveguide model holds well under 0.5)
    int   clamps = 0, outflowLimits = 0;   // cylinder state clamps and valve outflow limits since the preset was built
    float clampMass = 0, clampEnergy = 0;  // kg and J the clamps added to the cylinders (0 when they never fired)
    bool  restrictorFloor = false;         // the restrictor's boost cap is under the numerical floor (the cap is not met)
    float intakeFlow = 0;                  // net mass flow from the intake into the cylinders, kg/s, ~0.5 s mean
                                           // (< 0 would be the engine breathing backwards, exhaust -> intake: the manifold's mass
                                           // balance keeps it >= 0 in steady state)
    int   cycles0 = 0;
    int   gear = 1;
    bool  als = false, limiter = false;
    // Camera and lifecycle (for the plugin's status line and log).
    int   role = 0;                // ListenerRole the output is playing (0 unknown: the interior mix)
    float listenerDistance = -1;   // m from the car's origin to the exterior receiver, -1 = none
    unsigned cuts = 0, seeks = 0;  // camera cuts and replay seeks taken
    bool  paused = false;
    bool  outOfRange = false;      // the exterior receiver is past 400 m: silent
    // Turbocharger shaft model (turboModel = shaft).
    float shaftRpm = 0, compressorPr = 1, turbinePr = 1, wastegate = 0;
    unsigned mapEdge = 0, turboNonConverged = 0;
    // Roots supercharger: shaftRpm and compressorPr above are the blower's; its drive power (W, off the crank).
    float superchargerPower = 0;
    // Afterfire inventory (afterfire = inventory): unburned fuel waiting in the exhaust (kg), events and the
    // last one's released heat (J) and cause.
    float afterfireFuel = 0, afterfireOxygen = 0, afterfireLastJ = 0;
    unsigned afterfireEvents = 0;
    const char* afterfireCause = "";
    // Output limiter over the last render call: its lowest gain (1 = never touched) and the share of the
    // samples it held more than 0.5 dB down. A limiter that works all the time squashes the bangs and every pull.
    float limiterMinGain = 1, limiterShare = 0;
    // Brakes: the front axle's wear (0 fresh .. 1 worn in) and disc temperature (C), modelled or from telemetry.
    float brakeWear = 0, brakeDiscC = 0;
    EngineMotion motion;
};

// Live level trims on top of the preset, 1 = as the preset. Applied without rebuilding the synth.
struct MixTrim {
    float exhaust = 1, intake = 1, turbo = 1, mech = 1, gearbox = 1, ancillary = 1;
    float road = 1, wind = 1;   // the rolling / wind noise layer (road also flies the outdoor field)
    float brakes = 1;           // the brakes (grind, squeal, groan, caliper, handbrake lever)
    float highCut = 1;   // scales the preset's outsideLowpassHz (0.5 = an octave lower)
    float bright = 1;    // scales the exhaust's outside-only highs (outsideExhaustBrightDb / Rasp); 0 = none, 2 = twice
    float junctionNoise = -1;   // replaces the preset's junctionNoise while tuning by ear; < 0 = the preset's
    // 0 = as the presets were fitted (to camera and phone recordings), 1 = high fidelity: the outside high cut
    // 2.5 x higher, the cabin without its recording-chain trim (cabinEq cuts from 4 kHz up), and the exhaust's pulses
    // carry their own highs (flow roughness that follows each pulse). Between 0 and 1 blends. Negative uses the preset.
    float hifi = -1;
    // trackside / placed exterior broadcast camera AGC (0 = linear physical levels, 1 = camera AGC active past chase distance).
    float cameraAgc = 0;
    // How hard the engine pulls, as a share of what the throttle asks for: 1 = all of it, 0 = it only turns itself over
    // at these revs, with the charge of a closed throttle (a diesel: its idle fuel). The throttle's own events (fuel cut, lift-off) stay.
    float load = 1;
};

inline MixTrim ApplyPresetSourceGains(const Preset& p, MixTrim trim)
{
    trim.exhaust *= p.sourceExhaustGain;
    trim.intake *= p.sourceIntakeGain;
    trim.turbo *= p.sourceTurboGain;
    trim.brakes *= p.sourceBrakeGain;
    return trim;
}

// A non-finite trim keeps the last.
inline void SanitizeTrim(MixTrim& t, const MixTrim& last)
{
    for (float MixTrim::*f : {&MixTrim::exhaust, &MixTrim::intake, &MixTrim::turbo, &MixTrim::mech, &MixTrim::gearbox, &MixTrim::ancillary,
                              &MixTrim::road, &MixTrim::wind, &MixTrim::brakes, &MixTrim::highCut, &MixTrim::bright, &MixTrim::junctionNoise,
                              &MixTrim::hifi, &MixTrim::cameraAgc, &MixTrim::load})
        if (!std::isfinite(t.*f)) t.*f = last.*f;
}

}
