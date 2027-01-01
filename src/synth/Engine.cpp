#include "Engine.h"
#include "Cylinder.h"
#include "Limiter.h"
#include "Network.h"
#include "PipeWalls.h"
#include "Radiation.h"
#include "Spatial.h"
#include "Structure.h"
#include "Brakes.h"
#include "Supercharger.h"
#include "Tyres.h"
#include "Turbo.h"
#include "Voicing.h"

#include <algorithm>
#include <cmath>

namespace syn {

namespace {
constexpr float kPi = 3.14159265358979f;
constexpr float kRhoAir = 1.2f, kCAir = 343.0f, kTAmb = 293.0f;
constexpr float kExhCoolLen = 4.0f;     // the exhaust gas cools towards ambient over ~4 m of pipe
// Throttle jet noise: acoustic efficiency K M^5 of the jet's kinetic power (Lighthill; K = throttleJetK,
// ~1e-5..1e-4 for cold subsonic jets), peak at Strouhal 0.2 on the gap's equivalent diameter.
constexpr float kThrJetSt = 0.2f;
constexpr float kDumpSt = 0.2f;         // dump noise peak: Strouhal 0.2 of the dumping flow on its pipe diameter
constexpr float kBangMs = 3.0f;         // an anti-lag bang: the flame crosses the manifold in ~3 ms
constexpr float kCa50Deg = 8.0f;        // MBT: 50% burned this far after TDC
constexpr float kControlHz = 750.0f;
// outsideExhaustRasp's band: noise through two one-pole high-passes and two one-pole low-passes, so its octave levels
// fall ~3 dB an octave from 2 kHz, ~6 from 4 kHz, and nothing of it lies under the note's own orders.
constexpr float kBrHpHz = 1000.0f, kBrHp2Hz = 700.0f, kBrLp1Hz = 1000.0f, kBrLp2Hz = 6000.0f;
constexpr float kRaspCrest = 2.0f;      // outsideExhaustRasp: the roughness on a pulse standing over the running mean (a bang), at most x this
constexpr float kRasp = 0.3f;           // high fidelity: the pulse highs' rms per unit of the radiated pulse's envelope
// The block's modes (blockResHz): kBlockModes per entry over kBlockSpreadOct octaves at Q kBlockQ, each impact weighing
// them kBlockCoherent + kBlockScatter x Gauss (mean square 1; 12% of the energy repeats cycle to cycle).
constexpr int kBlockModes = 8;
constexpr float kBlockSpreadOct = 1.0f, kBlockQ = 8.0f;
constexpr float kBlockCoherent = 0.35f, kBlockScatter = 0.937f;
// How far the foot is off the throttle for the idle's unevenness: 1 up to 0.1 (RBR reports up to 0.08 at idle), 0 from 0.25.
inline float IdleFoot(float thr) { return std::min(std::max((0.25f - thr) / 0.15f, 0.0f), 1.0f); }
// A knock of the idling block lasts: its excitation is noise that dies away over this long, through this band (parts
// that hit, bounce and slide), not one sample's kick, which rings every mode in step and is heard as a click.
constexpr float kKnockS = 0.0025f, kKnockLoHz = 500.0f, kKnockHz = 2500.0f;
// The band of the noise a valve's jet makes: a gap of a few millimetres and a few hundred m/s, smeared by the port.
constexpr float kValveNoiseLoHz = 350.0f, kValveNoiseHiHz = 3000.0f;
// Gear rattle at idle: kRattleModes casing modes, log-spaced, at a low Q (an oil-filled casing on rubber mounts), each
// tooth knock weighing them afresh; kRattleKnocks knocks per firing (several unloaded gear pairs), scattered over it.
constexpr int kRattleModes = 10, kRattleKnocks = 12;
constexpr float kRattleLoHz = 550.0f, kRattleHiHz = 5200.0f, kRattleQ = 4.0f, kRattleLevel = 0.05f;
// Manifold: the ECU's integral trim on the throttle area reaches the map's pressure over ~this long; the throttle's
// discharge coefficient; the engine's pumping slope (net VE) assumed for the step between two flow measurements.
constexpr float kThrTrimS = 0.2f, kPumpVe = 0.9f;
// The wide-open plate: this many times the largest pipe at the throttle node. The pipes and their junction losses
// already carry the duct's own loss (and a restrictor's), so the plate itself must not take a second one.
constexpr float kThrOpen = 4.0f;
// Idle air control: with the plate shut the ECU still meters the air an engine of this volumetric efficiency draws
// at idleRpm and closedThrottleMap (a fixed mass flow, as a shut plate's idle air is). An engine whose overlap
// would push exhaust back into the intake at the map's pressure still gets that air, at a higher pressure.
constexpr float kIdleAirVe = 0.3f;
constexpr float kRestrictorS = 0.15f;   // the restrictor's cap on the delivery settles over ~this long    // control-rate updates (manifold, spool, gas, noise bands): 64 samples at 48 kHz
// The restrictor's cap on the boost is kept above this (a numerical guard, far under any intended operating point;
// status().restrictorFloor reports when it holds the cap up).
constexpr float kRestrictorFloor = 0.1f * 101325.0f;
// Knock control: retard this much on a knocking cycle, take it back this much per clean cycle (settles where
// ~5% of cycles knock, as closed-loop knock control does), at most kKnockMaxDeg.
constexpr float kKnockStepDeg = 2.0f, kKnockCreepDeg = 0.1f, kKnockMaxDeg = 25.0f;

// Road layer: the octave bands and the CNOSSOS-EU rolling levels are in Tyres.h (kOct, kOctHz, kRollA, kRollB).
// The cabin's layer on loose gravel over the reference surface (roadSurface = gravel): stones thrown at the underbody
// and arches, strongest in the highs. An estimate (CNOSSOS has no unbound surface): fit it on a gravel recording.
// The outside listeners' gravel is the tyres' (Tyres.h).
constexpr float kGravelDb[kOct] = {3, 4, 5, 5, 7, 9, 11, 12};
// Wind: the body's turbulent boundary layer and wake, dipole-like, so power ~ v^6. Broadband, peaking low;
// as loud as the rolling noise at 200 km/h on tarmac, the speed where aerodynamic noise is usually said to take over.
constexpr float kWindShapeDb[kOct] = {-4, -2, 0, -1, -4, -8, -13, -19};
constexpr float kWindEqualKph = 200;
constexpr float kEarSpacing = 0.175f;   // a head's ear spacing: the mic pair at stereoWidth 1
constexpr float kMaxPathM = 400;        // the farthest a listener hears the car from (longer paths are cut short)
constexpr float kNearFromM = 5.0f;      // listenerNearer: paths up to this long stay as they are, the rest is scaled
// The outside mics: sub-cardioids, kMicOmni + (1 - kMicOmni) cos(theta), aimed kMicAimDeg either side of where the
// listener faces (a near-coincident pair, as roadside recordings use). Normalised to 1 straight ahead.
constexpr float kMicOmni = 0.7f, kMicAimDeg = 55.0f;
constexpr float kRoadZ = 0.05f;         // the road layer's sources: each axle's contact patches, at the road
// Tyre slip (the tyres' scrub, howl and thrown gravel): the car's sideways speed over this window of its pose history;
// a wheel is taken to spin when the engine turns it this much faster than the road speed (wider while the gear's
// ratio is only the preset's and not yet seen on the road); the slowest ratio seen creeps back up this fast.
constexpr double kSlipWindowS = 0.08;
constexpr float kSpinDead = 0.06f, kSpinDeadPreset = 0.25f, kRatioCreep = 0.01f, kRatioFromMs = 8.0f;
constexpr float kRatioMaxSideSlipMs = 2.0f;
constexpr float kCabinField = 0.4f;     // cabinReflections that gives the cabin's whole reverberant field (the default)
// The outdoor field runs on the cabin's reverberators, in a room this size: a 10.9 m mean free path, so reflections 15-80 ms apart.
constexpr float kOutdoorL = 30.0f, kOutdoorW = 20.0f, kOutdoorH = 10.0f;
constexpr float kOutdoorLowHz = 100.0f; // long waves bend round what would reflect them
constexpr float kOutdoorSpread = 2.0f;  // mic spacing per stereoWidth: reflections come from all around, wider than the ears' spacing
// World-space receivers (WP3).
constexpr float kFadeFromM = 380.0f;    // the direct sound fades out from here to kMaxPathM, the same way in and out
// How much of the outside lowpass's far corner (outsideLowpassFarHz / outsideLowpassHz) a listener r m away gets:
// none up to half outsideLowpassFarM (the near views, a chase camera), all from outsideLowpassFarM, in log distance
// between. The far corner is what the distant roadside recordings were fitted at; near views hear the base corner.
inline float FarFall(float r, float m)
{
    m = std::max(m, 1.0f);
    return r > 0.5f * m ? std::min(std::log(r / (0.5f * m)) / std::log(2.0f), 1.0f) : 0.0f;
}
constexpr float kCutS = 0.015f;         // a camera cut: complementary raised-cosine fade between the old and new paths
constexpr float kRoleFadeS = 0.015f;    // a change of receiver (cabin <-> exterior): the same
constexpr double kBridgeLeadS = 0.04;   // a pose captured now is placed this far ahead on the audio clock, so the
                                        // reception time is always inside the pose history (never extrapolated)
constexpr double kCtlLeadLiveS = 0.012; // a live reading is played this far behind its capture: one 5 ms block, one ~6 ms read
                                        // and their jitter, so the readings around the played moment are always in
                                        // (replays take kBridgeLeadS, the camera poses' lead, so sound and picture agree)
constexpr double kCtlRebridgeS = 0.1;   // the readings this far off their place on the audio clock: placed again
constexpr double kCtlTrack = 0.01;      // per new batch: share of the readings' offset taken out (clock drift, the lead)
constexpr double kPedalHoldS = 0.04;    // a recorded pedal still this long before it moves: it held, its glide starts then
constexpr double kWorldStaleS = 0.5;    // no camera frame for this long: back to the caller's listener
constexpr int kPoseHistory = 4096;      // frames: 400 m of flight time (1.2 s) at up to ~1 kHz updates, with margin
// Cabin entries and receivers (WP4). The cabin box: its front (firewall) plane this far ahead of the driver's head,
// its floor this high off the road.
constexpr float kCabinFrontX = 0.8f, kCabinFloorZ = 0.25f;   // a car's; a truck's cab floor is 1.3 m under the driver's head
constexpr int kImages = 7;              // per entry and receiver point: the direct path and six first-order reflections
// Panel-area shares of the three entries (firewall, floor / rear body, tunnel): weights that add to 1, so a sound
// that reaches every entry alike comes in as loud as through one body before.
constexpr float kEntryShare[3] = {0.3f, 0.5f, 0.2f};

std::vector<std::string> Section(const es::Preset& P, const char* name)
{
    std::vector<std::string> out;
    for (const auto& kv : P.network)
        if (kv.first == name) out.push_back(kv.second);
    return out;
}
}

// The listener's spatial setup from the preset's stereoWidth, cabinReflections and outsideReverbM (and the cabin's
// size and decay): the mics' spacing, the cabin field, the outdoor field. Built off the audio thread (the fields
// allocate and measure their decay), then swapped into the state.
struct Engine::Room {
    unsigned gen = 0;                   // the preset it was built for (Engine::gen_)
    float stereoWidth = 0, cabinReflections = 0, outsideReverbM = 0;
    float micSpacing = 0, outdoorGain = 0;
    // The outdoor field twice: once heard at the exterior receiver (fed over the receiver's paths), once around the car
    // and into the body (fed over car-local paths): an exterior camera's delays never reach the cabin.
    Cabin cabin, outdoor, outdoorCar;
    es::ac::HighPass outdoorHp, outdoorCarHp;
    es::ac::LowPass outdoorLp, outdoorCarLp;

    void Build(const es::Preset& P, float fs)
    {
        stereoWidth = P.stereoWidth; cabinReflections = P.cabinReflections; outsideReverbM = P.outsideReverbM;
        const float width = std::min(std::max(P.stereoWidth, 0.0f), 1.0f);
        micSpacing = kEarSpacing * width;
        cabin.Set(fs, P.cabinLength, P.cabinWidth, P.cabinHeight, P.cabinRT60, micSpacing, P.cabinReflections / kCabinField);
        outdoorGain = P.outsideReverbM > 0 ? 1.0f / std::max(P.outsideReverbM, 0.3f) : 0.0f;
        if (outdoorGain > 0) {
            outdoor.Set(fs, kOutdoorL, kOutdoorW, kOutdoorH, P.outsideRT60, kOutdoorSpread * width);
            outdoorHp.Set(kOutdoorLowHz, fs);
            outdoorLp.Set(P.outsideReverbHz, fs);
            outdoorCar.Set(fs, kOutdoorL, kOutdoorW, kOutdoorH, P.outsideRT60, 0.0f);   // heard as one pressure on the body
            outdoorCarHp.Set(kOutdoorLowHz, fs);
            outdoorCarLp.Set(P.outsideReverbHz, fs);
        }
    }
};

struct Engine::State {
    es::Preset P;
    float fs = 48000;
    std::string err;
    bool ok = false;

    Geometry geom;
    std::vector<Cylinder> cyls;
    Network exh, intk;
    es::ac::Rng rng;                    // cycle-to-cycle draws
    es::ac::Rng cutRng, whistleRng, throttleRng, jetRng, valveRng;
    es::ac::Rng noise;                  // noise sources (kept apart, so switching one on doesn't move the cycle draws)
    es::ac::Rng pops;                   // light-off timing and crackle arrivals: apart too, for the same reason

    es::EngineInput in;
    float rpm = 0, thr = 0, phase = 0, pMan = kAtm, fade = 0;
    float pComp = kAtm;                 // compressor delivery: the gas between the compressor and the throttle
    float compLift = 0;                 // what the compressor makes up for the waves' DC at its outlet (Pa)
    float pTurb = kAtm;                 // exhaust ahead of the turbine: what its waves are about
    float spool = 0;                    // turbo: share of boostPressure the turbine can hold now
    // Anti-lag (and launch control, which runs it standing still): spark alsIgnitionDeg after TDC, rich, the
    // ECU's bypass keeps air flowing. Fuel the cylinder can't burn lights off in the manifold: a bang is the
    // expansion of that heat at the turbine inlet, dV = Q (gamma - 1) / (gamma p), fed in as a volume-velocity pulse.
    bool alsArmed = true, alsActive = false, launch = false;
    float alsTimer = 0;
    float outletFlowPrev = 0, outletSharePerMouth = 0, outletGain = 1;
    float crackEnv = 0, crackDecay = 0, crackNorm = 0;   // afterfireCrack: the noise follows the outlet pulse's size
    es::ac::HighPass crackHp;
    es::ac::LowPass crackLp, crackLp2;
    struct Bang { float wait = 0, t = 0, dur = 1, dv = 0, width = 1; };   // width: the outlet part's length, s
    std::vector<Bang> bangs;
    // Without anti-lag: a cut cycle's air still carries the fuel off the port walls into the hot exhaust, where it
    // may light off (overrunPopProb on overrun, cutBangProb on a limiter cut); a sharp lift leaves a burst of
    // crackle (crackleRate per second x crackleEnv, which decays over 0.6 s) from the rich transient.
    float crackleEnv = 0, crackleQ = 0, thrPrev = 0;
    // Compressor whistle: the blade-pass tone at the compressor inlet node.
    float whPhase = 0;
    es::ac::LowPass whJit;
    float compSy = 0;                   // sum of the admittances at the compressor node
    float compSy2 = 0, whPhaseTwin = 0; // the same at a second turbo's, and its whistle
    static constexpr float kTwinSpeed = 0.983f;   // no two turbos spin alike: the second one's share of the first one's speed
    bool Twin() const { return exh.Turbines().size() > 1; }
    void TwinWhistle(float hz, float pa, float dt)
    {
        whPhaseTwin += hz * kTwinSpeed * dt;
        whPhaseTwin -= std::floor(whPhaseTwin);
        const float tone = 0.8f * std::sin(2.0f * kPi * whPhaseTwin) + 0.2f * std::sin(4.0f * kPi * whPhaseTwin);
        intk.Nodes()[intk.Compressors()[1]].qSrc += pa * tone * compSy2;
    }
    // The mean of a pressure over the turbines (compressors), where there are two.
    template <class F> static float Over(const std::vector<int>& nodes, F&& at)
    {
        float sum = 0;
        for (int n : nodes) sum += at(n);
        return nodes.empty() ? 0.0f : sum / nodes.size();
    }
    float tExit = 800, hAcc = 0, mAcc = 0;   // mass-weighted temperature of the gas leaving the cylinders
    float intakeT = 300;
    float level = 0;
    // Control-rate updates (Block) run every ctlN samples, whatever the host's buffer size: the same timed input
    // gives the same output in any render segmentation.
    int ctlN = 64, ctlLeft = 0;
    float intakeFlow = 0;               // net mass flow from the intake into the cylinders, kg/s, ~0.5 s mean
    // Manifold mass balance (behind the throttle): V / (R T) dp/dt = throttle flow - the engine's net intake flow.
    // The throttle is an orifice between the gas ahead of it and the manifold, its area set by the ECU to reach
    // the map's pressure (target): feed-forward from the engine's measured breathing plus an integral trim.
    float vMan = 1e-3f;                 // m^3: everything behind the throttle (runners, plenum)
    float thrAMax = 2e-3f;              // m^2: the wide-open throttle's effective area
    float thrA = 0, thrTrim = 0;        // the ECU's throttle area now, and its integral trim (m^2)
    float flowCyc = 0, pManCyc = kAtm;  // net intake flow and manifold pressure, averaged over ~one engine cycle
    float aCyc = 0;                     // per-sample weight of that average
    float mThr = 0;                     // kg/s through the throttle (last control step; < 0 back out)
    bool restrictorFloor = false;       // the restrictor's pressure cap fell under the safety floor (kRestrictorFloor)
    float pRestr = 5.0f * kAtm;         // the most delivery pressure at which the throttle flow stays under the restrictor's
                                        // choked flow (integral on the measured flow)
    float mSupply = 1e9f;               // kg/s: the most the intake's own pipes pass from the open ends to the ports, each
                                        // choked (max flow over the network; 1e9: nothing chokes)
    // Radiation: per open end, last volume velocity (for dq/dt) and the paths to the listeners; plus the flow
    // noise of the jet at that end.
    struct Radiator {
        Network* net; int node;
        float qPrev = 0;
        Emitter path;                   // pressure x distance in; r / c and 1 / r to each mic and the head
        es::ac::BandPass jet;           // flow noise spectrum, centred at Strouhal 0.3 of the block's mean exit velocity
        float jetNorm = 1, jetSrc = 0;  // unit-rms band normalisation; Pa m per (m/s)^3 / paPerFs
        // High fidelity (MixTrim::hifi): the pulse's own highs, noise from 2.5 kHz up, falling 6 dB an octave past 4.5 kHz, that follows the radiated pulse.
        es::ac::HighPass raspHp;
        es::ac::LowPass raspLp, raspEnv;
        double u2 = 0;                  // sum of u^2 over the block
        OrderRemix remix;               // [voicing.exhaust] on an exhaust end (off on the intake's)
        // The exhaust's top end outside (outsideExhaustBrightDb, outsideExhaustRasp): what the shelf adds to the pulse
        // and the pulse's roughness, on a path of their own from the same open end that reaches the exterior receiver
        // and the outdoor field only (no cabin entry, no field round the car).
        bool bright = false;
        Emitter brightPath;
        es::ac::Peaking brightShelf;
        es::ac::HighPass brHp, brHp2;
        es::ac::LowPass brLp1, brLp2, brEnv, brSlow;
    };
    std::vector<Radiator> rad;
    // Voicing (Voicing.h): the order remix fitted to recordings, on the exhaust's pulse and on the cabin's output.
    VoiceTable voiceExh, voiceCab;
    OrderRemix remixCab;
    bool voiced = false;                // either table is in
    // outsideLowpassHz x the High cut trim: a Butterworth section (bilinear, TDF-II) on each outside mic.
    float outLpHz = 0;                  // the corner in use, 0 = off
    float rb0 = 1, rb1 = 0, rb2 = 0, ra1 = 0, ra2 = 0;
    float lz[2][2] = {};                // its state, left and right
    void OutsideLowpass(float hz)
    {
        outLpHz = hz;
        if (hz <= 0) { rb0 = 1; rb1 = rb2 = ra1 = ra2 = 0; return; }
        const float k = std::tan(kPi * std::min(hz, 0.45f * fs) / fs), q = 0.70710678f;
        const float a0 = 1.0f + k / q + k * k;
        rb0 = k * k / a0; rb1 = 2.0f * rb0; rb2 = rb0;
        ra1 = 2.0f * (k * k - 1.0f) / a0; ra2 = (1.0f - k / q + k * k) / a0;
    }
    // Flow noise where the pipes' flow dumps into a junction or volume (Nelson & Morfey 1971: a fluctuating force
    // sigma dp S on the flow, dp the exit loss): source volume velocity q = sigma sqrt(dumpW sum(Y)) x band noise at
    // Strouhal 0.2 of the dumping flow, fed in at the node.
    struct DumpNoise {
        Network* net; int node; float sy = 0;
        bool still = false;             // a step: nothing dumps there
        es::ac::BandPass bp;
        es::ac::LowPass lp1, lp2;       // with the band: -18 dB/oct above the peak, as in-duct flow noise falls
        float norm = 1;
        double w = 0, wu = 0, wd = 0;   // block sums of dumpW, dumpW u, dumpW D
    };
    std::vector<DumpNoise> dump;
    // Jet through the part-shut throttle: a volume-velocity source at the network's throttle node.
    es::ac::BandPass thrJet;
    float thrQ = 0;                     // rms source volume velocity, m^3/s, with the unit-rms band normalisation
    // Valvetrain: each valve seating rings the block's modes (two-pole resonators), radiated from the engine. Each
    // blockResHz entry is a cluster of kBlockModes modes (see Init); every impact weighs them afresh (wc: this cycle's
    // weights for the combustion drive), so the block is a broad rattle and not a set of order lines.
    struct Mode { float c1 = 0, c2 = 0, y1 = 0, y2 = 0, kick = 0, lean = 1; };
    std::vector<Mode> modes;
    std::vector<float> aePrev, aiPrev;
    // The waves being recorded (WaveCapture.h): the frame's sources so far and the sample in it.
    float waveSum[WaveCapture::kMaxSources] = {};
    int waveTick = 0;
    float turboTurns = 0, blowerTurns = 0, wheelTurns = 0;   // for the picture only
    bool DescribeWaves(WaveCapture& w) const;
    void RecordWaves(WaveCapture& w);
    PipeWalls walls;
    Emitter wallPath[PipeWalls::kGroups];
    Emitter blockPath;                  // from the engine to the listeners
    Structure structure;                // the castings and the shaking engine, outside only
    Emitter castPath;
    // Gearbox, in its own units (gearboxPa / gearboxCabinPa make it pressure): the straight-cut gear
    // and final drive whines, rattle when unloaded, the dog clunk on every shift. A flat upshift (foot down) cuts the
    // ignition for shiftCutMs; the cut cycles' charge may bang in the manifold (cutBangProb), as on the limiter.
    int lastGear = -1000;               // none yet: the first input sets it without a shift
    float shiftCut = 0;                 // s of ignition cut left
    float gZ = 13, gF1 = 0, gF2 = 0, gA1 = 0, gA2 = 0, tF1 = 0, tF2 = 0, tA1 = 0, tA2 = 0;
    float gPh1 = 0, gPh2 = 0, gPh3 = 0, gPhShaft = 0;
    float rattleAmp = 0, tRattle = 0, clunkExc = 0;
    float rattleWait[kRattleKnocks] = {}, rattleW[kRattleModes] = {};   // samples to each knock (0 = none), mode weights
    // Idle: the crank speed's wander (fraction of the mean), its slow part, how far it is let in, each cylinder's spread.
    float idleW = 0, idleSlow = 0, idleIn = 0, tIdleIn = 0;
    std::vector<float> idleTrim;
    es::ac::Rng idleRng, rattleRng, knockRng, valveJetRng;
    float knockEnv = 0, knockDecay = 0, knockNorm = 0, valveNorm = 0;   // the idling block's knocks; the valve jet's noise
    es::ac::LowPass knockLp, valveLp;
    es::ac::HighPass valveHp, knockHp;
    float nbNorm1 = 1, nbNorm2 = 1, aSlow = 0;
    es::ac::LowPass teLP1, teLP2, knockLP1, knockLP2;
    es::ac::BandPass whineNB1, whineNB2, clunk[3], thump, rattleRes[kRattleModes];
    es::ac::Rng gears;                  // the gearbox's own draws: switching it on doesn't move the cycle draws
    Emitter gearPath;                   // from the gearbox to the listeners
    float gearOut = 0, gearIn = 0;      // per unit of the gearbox signal: Pa at 1 m / paPerFs; into the cabin (cabin units)
    // Road layer on board: octave bands of noise whose levels follow the speed. Rolling and wind noise are
    // uncorrelated in each band, so one generator per band carries both powers. Aerodynamic noise, faint off the car
    // at rally speeds, is heard only on board.
    struct Band { es::ac::BandPass bp; float norm = 1, gainIn = 0, gainWind = 0; };
    Band band[kOct];
    float kph = 0;
    // Outside, the tyres (Tyres.h) leave the car from each axle over its own path (delay, Doppler, direction).
    Tyres tyres;
    Emitter roadPath[2];                // from the front and rear tyres to the listeners
    float gearRatio[10] = {};           // rpm per m/s, learned under power in each forward gear (0 = not seen yet)
    float tyreSlip[2] = {0, 0};         // m/s the tread slides over the ground, front / rear (TyreSlip)
    void TyreSlip(float dtb);
    // Tyre contact patches (x forward from the driver's head, y left; a car's are a typical rally car's), and the
    // height of a wheel's middle as the brakes' place; the cabin's front and floor.
    float wheelX[2] = {1.4f, -1.15f}, wheelY = 0.72f, brakeZ = 0.3f, cabinFrontX = kCabinFrontX, cabinFloorZ = kCabinFloorZ;
    void PlaceBody()
    {
        const CarBody body = CarBody::Of(P);
        if (!body.truck) {
            wheelX[0] = (float)body.frontAxle; wheelX[1] = (float)body.rearAxle; wheelY = 0.72f; brakeZ = 0.3f;
            if (P.wheelbase > 0) { wheelY = (float)body.side - 0.1f; brakeZ = (float)body.wheel; }
            cabinFrontX = kCabinFrontX; cabinFloorZ = kCabinFloorZ;
            return;
        }
        wheelX[0] = (float)body.frontAxle; wheelX[1] = (float)body.rearAxle; wheelY = (float)body.side - 0.2f; brakeZ = (float)body.wheel;
        cabinFrontX = (float)body.front - 0.1f; cabinFloorZ = P.headHeight - 1.3f;
    }
    float rollGeoIn = 0, windGeoIn = 0; // rho c / (2 pi r^2) at the driver's head: sound power (W) -> p^2 (Pa^2)
    // In-car receivers (WP4). Airborne: every source reaches three entries in the body (firewall, floor / rear body,
    // gearbox tunnel) over its own car-local path; each entry's pressure goes through the body (mass law, a one-pole
    // low-pass from where the transmission loss is 0 dB, in parallel with the leaks; its own filter state) and on to
    // each ear or mic over the entry's direct path and its six first-order cabin reflections. The paths' weights keep
    // each source's level in the cabin where the presets were fitted (the pressure at the head through one body),
    // distributing it over the entries by panel share / distance. Structure-borne: crank torque fluctuation through the
    // mounts, the gearbox casing through the tunnel: no direction, the same at both ears. The cabin's pressure chamber
    // and late diffuse field (Cabin) are common to both receivers.
    es::ac::LowPass massLaw[3], massLawHead;
    float leak = 0, cabinScale = 1;     // cabinScale also carries fullScaleDb -> cabinFullScaleDb
    es::ac::HighPass torqueHp;          // the mean torque does not shake the body
    es::ac::HighPass blockDc;           // the block's modes radiate no constant pressure
    es::ac::LowPass panel1, panel2;     // panel response above its first resonance
    es::ac::Peaking cabinMode[2][2];    // the body / cabin boom (cabinModeHz / Db / Q) per receiver and ear; off at 0 dB
    std::vector<es::ac::Peaking> cabinEq[2][2];   // cabinEq, per receiver and ear; empty = flat
    std::vector<char> cabinEqChain;     // per band: a cut from 4 kHz up, the recording chain's top end (skipped in high fidelity)
    es::ac::Rng hifiRng;                // the pulse highs' own draws: nothing else moves with the setting
    es::ac::Rng crackRng;               // afterfireCrack's own draws
    es::ac::Rng brightRng;              // outsideExhaustRasp's own draws
    float brRasp = 0;                   // outsideExhaustRasp x the band's unit-rms normalisation
    bool cabinModeOn = false, cabinEqOn = false;
    float structGain = 0;               // per N m / paPerFs
    float rockGain[2] = {0, 0};         // rocking1Pa / rocking2Pa at the head, / paPerFs
    Cabin cabin;                        // the cabin field's pressure chamber and late field
    Emitter entry[3];                   // each entry's transmitted pressure, read at the receivers' points
    float entryPos[3][3] = {};          // vehicle frame
    float entryRef[3] = {1, 1, 1};      // entry -> driver's head distance: the direct path's gain is entryRef / d
    float cabBox[6] = {};               // xFront, xBack, yLeft, yRight, zFloor, zRoof
    float earlyNorm[3] = {1, 1, 1};     // per entry: its early reflections to unit power against its direct sound at the head
    float cabOffset = 0;                // samples taken off the entry -> receiver paths
    float entryOffset = 0;              // samples taken off the source -> entry paths
    Cabin::Split hiDir[2][2], hiEarly[2][2];   // per receiver (driver, backseat) and point: the band above the Schroeder frequency
    // The directional parts (direct, early) are power-matched to the pressure the cabin was fitted on (the high band of
    // the pressure outside the body at the head, through one body): a slow (2 s) level follower per receiver, so that
    // coherent sums over the entries (a sound reaching all three at once) neither add nor lose level.
    Cabin::Split hiRef;
    double pRef = 0, pDir[2] = {0, 0}, pEarly[2] = {0, 0};
    float gDir[2] = {1, 1}, gEarly[2] = {1, 1};
    // Receiver geometry now (vehicle frame): centre, left axis, forward axis; per receiver.
    float rcvC[2][3] = {}, rcvL[2][3] = {}, rcvF[2][3] = {};
    bool rcvPrimed[2] = {false, false};
    // Outside: the surroundings' reverberant field. Each source's signal (Pa m) arrives over the path to the listener,
    // so the field starts after the direct sound, at p = s / outsideReverbM wherever the listener stands. A second one
    // around the car feeds the body over car-local paths.
    Cabin outdoor, outdoorCar;
    es::ac::HighPass outdoorHp, outdoorCarHp;
    es::ac::LowPass outdoorLp, outdoorCarLp;
    float outdoorGain = 0;              // 0 = no field
    float micSpacing = 0;               // m: kEarSpacing x stereoWidth
    float offset = 0;                   // samples taken off every legacy path: the shortest one to the head
    float mix = -1;                     // setInteriorMix; < 0 = the preset's
    es::MixTrim trim;                   // the user's level trims: exhaust and intake networks, the block (mechanical)
    float windRefDb = 0;                // wind sound power level per band at kWindEqualKph, before the shape
    float paPerFs = 20.0f;              // pascals at 0 dBFS
    float intakeSourceGain = 1;
    float intakeExtGain = 1;            // intakeRadiationDb as a linear gain on the intake's exterior paths only
    es::ac::Loudness loud;              // output: equal-loudness compensation for playback under the tuned level
    es::ac::CameraAgc camAgc;           // trackside / placed exterior broadcast camera AGC
    float replayTracksideGain = 1.0f, replayTracksideLevel = 1.0f;
    Limiter lim;                        // output: holds the bangs under full scale instead of clipping them
    es::EngineStatus st;

    // ---- Point sources and their paths (WP3 / WP4) ----
    enum SrcPath : int {
        kExtL, kExtR, kFeed,                        // the exterior receiver's two mics and the outdoor field's feed
        kGndL, kGndR,                               // world receivers: the ground images
        kOldL, kOldR, kOldGndL, kOldGndR, kOldFeed, // world receivers: the shot before a cut, fading out
        kCarFeed,                                   // car-local: the outdoor field around the car
        kHead,                                      // car-local: outside the body at the driver's head (the pressure chamber)
        kEntry0,                                    // car-local: the cabin entries (firewall, floor / rear, tunnel)
        kSrcPaths = kEntry0 + 3
    };
    static_assert(kExtR == kExtL + 1 && kGndR == kGndL + 1 && kOldR == kOldL + 1 && kOldGndR == kOldGndL + 1,
                  "render reads each left/right pair as left + c");
    struct Source {
        Emitter* e = nullptr;
        float x = 0, y = 0, z = 0;      // vehicle frame
        bool beam = false;              // an open end with an axis: its highs beam along it (ExtPath's model)
        float ax = -1, ay = 0, az = 0, radius = 0.03f;
        float jetMach = 0;              // tailpipe outflow Mach (convected dipole), 0 = none
        int exhRadIdx = -1;             // index into rad[] for an exhaust open end whose outflow sets jetMach
        bool cabin = true;              // reaches the cabin entries (the road layer comes in by its own geometry: roadIn)
        bool carField = true;           // feeds the outdoor field round the car (which the cabin hears through the body)
        float outsideGain = 1;          // exterior paths only: the cabin keeps the source as built (intakeRadiationDb, outsideRoadDb)
        bool bay = false;               // in the engine bay
        int place = -1;                 // in the simulated field round the car
    };
    // Convective dipole of an outflowing tailpipe jet (Masovic et al. 2017): 1 + M_j cos(theta), unity broadside,
    // stronger downstream behind the car and weaker upstream ahead of the car across all frequencies.
    static float JetFlowGain(const Source& s, float ax, float ay, float az, float ux, float uy, float uz)
    {
        if (!(s.jetMach > 0.0f) || !s.beam) return 1.0f;
        const float cosT = std::clamp(ux * ax + uy * ay + uz * az, -1.0f, 1.0f);
        return 1.0f + s.jetMach * cosT;
    }
    // Macro distance compression past 10 m for placed world exterior cameras: scales all sources on the car equally by
    // the camera-to-car distance so the car's own 4 m front-to-rear engine/exhaust geometry is never squashed.
    float MacroDistanceGain(float carDist, bool placedWorldExterior) const
    {
        if (!placedWorldExterior || carDist <= 10.0f || std::fabs(P.outsideDistanceExp - 1.0f) < 1e-4f) return 1.0f;
        return carDist / (10.0f * std::pow(carDist / 10.0f, P.outsideDistanceExp));
    }
    // The outdoor field's level against distance, past the critical distance (outsideFieldDecay).
    float FieldFall(float r) const
    {
        const float m = P.outsideReverbM;
        return P.outsideFieldDecay > 0 && m > 0 && r > m ? std::pow(m / r, P.outsideFieldDecay) : 1.0f;
    }
    std::vector<Source> srcs;
    std::shared_ptr<const Radiation> field;   // what the car does to each source, by direction
    void Propagate();
    Emitter ancPath[3], turboPath;      // ancillaries (fan, diff fan, pumps) and the turbo housing
    Emitter chirpPath;                  // the surge chirps (surgeHz), out of the intake's mouth
    bool chirpSrc = false;
    Emitter brakePath[2];               // the brakes, front and rear axle
    Brakes brakes;
    float brakeOut = 0, brakeIn = 0;    // Pa at 1 m -> full scale; cabin Pa -> the cabin's full scale
    float brakeStruct = 0;              // this sample's structure-borne brake sound (cabin units)
    // World-space receivers: the audio clock, the pose history, the receiver now and its cut.
    double clock = 0;                   // s since the playback segment started (carried over a preset change or a seek)
    es::PoseHistory poses;
    bool world = false, worldPrimed = false, worldFromMount = false;
    uint32_t cutGen = 0;
    es::ListenerRole role = es::ListenerRole::Unknown, roleOld = es::ListenerRole::Unknown;
    int cutLeft = 0, cutN = 1;          // samples of the cut's fade left
    float wOld = 0;                     // weight of the old paths (raised cosine)
    float micDist = -1;                 // m, car origin to the exterior receiver
    bool outOfRange = false;
    // Output weights of the three receivers (exterior, driver, backseat) and their fade.
    float rcvW[3] = {1, 0, 0}, rcvFrom[3] = {1, 0, 0}, rcvTo[3] = {1, 0, 0};
    int rcvLeft = 0, rcvN = 1;
    // Car-mounted exterior roles: wind on the mount and body vibration (bonnetVibration / bumperVibration).
    float windOut = 0;
    es::ac::HighPass vibHp;
    es::ac::LowPass vibLp;
    unsigned cuts = 0;

    // ---- Powertrain additions (WP6 / WP7) ----
    es::ac::Rng anc;                    // the ancillaries' draws (apart: switching them on moves nothing else)
    es::ac::Rng roadRng;                // the road layer's (receiver-independent)
    float coolantFanSpeed = 0, diffFanSpeed = 0, diffT = 45, pumpRun = 0, fanPh = 0, diffFanPh = 0, pumpPh[2] = {};
    bool fanOn = false, diffFanOn = false;
    es::ac::BandPass fanBP, diffFanBP, pumpBP;
    es::ac::LowPass fanWobble;
    // Crank: cycle-averaged torque (gearbox flank, crank inertia) and the integrated speed deviation.
    float torqueCyc = 0, crankDw = 0, torqueMean = 0;
    float gearTorqueNow = 0;            // N m transmitted (+ drive, - coast), cycle-averaged
    // Turbo shaft model.
    Turbo turbo;
    bool shaft = false;
    float whPhase2 = 0, housePh = 0, bovEnv = 0, surgePh = 0;
    es::ac::BandPass bovBP;
    float load = 0;                     // EngineStatus::load
    float pull = -1;                    // MixTrim::load, glided; < 0 until the first block
    float thrSlow = 0;
    // The turbo's own sounds (both models), radiated by the housing in the engine bay: the wastegate's jet while it
    // holds the boost, the compressor's surge flutter and the bypass valve's vent on a lift, the spool whine.
    float twinY = 0;                    // how far out a pair of turbos sits
    bool turboSrc = false;              // the housing is a source (turboPath)
    bool liftPrev = false;
    float wgOpen = 0, wgEnv = 0;        // wastegate opening 0..1 (control rate) and its smoothed level
    int wgNode = -1;                    // exhaust node for a recirculated wastegate's acoustic source
    float wgSy = 0;                    // its admittance, refreshed with the exhaust gas state
    float surgeEnv = 0, surgeEnv0 = 0;  // map model: the flutter's level after a lift (share of the boost), and at the lift
    float ventEnv = 0;                  // map model: the bypass valve's relief after a lift, share of the full-load flow
    float surgeBurst = 0;               // the current flutter burst's envelope
    float surgeGain = 1;                // this lift's flutter level (alsSurge under anti-lag; chirps differ from lift to lift)
    float chirpPh = 0, chirpAmp = 0, chirpHz = 0;   // surgeHz: the chirp's phase, its smoothed level and its pitch
    es::ac::BandPass wgBP, wgBP2, surgeBP;
    es::ac::Rng turboRng;               // their own draws: the engine's noise streams stay as without them
    // Roots supercharger (supercharger = 1): the blower's state, its pockets' phase (in pockets, crank-locked) and the
    // timing gears' (in teeth), what the audio follows of the control rate (glided per sample), the gears' narrow band.
    Supercharger sc;
    bool blower = false;
    bool twinBlowerSound = false;   // turbo map supplies combined boost; mechanically driven casing sound only
    int blowerPockets = 0;
    double blPh = 0, blGearPh = 0;
    float blP2 = kAtm, blQ = 0;         // glided delivery (Pa) and displacement rate (m^3/s)
    float blLoad = 0;                   // boost in bar over the inlet, 0..1.5 (control rate)
    es::ac::BandPass blNB;
    float blNbNorm = 1;
    es::ac::Rng twinGearRng;   // preserve the map turbo's hiss when comparing with and without the blower
    // Afterfire inventory: packets of exhaust gas on their way to the bang node, and what waits there.
    struct Packet { float wait = 0, fuel = 0, oxygen = 0; };
    Packet packets[32];
    int nPackets = 0;
    float invFuel = 0, invOxygen = 0, afHeat = 0, afLastJ = 0;
    unsigned afEvents = 0, exhaustPops = 0;
    const char* afCause = "";
    float torqueMeanCrank = 0;          // the crank torque's running mean over a cycle (crankInertia)
    Cabin::Split stemLo;                // the stems' own split of the structure-borne part (no effect on the output)
    double torqueAcc = 0;               // sum of the crank torque over the control block (its mean: torqueMean)
    int torqueN = 0;
    void Build(const es::Preset& p, float sampleRate);
    // Takes a room's fields and gives it the old ones (swapped: nothing allocated or freed on the audio thread).
    void TakeRoom(Room& r)
    {
        P.stereoWidth = r.stereoWidth; P.cabinReflections = r.cabinReflections; P.outsideReverbM = r.outsideReverbM;
        micSpacing = r.micSpacing;
        outdoorGain = r.outdoorGain;
        std::swap(cabin, r.cabin);
        std::swap(outdoor, r.outdoor);
        std::swap(outdoorHp, r.outdoorHp);
        std::swap(outdoorLp, r.outdoorLp);
        std::swap(outdoorCar, r.outdoorCar);
        std::swap(outdoorCarHp, r.outdoorCarHp);
        std::swap(outdoorCarLp, r.outdoorCarLp);
        for (int i = 0; i < 2; ++i)
            for (int k = 0; k < 2; ++k) { hiDir[i][k].Set(cabin.Schroeder(), fs); hiEarly[i][k].Set(cabin.Schroeder(), fs); }
        stemLo.Set(cabin.Schroeder(), fs);
        hiRef.Set(cabin.Schroeder(), fs);
        rcvPrimed[0] = rcvPrimed[1] = false;   // the mic spacing may have changed: the receivers re-aim
    }
    void Listener(int n, bool snap);
    void AimWorld(int n, bool snap);
    void AimCabin(int n);
    void UpdateReceivers();
    void Ancillary(float dtb);
    void TurboShaft(float dtb, float open, float& full);
    void Blower(float dtb, float open, float& full);
    void Afterfire(int i, bool fuelIn, bool ignite, float fuel, float oxygen, const char* cause);
    void Inventory(float dtb);
    bool AtLaunchLimit() const { return launch && rpm >= P.launchRpm - P.limiterBand; }
    float RevLimitShare() const
    {
        if (rpm >= P.limiterRpm) return 1.0f;
        if (thr <= 0.5f || P.limiterBand <= 0) return 0.0f;
        return std::max(0.0f, 1.0f - (P.limiterRpm - rpm) / P.limiterBand);
    }
    void BeginCycle(int i);
    void AddBang(float heat, float atRpm, float extra, float ms = kBangMs);
    void Block(int n);
    void Manifold(float target, float dtb);

    // What the smoothed rpm and throttle follow per sample: the input itself, or with timestamped readings (captureTime)
    // the readings placed on the audio clock (ctlBridge, a fixed lead behind their capture) and interpolated linearly at
    // each sample's time, so the reader's cadence against the render blocks' leaves no staircase. A replay's recorded
    // pedal, which moves only every ~17 ms, is interpolated between its moves (C).
    struct Knot { double c = 0; float v = 0; };
    struct KnotRing {
        static constexpr int kN = 256;
        Knot k[kN];
        int first = 0, n = 0;
        void Clear() { first = n = 0; }
        const Knot& At(int i) const { return k[(first + i) % kN]; }
        const Knot& Back() const { return At(n - 1); }
        void Push(double c, float v)
        {
            if (n && c <= Back().c) return;   // in capture order only
            if (n == kN) { first = (first + 1) % kN; --n; }
            k[(first + n) % kN] = {c, v};
            ++n;
        }
        // The value at capture time t (rising from call to call): linear between the knots around it, held past either
        // end. Knots wholly behind t are dropped (the one before it is kept).
        float Peek(double t) const   // the same without dropping knots
        {
            if (!n) return 0;
            int i = 0;
            while (i + 1 < n && At(i + 1).c <= t) ++i;
            const Knot& a = At(i);
            if (i + 1 == n || t <= a.c) return a.v;
            const Knot& b = At(i + 1);
            return a.v + (b.v - a.v) * (float)((t - a.c) / (b.c - a.c));
        }
        float Eval(double t)
        {
            while (n >= 2 && At(1).c <= t) { first = (first + 1) % kN; --n; }
            if (!n) return 0;
            const Knot& a = At(0);
            if (n == 1 || t <= a.c) return a.v;
            const Knot& b = At(1);
            return a.v + (b.v - a.v) * (float)((t - a.c) / (b.c - a.c));
        }
    };
    KnotRing rpmK, thrK;
    bool ctlOn = false;                 // timestamped readings are placed (else the input is taken as it is, at the block)
    double ctlBridge = 0;               // capture clock + ctlBridge = audio clock
    double thrLastC = -1;               // the last reading's capture time and throttle (the pedal's knots)
    float thrLastV = 0;
    // What the per-sample smoothing follows: set every control step (CtlTargets: the readings interpolated at its start,
    // and the per-sample step to their value at its end), or at each render's start from untimed input (held).
    float rpmTgt = 0, rpmStep = 0, thrTgt = 0, thrStep = 0;
    void CtlTargets();
};

namespace {
// The most mass flow the intake's pipes can pass from its open ends to the ports with every pipe choked at most:
// 0.0404 A p0 / sqrt(T0) (air, kg/s) from the atmosphere. Pipes ahead of a compressor see the atmosphere's
// stagnation; behind it the gas is the compressor's, denser, and the compressor's own supply (the restrictor) caps
// it, so those don't count. Max flow over the network (Edmonds-Karp; a few dozen nodes): parallel pipes add, pipes in
// series take the narrowest.
float SupplyChoke(const Network& net)
{
    const int n = (int)net.Nodes().size(), src = n, snk = n + 1;
    std::vector<std::vector<double>> cap(n + 2, std::vector<double>(n + 2, 0.0));
    const double big = 1e9, perArea = 0.0404 * kAtm / std::sqrt(293.0);
    for (const Pipe& p : net.Pipes()) {
        double c = net.Compressor() >= 0 && p.side != 2 ? big : perArea * p.area;
        cap[p.a][p.b] += c; cap[p.b][p.a] += c;
    }
    for (int i = 0; i < n; ++i) {
        if (net.Nodes()[i].kind == NodeKind::Open) cap[src][i] = big;
        if (net.Nodes()[i].kind == NodeKind::Port) cap[i][snk] = big;
    }
    double flow = 0;
    for (;;) {
        std::vector<int> prev(n + 2, -1);
        std::deque<int> q{src};
        prev[src] = src;
        while (!q.empty() && prev[snk] < 0) {
            int u = q.front(); q.pop_front();
            for (int v = 0; v < n + 2; ++v)
                if (prev[v] < 0 && cap[u][v] > 1e-12) { prev[v] = u; q.push_back(v); }
        }
        if (prev[snk] < 0) break;
        double f = big;
        for (int v = snk; v != src; v = prev[v]) f = std::min(f, cap[prev[v]][v]);
        for (int v = snk; v != src; v = prev[v]) { cap[prev[v]][v] -= f; cap[v][prev[v]] += f; }
        flow += f;
        if (flow >= big) break;
    }
    return (float)std::min(flow, big);
}

// Whether every cylinder port is joined to an open end by the network's pipes. Without that the gas can't come in
// (or leave) at all, but the mean flow (the manifold, the turbine) would still run on its maps.
bool PortsReachOpen(const Network& net)
{
    const int n = (int)net.Nodes().size();
    std::vector<char> seen(n, 0);
    std::deque<int> q;
    for (int i = 0; i < n; ++i)
        if (net.Nodes()[i].kind == NodeKind::Open) { seen[i] = 1; q.push_back(i); }
    while (!q.empty()) {
        int u = q.front(); q.pop_front();
        for (int k : net.Nodes()[u].pipes) {
            int v = net.Pipes()[k].a == u ? net.Pipes()[k].b : net.Pipes()[k].a;
            if (!seen[v]) { seen[v] = 1; q.push_back(v); }
        }
    }
    for (int i = 0; i < n; ++i)
        if (net.Nodes()[i].kind == NodeKind::Port && !seen[i]) return false;
    return true;
}

// Compressible orifice flow function for air (gamma 1.4): mdot = A p_up / sqrt(R T) Phi(p_down / p_up).
double Phi14(double pr)
{
    const double g = 1.4, crit = 0.528281788;
    pr = std::min(std::max(pr, crit), 1.0);
    return std::sqrt(std::max(0.0, 2.0 * g / (g - 1.0) * (std::pow(pr, 2.0 / g) - std::pow(pr, (g + 1.0) / g))));
}
// Mass flow through an orifice of area a from p0 into p (kg/s; < 0 when p > p0: back out), gas at rt = R T.
double Orifice(double a, double p0, double p, double rt)
{
    return p <= p0 ? a * p0 / std::sqrt(rt) * Phi14(p / p0) : -a * p / std::sqrt(rt) * Phi14(p0 / p);
}
}

// The manifold behind the throttle as a volume that fills through the throttle and empties into the cylinders:
// V / (R T) dp/dt = m_throttle(p) - m_engine. The engine's flow is what it really drew over the last cycle
// (flowCyc, at pManCyc), plus a pumping slope for how far p has moved since: m_engine = flowCyc + k (p - pManCyc),
// k = kPumpVe x swept volume rate / (R T). Implicit in p, solved by bisection (the balance rises with p).
// The throttle area comes from the ECU: the area that passes the engine's measured breathing (its net VE) at the
// map's pressure, plus an integral trim on the pressure error; at most wide open, and never less than the area that
// passes the idle air (kIdleAirVe). An engine that breathes forward
// settles on the map, as before; one that would breathe backwards through the cylinders at the map's pressure
// (big overlap, shut throttle) can't: the throttle can't draw gas out of the manifold, so the manifold fills until
// the engine draws what the throttle meters, at a higher pressure.
void Engine::State::Manifold(float target, float dtb)
{
    const double rt = kR * intakeT;
    const double p0 = intk.Compressor() >= 0 ? std::max(pComp, 0.5f * kAtm) : kAtm;
    const double swept = cyls.size() * geom.vDisp * std::max(rpm, 0.0f) / 120.0;   // m^3/s
    const double veNet = swept > 1e-6 && pManCyc > 1 ? flowCyc * rt / (pManCyc * swept) : 0.0;
    double aFF, aMin;
    if (target >= 0.999 * p0) aFF = aMin = thrAMax;
    else {
        const double perKg = 1.0 / (p0 / std::sqrt(rt) * Phi14(target / p0));   // area per kg/s at the target
        aFF = std::max(veNet, 0.0) * target / rt * swept * perKg;
        const double idleAir = kIdleAirVe * P.closedThrottleMap * 1e5 / rt * cyls.size() * geom.vDisp * P.idleRpm / 120.0;
        aMin = idleAir * perKg;
    }
    thrTrim += dtb / kThrTrimS * thrAMax * (target - pMan) / std::max(target, 1000.0f);
    double a = std::min(std::max(aFF + thrTrim, aMin), (double)thrAMax);
    thrTrim = (float)(a - aFF);   // anti-windup: the trim holds no more than the plate can use
    thrA = (float)a;
    const double C = vMan / rt, k = kPumpVe * swept / rt;
    auto bal = [&](double p) { return C * (p - pMan) / dtb - Orifice(a, p0, p, rt) + flowCyc + k * (p - pManCyc); };
    double lo = 0.02 * kAtm, hi = 3.0 * std::max(p0, (double)pMan);
    if (bal(lo) > 0) hi = lo;
    else if (bal(hi) < 0) lo = hi;
    for (int it = 0; it < 40 && hi - lo > 0.01; ++it) {
        double mid = 0.5 * (lo + hi);
        (bal(mid) < 0 ? lo : hi) = mid;
    }
    pMan = (float)(0.5 * (lo + hi));
    mThr = (float)Orifice(a, p0, pMan, rt);
    const float cyc = std::min(std::max(120.0f / std::max(rpm, 1.0f), 0.01f), 0.15f);   // one engine cycle, s
    pManCyc += (pMan - pManCyc) * (1.0f - std::exp(-dtb / cyc));
    aCyc = 1.0f - std::exp(-1.0f / (cyc * fs));
}

void Engine::State::Build(const es::Preset& p, float sampleRate)
{
    P = p;
    fs = sampleRate;
    err.clear();
    ok = false;
    es::NormalizePreset(P);
    if (!es::ValidatePreset(P, err)) return;
    if (P.seed > 0) rng.s = 0x9E3779B9u ^ ((uint32_t)P.seed * 0x85EBCA6Bu);
    int n = P.cylinders();
    geom.Build(P);
    PlaceBody();
    idleRng.s = rng.s ^ 0x38d01377u;
    rattleRng.s = rng.s ^ 0xc0ac29b7u;
    knockRng.s = rng.s ^ 0x5be0cd19u;
    valveJetRng.s = rng.s ^ 0x1f83d9abu;
    {   // Each cylinder's share at idle: fixed for the car, zero mean, unit rms.
        es::ac::Rng own; own.s = 0x3f84d5b5u;
        idleTrim.assign(n, 0.0f);
        float mean = 0, sq = 0;
        for (float& t : idleTrim) { t = own.Gauss(); mean += t / n; }
        for (float& t : idleTrim) { t -= mean; sq += t * t / n; }
        for (float& t : idleTrim) t /= std::sqrt(std::max(sq, 1e-6f));
        idleW = idleSlow = idleIn = 0;
    }
    cyls.assign(n, Cylinder());
    for (int i = 0; i < n; ++i) {   // each at its own crank angle (the phase starts at 0), at 1 atm and 330 K
        Cylinder& c = cyls[i];
        float th = std::fmod(720.0f - std::fmod(P.firingAngles[i], 720.0f), 720.0f);
        c.V = Geometry::At(geom.vol, th);
        c.m = kAtm * c.V / (kR * 330.0f);
        c.thPrev = th;   // from 0, a cylinder starting past 360 deg took a false cycle start on its first step
        BeginCycle(i);   // every cylinder starts with its own cycle's spark, burn and fuel drawn
    }
    Drawing exhaustDrawing, intakeDrawing;
    std::optional<es::Vec3> turboPosition;
    if (P.shape) {
        exhaustDrawing = ParseDrawing(P, "geometry.exhaust");
        intakeDrawing = ParseDrawing(P, "geometry.intake");
        if (P.turbo) turboPosition = ParseDrawing(P, "geometry.engine").turbo;
    }
    const float drawnBendLoss = P.bendLossSet ? P.bendLoss : -1;
    if (!exh.Parse(Section(P, "network.exhaust"), n, err, P.bendLoss, fs,
                   P.shape ? &exhaustDrawing : nullptr, drawnBendLoss)) { err = "[network.exhaust] " + err; return; }
    if (!intk.Parse(Section(P, "network.intake"), n, err, P.bendLoss, fs,
                    P.shape ? &intakeDrawing : nullptr, drawnBendLoss)) { err = "[network.intake] " + err; return; }
    if (!turboPosition && P.turbo && P.shape) {
        auto findDrawnNode = [](const Drawing& drawing, const Network& net, int index) -> std::optional<es::Vec3> {
            if (index < 0 || drawing.initial) return {};
            const std::string& name = net.Nodes()[index].name;
            const auto at = drawing.nodes.find(name);
            if (at != drawing.nodes.end()) return at->second;
            for (const auto& path : drawing.paths) {
                if (path.stops.empty()) continue;
                if (path.a == name) return path.stops.front().p;
                if (path.b == name) return path.stops.back().p;
            }
            return {};
        };
        turboPosition = findDrawnNode(exhaustDrawing, exh, exh.Turbine());
        if (!turboPosition) turboPosition = findDrawnNode(intakeDrawing, intk, intk.Compressor());
    }
    if (!PortsReachOpen(exh)) { err = "[network.exhaust] a cylinder port has no pipe path to an open end"; return; }
    if (!PortsReachOpen(intk)) { err = "[network.intake] a cylinder port has no pipe path to an open end"; return; }
    intk.SplitIntake();
    exh.SplitExhaust();
    {
        PipeWalls::Wall pipes, manifold;
        for (const std::string* name : {&P.exhaustMaterial, &P.manifoldMaterial})
            if (!name->empty() && !WallMaterial::Find(*name)) {
                err = "'" + *name + "' is not an exhaust material (" + WallMaterial::Names() + ")";
                return;
            }
        pipes.material = WallMaterial::Find(P.exhaustMaterial);
        pipes.mm = P.exhaustWallMm;
        manifold.material = P.manifoldMaterial.empty() ? pipes.material : WallMaterial::Find(P.manifoldMaterial);
        manifold.mm = P.manifoldWallMm > 0 ? P.manifoldWallMm : P.exhaustWallMm;
        if (!P.shape && (pipes.material || manifold.material)) exh.Place(ParseDrawing(P, "geometry.exhaust"));
        walls.Build(exh, manifold, pipes, P.exhaustWallDb, fs);
    }
    if (!P.wastegateOutlet.empty()) {
        const auto& nodes = exh.Nodes();
        auto it = std::find_if(nodes.begin(), nodes.end(), [&](const Node& node) { return node.name == P.wastegateOutlet; });
        if (!P.turbo || exh.Turbine() < 0 || it == nodes.end() || it->step ||
            (it->kind != NodeKind::Junction && it->kind != NodeKind::Volume) || it->pipes.empty() ||
            !std::all_of(it->pipes.begin(), it->pipes.end(), [&](int k) { return exh.Pipes()[k].side == 2; })) {
            err = "wastegateOutlet = '" + P.wastegateOutlet + "' needs an exhaust junction or volume downstream of the turbine";
            return;
        }
        wgNode = (int)(it - nodes.begin());
    }
    // Plates: the throttle node is one when its pipes split into behind / ahead (and throttleAcoustic > 0); plate
    // directives (individual throttle bodies) always.
    if (!intk.SetupPlates(P.throttleAcoustic > 0, err)) { err = "[network.intake] " + err; return; }
    {
        std::string e2;
        if (!exh.SetupPlates(false, e2)) { err = "[network.exhaust] " + e2; return; }
    }
    exh.SetConvection(std::max(P.meanFlow, 0.0f));
    intk.SetConvection(std::max(P.meanFlow, 0.0f));
    exh.SetNonlinearity(std::max(P.nonlinearity, 0.0f));
    intk.SetNonlinearity(std::max(P.nonlinearity, 0.0f));
    if (!voiceExh.Parse(Section(P, "voicing.exhaust"), err)) { err = "[voicing.exhaust] " + err; return; }
    if (!voiceCab.Parse(Section(P, "voicing.cabin"), err)) { err = "[voicing.cabin] " + err; return; }
    shaft = P.turbo && P.UseShaftTurbo();
    if (shaft && !turbo.Build(P, err)) return;
    blower = P.supercharger;
    twinBlowerSound = P.turbo && !shaft && (P.superchargerHousingPa > 0 || P.superchargerGearPa > 0);
    blowerPockets = 2 * (int)std::lround(P.superchargerLobes);
    if (blower != (intk.Blower() >= 0)) {
        err = blower ? "supercharger = 1 needs a blower = <node> in [network.intake]" : "[network.intake] has a blower node but supercharger = 0";
        return;
    }
    if (blower) {
        if (!sc.Build(P, err)) return;
        intk.Nodes()[intk.Blower()].plateRa = 1e12f;   // the rotors seal it: Scatter holds it at the most a plate may block
        blPh = blGearPh = 0; blLoad = blQ = 0; blP2 = kAtm;
    }
    {   // The manifold: the intake behind the throttle (side 0) with its lumped volumes; the throttle's open area from
        // the pipes at the throttle node, or with throttle bodies in the runners (no node) from all the runners.
        vMan = 0;
        for (const Pipe& pp : intk.Pipes()) if (pp.side == 0) vMan += pp.area * pp.len;
        for (const Node& nd : intk.Nodes()) {
            bool behind = nd.kind == NodeKind::Volume && !nd.pipes.empty();
            for (int k : nd.pipes) behind = behind && intk.Pipes()[k].side == 0;
            if (behind) vMan += nd.litres * 1e-3f;
        }
        vMan = std::max(vMan, 1e-4f);
        float a = 0;
        if (intk.Throttle() >= 0) {
            const Node& throttle = intk.Nodes()[intk.Throttle()];
            a = throttle.plateBoreArea;
            if (a == 0)
                for (int k : throttle.pipes) a = std::max(a, intk.Pipes()[k].area);
        } else if (!intk.Plates().empty()) {   // throttle bodies: the plates' own bores
            for (int pl : intk.Plates()) {
                const Node& plate = intk.Nodes()[pl];
                if (plate.plateBoreArea > 0) a += plate.plateBoreArea;
                else for (int k : plate.behind) a += intk.Pipes()[k].area;
            }
        } else {
            for (int c = 0; c < n; ++c) a += intk.PortPipe(c).area;
        }
        thrAMax = kThrOpen * a;
        thrA = thrAMax; thrTrim = 0; flowCyc = 0; pManCyc = kAtm; mThr = 0;
        pRestr = 5.0f * kAtm;
    }
    mSupply = SupplyChoke(intk);
    exh.Build(fs, 300.0f, P.wallLoss);
    intk.Build(fs, 300.0f, P.wallLoss);
    intakeT = P.turbo || P.supercharger ? 320.0f : 300.0f;
    ctlN = std::max(1, (int)std::lround(fs / kControlHz));
    ctlLeft = 0;
    tExit = 800;
    rad.clear();
    dump.clear();
    for (Network* net : {&exh, &intk})
        for (int i = 0; i < (int)net->Nodes().size(); ++i)
            if (net->Nodes()[i].kind == NodeKind::Open) { Radiator r; r.net = net; r.node = i; rad.push_back(std::move(r)); }
            else if (net->Nodes()[i].kind == NodeKind::Junction || net->Nodes()[i].kind == NodeKind::Volume) {
                DumpNoise d; d.net = net; d.node = i; d.sy = net->NodeAdmittance(i); d.still = net->Nodes()[i].step; dump.push_back(d);
            }
    cutRng.s = rng.s ^ 0xa4093822u;
    whistleRng.s = rng.s ^ 0x299f31d0u;
    throttleRng.s = rng.s ^ 0x082efa98u;
    jetRng.s = rng.s ^ 0xec4e6c89u;
    valveRng.s = rng.s ^ 0x452821e6u;
    noise.s = rng.s ^ 0x5bd1e995u;
    pops.s = rng.s ^ 0x27d4eb2fu;
    anc.s = rng.s ^ 0x7f4a7c15u;
    roadRng.s = rng.s ^ 0x2545f491u;
    turboRng.s = rng.s ^ 0xbe5466cfu;
    twinGearRng.s = turboRng.s;
    hifiRng.s = rng.s ^ 0x3c6ef372u;
    brightRng.s = rng.s ^ 0x1b873593u;
    crackRng.s = rng.s ^ 0x2f6b91c7u;
    modes.clear();
    {
        // The block's modes. One mode per blockResHz entry, kicked alike on every valve seating, rings as clean tones
        // locked to the engine orders, 26-36 dB peak over median at 1-5 kHz where recordings show 12-15. A cast block and head have many
        // modes, damped by the mounts and the bolted-on parts, and no two impacts excite them alike. Each entry is
        // the centre of a cluster: kBlockModes modes spread over kBlockSpreadOct, at Q kBlockQ so neighbours overlap,
        // at fixed positions (their own seed: a car always has the same block), each impact weighing them with
        // kBlockCoherent + kBlockScatter x Gauss. The cluster's energy per unit kick is the old single mode's (unit
        // mean-square weights against the old 0.7-1.3 uniform, mean square 1.03), so valvetrainPa keeps its level.
        auto make = [&](float hz, float q) {
            Mode m;
            hz = std::min(hz, 0.45f * fs);
            const float w = 2.0f * kPi * hz / fs, r = std::exp(-kPi * hz / (q * fs));
            m.c1 = 2.0f * r * std::cos(w); m.c2 = -r * r; m.kick = std::sin(w);   // a unit kick peaks at ~1
            return m;
        };
        auto energy = [](const Mode& m0) {   // sum of squares of the response to one kick, as the render runs it
            Mode m = m0;
            m.y1 = m.kick; m.y2 = 0;
            double e = 0;
            const int n = (int)std::min(std::log(1e-4) / std::log(std::sqrt(-(double)m.c2)), 2e6);
            for (int k = 0; k < n; ++k) { const float y = m.c1 * m.y1 + m.c2 * m.y2; m.y2 = m.y1; m.y1 = y; e += (double)y * y; }
            return e;
        };
        es::ac::Rng place; place.s = 0x6a09e667u;
        for (float hz : P.blockResHz) {
            const double ref = energy(make(hz, 12.0f));
            const size_t first = modes.size();
            double sum = 0;
            for (int k = 0; k < kBlockModes; ++k) {
                const float slot = kBlockSpreadOct / kBlockModes;
                const float oct = ((k + 0.5f) / kBlockModes - 0.5f) * kBlockSpreadOct + 0.6f * slot * (place.Uni() - 0.5f);
                modes.push_back(make(hz * std::pow(2.0f, oct), kBlockQ));
                sum += energy(modes.back());
            }
            const float g = (float)std::sqrt(ref / std::max(sum, 1e-30));
            for (size_t k = first; k < modes.size(); ++k) modes[k].kick *= g;
        }
    }
    aePrev.assign(n, 0.0f); aiPrev.assign(n, 0.0f);
    paPerFs = 20e-6f * std::pow(10.0f, P.fullScaleDb / 20.0f);
    intakeSourceGain = std::pow(10.0f, P.intakeSourceDb / 20.0f);
    intakeExtGain = std::pow(10.0f, P.intakeRadiationDb / 20.0f);
    float roll = 0, shape = 0;
    for (int b = 0; b < kOct; ++b) {
        band[b].bp.Set(kOctHz[b], 1.414f, fs);   // one octave wide
        band[b].norm = std::sqrt(fs * 1.414f / (kPi * kOctHz[b]));   // unit rms: noise bandwidth pi fc / (2 Q)
        roll += std::pow(10.0f, (kRollA[b] + kRollB[b] * std::log10(kWindEqualKph / 70.0f)) / 10.0f);
        shape += std::pow(10.0f, kWindShapeDb[b] / 10.0f);
    }
    windRefDb = 10.0f * std::log10(roll / shape);
    // Field-incidence mass law, TL = 20 lg(m f) - 47 dB: 0 dB at f = 10^(47/20) / m; one filter state per entry.
    for (es::ac::LowPass& m : massLaw) { m.Set(std::pow(10.0f, 47.0f / 20.0f) / std::max(P.panelMass, 0.1f), fs); m.y = 0; }
    massLawHead.Set(std::pow(10.0f, 47.0f / 20.0f) / std::max(P.panelMass, 0.1f), fs);
    massLawHead.y = 0;
    leak = std::pow(10.0f, -P.cabinLeakDb / 20.0f);
    float L = P.cabinLength, W = P.cabinWidth, H = P.cabinHeight;
    float surf = 2.0f * (L * W + L * H + W * H), absorb = 0.161f * L * W * H / std::max(P.cabinRT60, 0.02f);   // Sabine
    cabinScale = std::sqrt(surf / absorb);
    float cabinFs = std::pow(10.0f, (P.fullScaleDb - P.cabinFullScaleDb) / 20.0f);   // the head has its own full scale
    cabinScale *= cabinFs;
    torqueHp.Set(15.0f, fs);
    blockDc.Set(20.0f, fs);
    // A knock carries the energy of a unit kick: the squares of exp(-t / kKnockS) x unit noise sum to 1 before the filters.
    knockEnv = 0;
    knockDecay = std::exp(-1.0f / (kKnockS * fs));
    knockNorm = std::sqrt(2.0f / (kKnockS * fs));
    knockLp.Set(kKnockHz, fs); knockLp.y = 0; knockHp.Set(kKnockLoHz, fs); knockHp.lp.y = 0;
    valveHp.Set(kValveNoiseLoHz, fs); valveHp.lp.y = 0;
    valveLp.Set(kValveNoiseHiHz, fs); valveLp.y = 0;
    valveNorm = std::sqrt(fs / (kPi * (kValveNoiseHiHz - kValveNoiseLoHz)));   // unit rms, about
    blockDc.lp.y = 0;
    whJit.Set(6.0f, fs);
    lim.Set(fs);
    loud.Set(fs);
    camAgc.Set(fs);
    replayTracksideGain = std::pow(10.0f, P.replayTracksideDb / 20.0f);
    compSy = intk.Compressor() >= 0 ? intk.NodeAdmittance(intk.Compressor()) : 0.0f;
    compSy2 = intk.Compressors().size() > 1 ? intk.NodeAdmittance(intk.Compressors()[1]) : 0.0f;
    panel1.Set(P.panelHz, fs); panel2.Set(P.panelHz, fs);
    cabinModeOn = P.cabinModeHz > 0 && P.cabinModeDb != 0;
    if (cabinModeOn)
        for (auto& rcvModes : cabinMode)
            for (es::ac::Peaking& m : rcvModes) m.Set(P.cabinModeHz, P.cabinModeDb, std::max(P.cabinModeQ, 0.3f), fs);
    // cabinEq: RBJ peaking bands; the highest band is a high shelf. It is a calibration
    // trim for the recording chain (a helmet mic, a camera), not part of the cabin's physical model.
    auto makeCabinEq = [&](std::vector<es::ac::Peaking>& eq) {
        eq.clear();
        float top = 0;
        for (size_t i = 0; i + 1 < P.cabinEq.size(); i += 2) top = std::max(top, P.cabinEq[i]);
        for (size_t i = 0; i + 1 < P.cabinEq.size(); i += 2) {
            eq.emplace_back();
            if (P.cabinEq[i] == top && P.cabinEq.size() >= 4) eq.back().SetShelf(P.cabinEq[i] / 1.41f, P.cabinEq[i + 1], fs);
            else eq.back().Set(P.cabinEq[i], P.cabinEq[i + 1], 1.41f, fs);
        }
    };
    for (auto& rcvEq : cabinEq)
        for (std::vector<es::ac::Peaking>& eq : rcvEq) makeCabinEq(eq);
    cabinEqOn = !P.cabinEq.empty();
    cabinEqChain.clear();
    for (size_t i = 0; i + 1 < P.cabinEq.size(); i += 2) cabinEqChain.push_back(P.cabinEq[i] >= 4000.0f && P.cabinEq[i + 1] < 0);
    structGain = P.structurePa * 1e-3f / paPerFs * cabinFs;
    rockGain[0] = std::max(P.rocking1Pa, 0.0f) / paPerFs * cabinFs;
    rockGain[1] = std::max(P.rocking2Pa, 0.0f) / paPerFs * cabinFs;
    gearOut = std::max(P.gearboxPa, 0.0f) / paPerFs;
    gearIn = std::max(P.gearboxCabinPa, 0.0f) / paPerFs * cabinFs;
    brakeOut = 1.0f / paPerFs;
    brakeIn = cabinFs / paPerFs;
    brakes.Build(P, fs, rng.s ^ 0x34e90c6cu);   // its own draws: nothing else moves with the brakes
    aSlow = 1.0f - std::exp(-1.0f / (0.025f * fs));
    teLP1.Set(25, fs); teLP2.Set(25, fs);
    clunk[0].Set(1800, 9, fs); clunk[1].Set(3300, 9, fs); clunk[2].Set(5200, 7, fs);
    thump.Set(140, 2.5f, fs);
    for (int k = 0; k < kRattleModes; ++k)
        rattleRes[k].Set(kRattleLoHz * std::pow(kRattleHiHz / kRattleLoHz, (float)k / (kRattleModes - 1)), kRattleQ, fs);
    for (float& w : rattleWait) w = 0;
    knockLP1.Set(1500, fs); knockLP2.Set(1500, fs);
    gears.s = rng.s ^ 0x165667b1u;
    {
        Room r;
        r.Build(P, fs);
        TakeRoom(r);
    }
    // Paths: no sound waits at the head longer than it takes from the nearest source.
    float nearest = std::sqrt(P.engineX * P.engineX + P.driverY * P.driverY + (P.engineZ - P.headHeight) * (P.engineZ - P.headHeight));
    nearest = std::min(nearest, std::sqrt(P.gearboxX * P.gearboxX + P.driverY * P.driverY + (P.engineZ - 0.1f - P.headHeight) * (P.engineZ - 0.1f - P.headHeight)));
    for (Radiator& r : rad) {
        const Node& nd = r.net->Nodes()[r.node];
        float hy = nd.y - P.driverY, hz = nd.z - P.headHeight;
        nearest = std::min(nearest, std::sqrt(nd.x * nd.x + hy * hy + hz * hz));
        r.path.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
        r.raspHp.Set(2500.0f, fs); r.raspLp.Set(4500.0f, fs); r.raspEnv.Set(800.0f, fs);
        r.raspHp.lp.y = r.raspLp.y = r.raspEnv.y = 0;
        r.bright = r.net == &exh && (P.outsideExhaustBrightDb > 0 || P.outsideExhaustRasp > 0);
        if (r.bright) {
            r.brightPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            r.brightShelf.SetShelf(P.outsideExhaustBrightHz, P.outsideExhaustBrightDb, fs);
            r.brightShelf.Reset();
            r.brHp.Set(kBrHpHz, fs); r.brHp2.Set(kBrHp2Hz, fs); r.brLp1.Set(kBrLp1Hz, fs); r.brLp2.Set(kBrLp2Hz, fs);
            r.brEnv.Set(800.0f, fs); r.brSlow.Set(4.0f, fs);
            r.brHp.lp.y = r.brHp2.lp.y = r.brLp1.y = r.brLp2.y = r.brEnv.y = r.brSlow.y = 0;
        }
        r.remix.Init(r.net == &exh && !voiceExh.Empty() ? &voiceExh : nullptr, fs);
    }
    {
        // The roughness band's rms out of unit-rms noise, measured on the filters themselves (a fixed sequence).
        es::ac::HighPass hp, hp2; es::ac::LowPass l1, l2;
        hp.Set(kBrHpHz, fs); hp2.Set(kBrHp2Hz, fs); l1.Set(kBrLp1Hz, fs); l2.Set(kBrLp2Hz, fs);
        es::ac::Rng g;
        double sum = 0;
        const int warm = 2000, len = 48000;
        for (int i = 0; i < warm + len; ++i) {
            const float y = l2.Run(l1.Run(hp2.Run(hp.Run(g.Gauss()))));
            if (i >= warm) sum += (double)y * y;
        }
        brRasp = std::max(P.outsideExhaustRasp, 0.0f) / (float)std::sqrt(std::max(sum / len, 1e-12));
    }
    remixCab.Init(voiceCab.Empty() ? nullptr : &voiceCab, fs);
    voiced = !voiceExh.Empty() || !voiceCab.Empty();
    blockPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
    castPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
    structure.Init(P, geom, fs);
    gearPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
    for (Emitter& e : roadPath) e.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
    tyres.Build(fs, paPerFs, rng.s ^ 0x68bc21ebu);   // their own draws
    bangs.clear();
    bangs.reserve(16);   // AddBang holds at most 16: no allocation on the audio thread
    offset = std::max(nearest, 0.3f) / kCAir * fs - 1.0f;

    // The point sources, in the vehicle frame. A single exhaust outlet without an axis points along tailDirection.
    srcs.clear();
    int exhOpen = 0;
    for (const Node& nd : exh.Nodes()) exhOpen += nd.kind == NodeKind::Open;
    outletFlowPrev = 0;
    outletSharePerMouth = P.afterfireOutletShare / std::max(exhOpen, 1);
    outletGain = std::pow(10.0f, P.afterfireOutletDb / 20.0f);
    crackEnv = 0;
    crackDecay = std::exp(-1000.0f / (P.afterfireCrackMs * fs));
    const float crackTop = std::min(1.6f * P.afterfireCrackHz, 0.4f * fs);
    crackHp.Set(0.5f * P.afterfireCrackHz, fs); crackLp.Set(crackTop, fs); crackLp2.Set(crackTop, fs);
    crackHp.lp.y = crackLp.y = crackLp2.y = 0;
    crackNorm = std::sqrt(2.0f * fs / (kPi * crackTop));   // about unit rms whatever the band
    for (size_t radIdx = 0; radIdx < rad.size(); ++radIdx) {
        Radiator& r = rad[radIdx];
        const Node& nd = r.net->Nodes()[r.node];
        Source s;
        s.e = &r.path; s.x = nd.x; s.y = nd.y; s.z = nd.z;
        s.outsideGain = r.net == &intk ? intakeExtGain : 1.0f;
        s.bay = r.net == &intk;
        s.radius = 0.5f * r.net->Pipes()[nd.pipes[0]].diam;
        const bool exhSide = r.net == &exh;
        if (nd.hasAxis) { s.beam = true; s.ax = nd.ax; s.ay = nd.ay; s.az = nd.az; }
        else if (r.net == &exh && exhOpen == 1) {
            const float a = P.tailDirection * kPi / 180.0f;
            s.beam = true; s.ax = std::cos(a); s.ay = std::sin(a); s.az = 0;
        }
        // An intake mouth without an axis beams forwards, like the open pipe it is.
        if (!exhSide && !s.beam) { s.beam = true; s.ax = 1; s.ay = 0; s.az = 0; }
        if (exhSide) s.exhRadIdx = (int)radIdx;
        srcs.push_back(s);
        if (r.bright) {   // the same open end, its top end for the outside only
            s.e = &r.brightPath; s.cabin = false; s.carField = false;
            srcs.push_back(s);
        }
    }
    {
        Source s;
        s.e = &blockPath; s.x = P.engineX; s.y = 0; s.z = P.engineZ;
        s.outsideGain = std::pow(10.0f, P.blockRadiationDb / 20.0f);
        s.bay = true;
        srcs.push_back(s);
        Source metal = s;
        metal.outsideGain = 1;
        metal.e = &castPath; metal.cabin = false;
        srcs.push_back(metal);
        for (int i = 0; i < walls.Groups(); ++i) {
            const auto& at = walls.Position(i);
            Source wall = s;
            wall.outsideGain = 1.0f;
            wallPath[i].Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            wall.e = &wallPath[i]; wall.x = (float)at.x; wall.y = (float)at.y; wall.z = (float)at.z;
            wall.bay = std::fabs(wall.x - P.engineX) <= 0.7f;   // further back it hangs under the floor
            srcs.push_back(wall);
        }
        s.outsideGain = 1.0f;
        s.e = &gearPath; s.x = P.gearboxX; s.y = 0; s.z = P.engineZ - 0.1f;
        srcs.push_back(s);
        s.cabin = false;
        s.bay = false;
        s.outsideGain = std::pow(10.0f, P.outsideRoadDb / 20.0f);   // the airborne part the roadside hears
        for (int a = 0; a < 2; ++a) {   // each axle's two tyres as one source on the centreline
            s.e = &roadPath[a]; s.x = wheelX[a]; s.y = 0; s.z = kRoadZ;
            srcs.push_back(s);
        }
        s.cabin = true;
        s.outsideGain = 1;
        // Ancillaries: radiator fan up front, diff cooler fan and fuel pumps under the floor.
        const float pos[3][3] = {{P.fanX, 0, 0.5f}, {P.diffFanX, P.diffFanY, 0.3f}, {P.fuelPumpX, P.fuelPumpY, 0.2f}};
        const float gain[3] = {P.fanGain, P.diffFanGain, P.fuelPumpGain};
        for (int i = 0; i < 3; ++i) {
            if (!(gain[i] > 0) || !(P.ancillaryPa > 0)) continue;
            ancPath[i].Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            s.e = &ancPath[i]; s.x = pos[i][0]; s.y = pos[i][1]; s.z = pos[i][2];
            s.bay = i == 0;   // the radiator fan; the diff fan and the pumps hang under the floor
            srcs.push_back(s);
        }
        turboSrc = (P.turbo && (shaft || P.turboHousingPa > 0 || P.bypassPa > 0 || P.surgePa > 0 || P.wastegatePa > 0)) ||
                   twinBlowerSound || (blower && (P.superchargerHousingPa > 0 || P.superchargerGearPa > 0));
        if (turboSrc) {
            turboPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            s.e = &turboPath; s.x = P.turboX; s.y = P.turboY; s.z = P.turboZ;
            if (turboPosition && std::max({std::abs(turboPosition->x), std::abs(turboPosition->y), std::abs(turboPosition->z)}) <= 100) {
                s.x = (float)turboPosition->x; s.y = (float)turboPosition->y; s.z = (float)turboPosition->z;
            }
            if (Twin()) { twinY = std::fabs(s.y); s.y = 0; }   // one on each side, heard as a pair
            s.bay = true;
            s.outsideGain = std::pow(10.0f, P.turboRadiationDb / 20.0f);   // exterior paths only, as the intake's
            srcs.push_back(s);
        }
        // The chirps leave through the compressor's inlet and the airbox: with the first intake mouth's place and body
        // screening, at surgePa outside. No cabin recording has them, so the cabin gets none.
        chirpSrc = turboSrc && P.turbo && !shaft && P.surgePa > 0 && P.surgeHz > 0;
        for (size_t i = 0; chirpSrc && i < rad.size(); ++i) {
            if (rad[i].net != &intk) continue;
            chirpPath.Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            Source c;
            for (const Source& o : srcs) if (o.e == &rad[i].path) c = o;
            c.e = &chirpPath; c.outsideGain = 1; c.cabin = c.carField = false;
            srcs.push_back(c);
            break;
        }
        // The brakes, at each axle's discs (both wheels as one source on the centreline).
        s.bay = false; s.outsideGain = 1; s.cabin = true;
        for (int a = 0; a < 2; ++a) {
            brakePath[a].Init(fs, kMaxPathM + 20.0f, kSrcPaths);
            s.e = &brakePath[a]; s.x = wheelX[a]; s.y = 0; s.z = brakeZ;
            srcs.push_back(s);
        }
    }
    Propagate();
    fanBP.Set(900, 0.7f, fs); diffFanBP.Set(1600, 0.8f, fs); pumpBP.Set(2500, 1.5f, fs);
    fanWobble.Set(3, fs);
    bovBP.Set(2800, 1.2f, fs);
    wgBP.Set(1800, 0.7f, fs); wgBP2.Set(4200, 0.9f, fs); surgeBP.Set(1100, 1.0f, fs);
    vibHp.Set(60, fs); vibLp.Set(2000, fs);

    // Cabin entries, the cabin box and the receivers' defaults (vehicle frame).
    const float L2 = P.cabinLength, W2 = P.cabinWidth, H2 = P.cabinHeight;
    cabBox[0] = cabinFrontX; cabBox[1] = cabinFrontX - L2;
    cabBox[2] = 0.5f * W2; cabBox[3] = -0.5f * W2;
    cabBox[4] = cabinFloorZ; cabBox[5] = cabinFloorZ + H2;
    const float defEntry[3][3] = {{cabBox[0], 0, cabinFloorZ + 0.35f},             // firewall, below the dash
                                  {cabBox[1] + 0.3f, 0, cabinFloorZ},               // floor / rear body
                                  {std::min(std::max(P.gearboxX, cabBox[1]), cabBox[0]), 0, cabinFloorZ + 0.1f}};   // tunnel
    const std::vector<float>* given[3] = {&P.firewallEntry, &P.floorEntry, &P.tunnelEntry};
    const float head[3] = {0, P.driverY, P.headHeight};
    for (int e = 0; e < 3; ++e) {
        for (int k = 0; k < 3; ++k) entryPos[e][k] = given[e]->size() == 3 ? (*given[e])[k] : defEntry[e][k];
        float dx = entryPos[e][0] - head[0], dy = entryPos[e][1] - head[1], dz = entryPos[e][2] - head[2];
        entryRef[e] = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.1f);
        entry[e].Init(fs, 12.0f, 2 * 2 * kImages);
    }
    // Source -> entry paths: delays from the geometry; weights keeping each source's power in the cabin as fitted (its
    // pressure at the head through one body), split over the entries by panel share / distance^2. The power split keeps
    // the level where the entries' paths no longer add coherently (above a few hundred Hz); below, the cabin is one
    // pressure chamber, driven as before by the pressure outside the body at the head (kHead).
    float minEntry = 1e9f;
    for (const Source& sr : srcs)
        for (int e = 0; e < 3; ++e) {
            float dx = sr.x - entryPos[e][0], dy = sr.y - entryPos[e][1], dz = sr.z - entryPos[e][2];
            minEntry = std::min(minEntry, std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.1f));
        }
    entryOffset = std::max(minEntry / kCAir * fs - 1.0f, 0.0f);
    const float cabinExhaustGain = std::pow(10.0f, P.cabinExhaustDb / 20.0f);
    for (const Source& sr : srcs) {
        float d[3], sum = 0;
        for (int e = 0; e < 3; ++e) {
            float dx = sr.x - entryPos[e][0], dy = sr.y - entryPos[e][1], dz = sr.z - entryPos[e][2];
            d[e] = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.1f);
            sum += kEntryShare[e] / (d[e] * d[e]);
        }
        float hx = sr.x - head[0], hy = sr.y - head[1], hz = sr.z - head[2];
        float dHead = std::max(std::sqrt(hx * hx + hy * hy + hz * hz), 0.3f);
        const float cabinGain = sr.cabin ? (sr.exhRadIdx >= 0 ? cabinExhaustGain : 1.0f) : 0.0f;
        for (int e = 0; e < 3; ++e)
            sr.e->Aim(kEntry0 + e, d[e] / kCAir * fs - entryOffset,
                      cabinGain * (std::sqrt(kEntryShare[e] / (d[e] * d[e]) / sum) / dHead), 0, true);
        sr.e->Aim(kHead, dHead / kCAir * fs - offset, cabinGain / dHead, 0, true);
        // The outdoor field around the car: from the source to the car's middle, no spreading (the field's level is set
        // by outsideReverbM), car-local.
        float cx = sr.x, cy = sr.y, cz = sr.z - 1.0f;
        sr.e->Aim(kCarFeed, std::sqrt(cx * cx + cy * cy + cz * cz) / kCAir * fs - offset, sr.carField ? 1.0f : 0.0f, 0, true);
    }
    // Early reflections: each entry mirrored in the six walls (spreading by the image's distance). Per entry they are
    // normalised to unit power against that entry's direct sound at the driver's head (the walls' reflectance is in
    // that normalisation), so whichever entry a source comes through, the mix gives them cabinEarlyShare of the
    // reverberant energy and enabling them adds no level of its own.
    {
        float minCab = 1e9f;
        for (int e = 0; e < 3; ++e) {
            double eSum = 0;
            for (int i = 1; i < kImages; ++i) {
                float im[3] = {entryPos[e][0], entryPos[e][1], entryPos[e][2]};
                int axis = (i - 1) / 2;
                im[axis] = 2.0f * cabBox[i - 1] - im[axis];
                float dx = im[0] - head[0], dy = im[1] - head[1], dz = im[2] - head[2];
                float di = std::sqrt(dx * dx + dy * dy + dz * dz);
                float self = std::fabs(im[axis] - entryPos[e][axis]);
                if (self < 0.05f) continue;   // the entry sits on this wall: its image is the entry itself
                eSum += (double)entryRef[e] * entryRef[e] / (di * di);
            }
            earlyNorm[e] = eSum > 0 ? (float)(1.0 / std::sqrt(eSum)) : 0.0f;
        }
        for (int e = 0; e < 3; ++e) minCab = std::min(minCab, entryRef[e]);
        cabOffset = std::max(std::min(minCab, 0.3f) / kCAir * fs - 1.0f, 0.0f);
    }
    rcvPrimed[0] = rcvPrimed[1] = false;
    AimCabin(0);
    poses.Init(kPoseHistory);
    cutN = std::max(1, (int)std::lround(kCutS * fs));
    rcvN = std::max(1, (int)std::lround(kRoleFadeS * fs));
    Listener(0, true);
    ok = true;
}

namespace { es::Pose Mount(const es::Preset& P, es::ListenerRole r); }

// The simulated field round the car, for the sources as they stand.
void Engine::State::Propagate()
{
    const CarBody body = CarBody::Of(P);
    std::vector<Radiation::Place> places;
    for (Source& s : srcs) {
        Radiation::Place at{{s.x, s.y, s.z}, {0, 0, -1}, true, false};
        if (s.exhRadIdx >= 0) { at.fitted = false; at.out = s.beam ? es::Vec3{s.ax, s.ay, s.az} : es::Vec3{-1, 0, 0}; }
        else if (std::any_of(std::begin(wallPath), std::end(wallPath), [&](const Emitter& e) { return &e == s.e; })) at.fitted = false;
        else if (s.e == &castPath) { at.fitted = false; if (!body.rearEngine) at.out = body.BayOut(s.x); }
        else if (s.e == &roadPath[0] || s.e == &roadPath[1]) { at.at.y = wheelY; at.out = {0, 1, 0}; at.pair = true; }
        else if (s.e == &brakePath[0] || s.e == &brakePath[1]) { at.at.y = body.side - 0.28; at.out = {0, 1, 0}; at.pair = true; }
        else if (s.e == &turboPath && twinY > 0) { at.at.y = twinY; at.out = {0, 1, 0}; at.pair = true; }
        else if (s.bay && !body.rearEngine) at.out = body.BayOut(s.x);
        const auto found = std::find(places.begin(), places.end(), at);
        s.place = (int)(found - places.begin());
        if (found == places.end()) places.push_back(at);
    }
    field = Radiation::Of(body, places, Mount(P, es::ListenerRole::Bonnet).p, Mount(P, es::ListenerRole::Bumper).p);
}

// Legacy exterior receiver (no camera frame): paths from each point source to the outside listener's two mics (the
// chase camera behind the car unless the input places one, relative to the car) and the outdoor field's feed: delay
// r / c less the offset, gain 1 / r, reached over the next n samples or at once (snap: a new preset, a camera cut).
// Then the road layer's spreading at the head.
void Engine::State::Listener(int n, bool snap)
{
    float lx = -P.cameraDistance, ly = 0, lz = P.cameraHeight, yaw = 0;
    if (in.listenerSet) { lx = in.listenerX; ly = in.listenerY; lz = in.listenerZ; yaw = in.listenerYawDeg * kPi / 180.0f; }
    // The mics sit on the listener's left-right axis, the left one left of where it faces.
    float ax = -std::sin(yaw) * 0.5f * micSpacing, ay = std::cos(yaw) * 0.5f * micSpacing;
    const int tap[3] = {kExtL, kExtR, kFeed};
    const float at[3][3] = {{lx + ax, ly + ay, lz}, {lx - ax, ly - ay, lz}, {lx, ly, lz}};
    // Each mic's axis in the horizontal plane (left one turned left); a mono pair (no spacing) has no pattern.
    const float aim0 = kMicAimDeg * kPi / 180.0f, front = kMicOmni + (1.0f - kMicOmni) * std::cos(aim0);
    const float axis[2][2] = {{std::cos(yaw + aim0), std::sin(yaw + aim0)}, {std::cos(yaw - aim0), std::sin(yaw - aim0)}};
    const bool pattern = micSpacing > 1e-4f;
    // listenerNearer: the outside mics' spreading as if the path past kNearFromM were that share as long. A listener
    // within kNearFromM of a source (chase, bumper, bonnet cameras) hears it as it is.
    const float nearer = in.listenerSet ? std::min(std::max(in.listenerNearer, 0.1f), 1.0f) : 1.0f;
    auto heard = [&](float d) { return d <= kNearFromM ? d : kNearFromM + nearer * (d - kNearFromM); };
    for (Source& sr : srcs) {
        const auto tone = field->Towards(sr.place, {lx, ly, lz});
        sr.e->Tone(kExtL, tone, snap); sr.e->Tone(kExtR, tone, snap);
        sr.e->Tone(kFeed, field->Of(sr.place).mean, snap);
    }
    for (Source& sr : srcs)
        for (int k = 0; k < 3; ++k) {
            float dx = sr.x - at[k][0], dy = sr.y - at[k][1], dz = sr.z - at[k][2];
            float d = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.3f);
            const float ux = -dx / d, uy = -dy / d, uz = -dz / d;   // source -> listener
            float g = sr.outsideGain * (k < 2 ? JetFlowGain(sr, sr.ax, sr.ay, sr.az, ux, uy, uz) / heard(d) : FieldFall(d));   // the field's feed takes the delay, not the spreading
            float hd = std::sqrt(dx * dx + dy * dy);
            if (k < 2 && pattern && hd > 1e-3f)
                g *= (kMicOmni + (1.0f - kMicOmni) * (dx * axis[k][0] + dy * axis[k][1]) / hd) / front;
            sr.e->Aim(tap[k], d / kCAir * fs - offset, g, n, snap);
            // The open end's beaming, as on the world receivers.
            float beamHz = 0;
            if (k < 2 && sr.beam) {
                const float cosT = ux * sr.ax + uy * sr.ay + uz * sr.az;
                const float sinT = std::sqrt(std::max(0.0f, 1.0f - cosT * cosT));
                const float sEff = cosT >= 0 ? sinT : 1.0f - 0.6f * cosT;
                beamHz = 1.6f * kCAir / (2.0f * kPi * sr.radius * std::max(sEff, 1e-3f));
            }
            sr.e->Filter(tap[k], 0, 0); sr.e->Filter(tap[k], 1, beamHz);
            if (snap) sr.e->ResetFilters(tap[k]);
        }
    // At the head: the wheels' own distances, and the wind over the body around it (~1 m away).
    rollGeoIn = 0;
    for (float wx : wheelX)
        for (float wy : {wheelY, -wheelY}) {
            float d2 = wx * wx + (wy - P.driverY) * (wy - P.driverY) + P.headHeight * P.headHeight;
            rollGeoIn += 0.25f * kRhoAir * kCAir / (2.0f * kPi * d2);
        }
    windGeoIn = kRhoAir * kCAir / (2.0f * kPi);
}

namespace {
// The preset's mount for a role, in the vehicle frame: position and orientation (yaw only: the mounts face forward;
// the chase mount looks forward along the car from behind it).
es::Pose Mount(const es::Preset& P, es::ListenerRole r)
{
    auto v = [](const std::vector<float>& x, float a, float b, float c) {
        return x.size() == 3 ? es::Vec3(x[0], x[1], x[2]) : es::Vec3(a, b, c);
    };
    es::Pose m;
    switch (r) {
    case es::ListenerRole::Driver: m.p = es::Vec3(0, P.driverY, P.headHeight); break;
    case es::ListenerRole::Backseat: m.p = v(P.backseatMic, -0.9f, 0.0f, 1.1f); break;
    case es::ListenerRole::Bonnet: m.p = v(P.bonnetMic, 1.6f, 0.0f, 1.15f); break;
    case es::ListenerRole::Bumper: m.p = v(P.bumperMic, 2.4f, 0.0f, 0.45f); break;
    default: m.p = es::Vec3(-P.cameraDistance, 0, P.cameraHeight); break;
    }
    return m;
}
bool ExteriorRole(es::ListenerRole r)
{
    return r == es::ListenerRole::Exterior || r == es::ListenerRole::Bonnet || r == es::ListenerRole::Bumper;
}
}

// World-space exterior receiver (a camera frame is in): every source over its true flight time, t_e = t_r - |x_m(t_r) -
// x_s(t_e)| / c with the source carried by the car's pose at emission, solved by fixed-point iteration from the last
// delay at the end of the next control interval; the delays ramp through the interval, so the Doppler comes from
// reading the moving delay alone, whichever of the car and the camera moves. Spreading 1 / r once at reception, air absorption over r (ISO 9613-1 at 20 C / 70% RH
// as a one-pole: ExtPath's), the outlet's beaming at the angle at emission, the mics' pattern at reception, a ground
// image when a road plane is known, the 380-400 m fade. A cut (new cut generation, or the role moving between exterior
// mounts) copies the paths to the old set and snaps the new ones: both read the same history at different delays and
// a raised-cosine fade over kCutS takes the old out (never a swept pitch). Another cut during the fade starts a new
// one from whichever path is louder (bounded: one old set).
void Engine::State::AimWorld(int n, bool snap)
{
    const double tr = clock + (double)n / fs;
    es::ListenerRole r = es::ListenerRole::Unknown;
    uint32_t cut = 0;
    bool fromMount;
    es::Pose mic = poses.Mic(tr, &r, &cut, &fromMount);
    const es::CameraFrame& newest = poses.Newest();
    const es::Pose carNow = poses.Car(tr);
    if (fromMount) mic = es::Pose{carNow.ToWorld(Mount(P, r).p), carNow.q * Mount(P, r).q};
    if (!ExteriorRole(r)) {   // a cabin role: the exterior receiver stays at the chase mount (heard only in a fade)
        const es::Pose m = Mount(P, es::ListenerRole::Exterior);
        mic = es::Pose{carNow.ToWorld(m.p), carNow.q * m.q};
    }
    const bool newCut = worldPrimed && (cut != cutGen || (ExteriorRole(r) && fromMount != worldFromMount) || (r != role && (ExteriorRole(r) || ExteriorRole(role))));
    if (newCut) {
        ++cuts;
        camAgc.OnCut();
        // The louder of the two paths becomes the old one: at most one old set, whatever the cut rate.
        if (cutLeft <= 0 || wOld < 0.5f) {
            for (Source& sr : srcs) {
                sr.e->CopyTap(kExtL, kOldL); sr.e->CopyTap(kExtR, kOldR);
                sr.e->CopyTap(kGndL, kOldGndL); sr.e->CopyTap(kGndR, kOldGndR); sr.e->CopyTap(kFeed, kOldFeed);
            }
            roleOld = role;
        }
        cutLeft = cutN;
        wOld = 1.0f;
        snap = true;
    }
    worldFromMount = fromMount;
    cutGen = cut;
    role = r;
    if (!worldPrimed) snap = true;
    worldPrimed = true;

    const es::Vec3 ml = mic.q.Left(), mf = mic.q.Forward(), mu = mic.q.Up();
    const es::Vec3 ear[2] = {mic.p + ml * (0.5 * micSpacing), mic.p - ml * (0.5 * micSpacing)};
    // Each mic's axis (left one turned left about the mic's up), a sub-cardioid; a mono pair has no pattern.
    const float aim0 = kMicAimDeg * kPi / 180.0f, front = kMicOmni + (1.0f - kMicOmni) * std::cos(aim0);
    const es::Vec3 axis[2] = {mf * std::cos(aim0) + ml * std::sin(aim0), mf * std::cos(aim0) - ml * std::sin(aim0)};
    const bool pattern = micSpacing > 1e-4f;
    const bool ground = P.groundReflection > 0 && newest.groundValid;
    const double gz = newest.groundZ;
    // listenerNearer (the plugin's legacy replay profile, ReplayAcoustics = 0): the spreading as if each path past
    // kNearFromM were that share as long; the flight time (and so the Doppler) stays true. 1 = physical.
    const float nearer = std::min(std::max(in.listenerNearer, 0.1f), 1.0f);
    auto heard = [&](float d) { return d <= kNearFromM ? d : kNearFromM + nearer * (d - kNearFromM); };
    micDist = (float)(mic.p - carNow.p).Norm();
    const bool placedExterior = r == es::ListenerRole::Exterior && !fromMount;
    const float macroDistGain = MacroDistanceGain(micDist, placedExterior);
    bool anyInRange = false;
    for (Source& sr : srcs) {
        {
            const auto tone = r == es::ListenerRole::Bonnet ? field->Of(sr.place).mount[0] : r == es::ListenerRole::Bumper ? field->Of(sr.place).mount[1]
                                                            : field->Towards(sr.place, carNow.ToLocal(mic.p));
            for (int t : {kExtL, kExtR, kGndL, kGndR}) sr.e->Tone(t, tone, snap);
            sr.e->Tone(kFeed, field->Of(sr.place).mean, snap);
        }
        const es::Vec3 local(sr.x, sr.y, sr.z);
        for (int k = 0; k < 3; ++k) {   // left, right, the field's feed (the mic pair's centre)
            const es::Vec3& at = k < 2 ? ear[k] : mic.p;
            const int tap = k == 0 ? kExtL : k == 1 ? kExtR : kFeed;
            double d = snap ? 0.0 : sr.e->Delay(tap) / fs;
            es::Pose car;
            es::Vec3 xs;
            for (int it = 0; it < 6; ++it) {
                car = poses.Car(tr - d);
                xs = car.ToWorld(local);
                double dn = (at - xs).Norm() / kCAir;
                bool conv = std::fabs(dn - d) < 1e-7;
                d = dn;
                if (conv) break;
            }
            const es::Vec3 rv = at - xs;
            const float rr = (float)std::max(rv.Norm(), 0.3);
            const float fade = std::min(std::max((kMaxPathM - rr) / (kMaxPathM - kFadeFromM), 0.0f), 1.0f);
            if (fade > 0) anyInRange = true;
            const es::Vec3 ax = sr.beam ? car.q.Rotate(es::Vec3(sr.ax, sr.ay, sr.az)) : es::Vec3();
            const float rn = (float)std::max(rv.Norm(), 1e-6);
            const float ux = (float)rv.x / rn, uy = (float)rv.y / rn, uz = (float)rv.z / rn;
            const float shadow = k < 2 ? JetFlowGain(sr, (float)ax.x, (float)ax.y, (float)ax.z, ux, uy, uz) : 1.0f;
            const float extGain = sr.outsideGain;
            float g = extGain * shadow * fade * (k == 2 ? FieldFall(rr) : macroDistGain / heard(rr));
            if (k < 2 && pattern) {
                const es::Vec3 toSrc = xs - at;
                g *= (kMicOmni + (1.0f - kMicOmni) * (float)(toSrc.Dot(axis[k]) / std::max(toSrc.Norm(), 1e-6))) / front;
            }
            const float delay = std::min((float)(d * fs), sr.e->MaxDelay());
            sr.e->Aim(tap, delay, g, n, snap);
            if (snap) sr.e->ResetFilters(tap);
            // Air absorption: a one-pole whose loss ~ (f / fc)^2 grows with r: fc = 49100 / sqrt(r) Hz.
            const float airHz = 49100.0f / std::sqrt(rr);
            sr.e->Filter(tap, 0, k < 2 ? airHz : 0.0f);
            // The outlet's beaming (2 J1(x) / x, x = ka sin(theta), as a one-pole at ka sin ~ 1.6; more towards the back).
            float beamHz = 0;
            if (k < 2 && sr.beam) {
                float cosT = (float)(ax.Dot(rv) / std::max(rv.Norm(), 1e-6));
                float sinT = std::sqrt(std::max(0.0f, 1.0f - cosT * cosT));
                float sEff = cosT >= 0 ? sinT : 1.0f - 0.6f * cosT;
                beamHz = 1.6f * kCAir / (2.0f * kPi * sr.radius * std::max(sEff, 1e-3f));
            }
            sr.e->Filter(tap, 1, beamHz);
            if (k < 2) {   // the ground image: mirrored across the road plane, rough ground coherent only up to fCoh
                const int gt = k == 0 ? kGndL : kGndR;
                if (!ground) { sr.e->Mute(gt); continue; }
                es::Vec3 im = xs;
                im.z = 2.0 * gz - im.z;
                const float ri = (float)std::max((at - im).Norm(), 0.3);
                float gi = P.groundReflection * extGain * fade * macroDistGain / heard(ri);
                if (pattern) {
                    const es::Vec3 toIm = im - at;
                    gi *= (kMicOmni + (1.0f - kMicOmni) * (float)(toIm.Dot(axis[k]) / std::max(toIm.Norm(), 1e-6))) / front;
                }
                sr.e->Aim(gt, std::min(ri / kCAir * fs, sr.e->MaxDelay()), gi, n, snap);
                if (snap) sr.e->ResetFilters(gt);
                const float fCoh = kCAir / (2.0f * kPi) * std::sqrt(39100.0f / rr);
                sr.e->Filter(gt, 0, std::min(fCoh, 49100.0f / std::sqrt(ri)));
                sr.e->Filter(gt, 1, beamHz);
            }
        }
    }
    (void)mu;
    outOfRange = !anyInRange;
}

// The cabin receivers' paths from the three entries: the driver's two ears (head at the seat, turned as the cockpit
// camera looks; head shadow and level difference on the far ear, ExtPath's model, no second geometric delay) and the
// backseat's stereo mic (sub-cardioids, as outside). Direct path and six first-order reflections per entry and point.
void Engine::State::AimCabin(int n)
{
    const double tr = clock + (double)n / fs;
    es::ListenerRole active = es::ListenerRole::Unknown;
    es::Pose mic, car;
    bool fromMount = true;
    if (world && !poses.Empty()) {
        mic = poses.Mic(tr, &active, nullptr, &fromMount);
        car = poses.Car(tr);
    }
    const float width = std::min(std::max(P.stereoWidth, 0.0f), 1.0f);
    const float aim0 = kMicAimDeg * kPi / 180.0f, front = kMicOmni + (1.0f - kMicOmni) * std::cos(aim0);
    for (int r = 0; r < 2; ++r) {
        const auto cabinRole = r == 0 ? es::ListenerRole::Driver : es::ListenerRole::Backseat;
        // Keep the outgoing receiver in place while its role fades away.
        if (world && active != cabinRole && rcvPrimed[r] && n > 0) continue;
        es::Pose local = Mount(P, cabinRole);
        if (active == cabinRole && !fromMount) {
            const es::Vec3 center = car.ToLocal(mic.p);
            if (center.Finite() && center.Norm() < 5) local.p = center;
            local.q = car.q.Conj() * mic.q;
        }
        auto delta = [](const float old[3], const es::Vec3& v) {
            return (v - es::Vec3(old[0], old[1], old[2])).Norm();
        };
        auto store = [](float dst[3], const es::Vec3& v) {
            dst[0] = (float)v.x; dst[1] = (float)v.y; dst[2] = (float)v.z;
        };
        const es::Vec3 left = local.q.Left(), forward = local.q.Forward();
        const double moved = std::max({delta(rcvC[r], local.p), delta(rcvL[r], left), delta(rcvF[r], forward)});
        if (rcvPrimed[r] && n > 0 && moved <= 1e-3) continue;
        store(rcvC[r], local.p);
        store(rcvL[r], left);
        store(rcvF[r], forward);
        const bool snap = !rcvPrimed[r] || n <= 0 || moved >= 0.5;
        rcvPrimed[r] = true;
        const float* C = rcvC[r];
        const float* Lx = rcvL[r];
        const float* F = rcvF[r];
        for (int pt = 0; pt < 2; ++pt) {
            const float side = pt == 0 ? 0.5f : -0.5f;
            const float P3[3] = {C[0] + Lx[0] * side * micSpacing, C[1] + Lx[1] * side * micSpacing, C[2] + Lx[2] * side * micSpacing};
            // The backseat mic's axis: forward turned towards its side.
            float ax[3] = {F[0] * std::cos(aim0) + Lx[0] * std::sin(aim0) * (pt == 0 ? 1 : -1),
                           F[1] * std::cos(aim0) + Lx[1] * std::sin(aim0) * (pt == 0 ? 1 : -1),
                           F[2] * std::cos(aim0) + Lx[2] * std::sin(aim0) * (pt == 0 ? 1 : -1)};
            for (int e = 0; e < 3; ++e)
                for (int i = 0; i < kImages; ++i) {
                    const int tap = (r * 2 + pt) * kImages + i;
                    float im[3] = {entryPos[e][0], entryPos[e][1], entryPos[e][2]};
                    float g0 = 1.0f;
                    if (i > 0) {
                        int axis = (i - 1) / 2;
                        float was = im[axis];
                        im[axis] = 2.0f * cabBox[i - 1] - im[axis];
                        if (std::fabs(im[axis] - was) < 0.05f) { entry[e].Mute(tap); continue; }
                        g0 = earlyNorm[e];
                    }
                    float dx = im[0] - P3[0], dy = im[1] - P3[1], dz = im[2] - P3[2];
                    float d = std::max(std::sqrt(dx * dx + dy * dy + dz * dz), 0.05f);
                    float g = g0 * entryRef[e] / d;
                    float shadowHz = 0;
                    // Direction from the receiver's centre (head shadow, mic pattern).
                    float cx = im[0] - C[0], cy = im[1] - C[1], cz = im[2] - C[2];
                    float cn = std::max(std::sqrt(cx * cx + cy * cy + cz * cz), 1e-3f);
                    float sn = (cx * Lx[0] + cy * Lx[1] + cz * Lx[2]) / cn;   // + = on the left
                    float cf = (cx * F[0] + cy * F[1] + cz * F[2]) / cn;
                    if (r == 0) {
                        float s = std::fabs(sn) * width;
                        bool near = (pt == 0) == (sn > 0);
                        g *= near ? 1.0f + 0.15f * s : 1.0f - 0.15f * s;
                        float cut = near ? 20000.0f : 20000.0f / (1.0f + 10.0f * s);
                        if (cf < 0) cut = std::min(cut, 20000.0f + (9000.0f - 20000.0f) * std::min(-cf * width, 1.0f));
                        shadowHz = cut;
                    } else if (micSpacing > 1e-4f) {
                        float c = (cx * ax[0] + cy * ax[1] + cz * ax[2]) / cn;
                        g *= (kMicOmni + (1.0f - kMicOmni) * c) / front;
                    }
                    entry[e].Aim(tap, d / kCAir * fs - cabOffset, g, n, snap);
                    entry[e].Filter(tap, 0, shadowHz);
                }
        }
    }
}

// Which receiver plays: the camera's role, or with no camera (or an Unknown role) the interior mix. A change fades over
// kRoleFadeS (raised cosine), from wherever the weights are.
void Engine::State::UpdateReceivers()
{
    float to[3];
    const float m = std::min(std::max(mix < 0 ? P.interiorMix : mix, 0.0f), 1.0f);
    if (!world || role == es::ListenerRole::Unknown) { to[0] = 1.0f - m; to[1] = m; to[2] = 0; }
    else {
        to[0] = ExteriorRole(role) ? 1.0f : 0.0f;
        to[1] = role == es::ListenerRole::Driver ? 1.0f : 0.0f;
        to[2] = role == es::ListenerRole::Backseat ? 1.0f : 0.0f;
    }
    const bool legacyMix = !world || role == es::ListenerRole::Unknown;
    if (legacyMix && rcvLeft <= 0) {   // the interior mix follows the caller at once, as before
        for (int i = 0; i < 3; ++i) rcvW[i] = rcvFrom[i] = rcvTo[i] = to[i];
        return;
    }
    if (to[0] != rcvTo[0] || to[1] != rcvTo[1] || to[2] != rcvTo[2]) {
        for (int i = 0; i < 3; ++i) { rcvFrom[i] = rcvW[i]; rcvTo[i] = to[i]; }
        rcvLeft = rcvN;
    }
}

void Engine::State::BeginCycle(int i)
{
    Cylinder& c = cyls[i];
    structure.Redraw(i);
    float idleF = std::min(std::max(1.0f - (rpm - P.idleRpm) / 1500.0f, 0.0f), 1.0f);
    bool als = alsActive || launch;
    bool overrun = thr < 0.03f && rpm > P.idleRpm + 400.0f && !als;  // deceleration fuel cut
    // Thin out firings progressively across the preset's limiter band under load.
    // Staging retains its lighter cut unless the main rev limiter calls for more.
    const float cutShare = std::max(RevLimitShare(), AtLaunchLimit() ? 0.35f : 0.0f);
    const bool limiter = cutShare > 0 && cutRng.Uni() < cutShare * P.limiterCutProb;
    bool skip = als && P.alsCutProb > 0 && cutRng.Uni() < P.alsCutProb;   // anti-lag skip-fire
    bool shift = shiftCut > 0;          // flat upshift: the ignition is cut while the dogs change over
    // Knock control, as an ECU does it per cylinder: back off at once on a knocking cycle, creep back after.
    if (c.fire) c.retard = c.knocked ? std::min(c.retard + kKnockStepDeg, kKnockMaxDeg) : std::max(c.retard - kKnockCreepDeg, 0.0f);
    c.fire = !overrun && !limiter && !skip && !shift;
    if (c.fire) {   // the firing kicks the crank; unloaded gears lose contact and knock back a moment later
        gears.Uni(); gears.Uni();   // the old rattle's draws: the whines keep their sequence
        const float firing = 120.0f / std::max(rpm, 300.0f) / cyls.size();
        for (float& w : rattleWait) w = 1.0f + (0.0005f + firing * rattleRng.Uni() * (0.5f + 0.5f * rattleRng.Uni())) * fs;
    }
    // Afterfire inventory: the cycle that just ended leaves its unburned fuel (a burn that didn't finish) and, if it was
    // cut, its whole charge (ignition cut: fuel and air, the injectors kept going; fuel cut: air only) for the exhaust.
    const float fuelMass = c.mIvc * (1.0f - c.residual) / 14.0f;   // fuel of last cycle's fresh charge, kg
    if (P.afterfireModel == 1 && c.cycles > 0) {
        const float o2PerFuel = 14.0f * 0.232f;   // stoichiometric: oxygen in the air that carried the fuel
        if (c.cutKind == 1) Afterfire(i, false, false, 0.0f, fuelMass * o2PerFuel, "fuel cut (air only)");
        else if (c.cutKind == 2) Afterfire(i, true, false, fuelMass * c.fuel, fuelMass * o2PerFuel, "ignition cut");
        else if (c.xb < 0.999f) Afterfire(i, true, false, fuelMass * c.fuel * (1.0f - c.xb), 0.0f, "late burn");
    }
    c.cutKind = c.fire ? 0 : overrun ? 1 : 2;
    c.started = false;
    c.xb = 0;
    // MBT: half the charge burned 8 deg after TDC (Heywood, ch. 9), from the nominal heat release (both Wiebe
    // stages when there are two) and the mean burn.
    float burn = P.burnDeg * (1.0f + 0.3f * idleF);
    float mbt = BurnHalfDeg(P, burn) - kCa50Deg;
    // Cycle scatter: by default more at idle (idleF); physicalVariation scales it by what makes combustion unsteady:
    // residual gas dilution, a light trapped charge (low load) and low speed (Heywood, ch. 9.4: COV of IMEP).
    float spread = 1.0f + 2.0f * idleF, burnSpread = 1.0f + idleF, chargeSpread = 1.0f;
    if (P.physicalVariation) {
        const float load = std::min(std::max(pManCyc / std::max(kAtm, 1.0f), 0.15f), 2.5f);
        const float dil = 1.0f + 6.0f * std::max(c.residual - 0.06f, 0.0f);
        const float lowLoad = 1.0f + 0.8f * std::max(1.0f - load, 0.0f);
        const float slow = 1.0f + 0.5f * std::min(std::max((2000.0f - rpm) / 1200.0f, 0.0f), 1.0f);
        spread = std::min(dil * lowLoad * slow, 5.0f);
        burnSpread = spread;
        chargeSpread = std::min(dil * lowLoad, 4.0f);
    }
    const float sparkJitter = P.combustionJitterDeg * spread * rng.Gauss();
    c.spark = -(P.octane > 0 ? mbt - c.retard : P.ignitionDeg) + sparkJitter;
    c.burn = burn * std::max(0.4f, 1.0f + P.burnVariance * burnSpread * rng.Gauss());
    float var = P.physicalVariation ? P.cycleVariance * chargeSpread : P.cycleVariance + P.idleVariance * idleF;
    c.fuel = P.cylinderTrim[i] * std::max(0.0f, 1.0f + var * rng.Gauss());
    if (P.dieselIdleFuel > 0) c.fuel *= P.dieselIdleFuel + (1.0f - P.dieselIdleFuel) * std::min(std::max(thr, 0.0f), 1.0f) * std::max(pull, 0.0f);
    // Closer to idle than idleF, and only off the throttle: pulling from low revs burns cleanly.
    const float idleU = std::min(std::max(1.0f - (rpm - P.idleRpm - 100.0f) / 700.0f, 0.0f), 1.0f) * IdleFoot(thr);
    if (idleU > 0) {
        // Idle is uneven: the cylinders share the little air badly, and now and then a charge diluted by residual gas
        // burns late and only partly (Heywood, ch. 9.4). The crank speed follows: a strong cycle pushes it up, a weak
        // one lets it sag, and the idle control hunts slowly around its target.
        float s = std::max(0.2f, 1.0f + P.idleUneven * idleU * idleTrim[i]);
        const float draw = idleRng.Uni(), hunt = idleRng.Gauss(), cycle = idleRng.Gauss();
        if (c.fire && !als && draw < P.idlePartialBurn * idleU) { s *= 0.45f; c.burn *= 1.7f; }
        c.fuel *= s;
        const float step = 120.0f / std::max(rpm, 300.0f) / cyls.size();
        const float aFast = std::min(step / 0.09f, 1.0f), aSlowW = std::min(step / 1.4f, 1.0f);
        idleSlow += -idleSlow * aSlowW + 0.75f * P.idleWander * std::sqrt(2.0f * aSlowW) * hunt;
        const float push = 0.7f * cycle + 0.7f * (s - 1.0f + 0.55f * P.idlePartialBurn * idleU) / 0.25f;   // zero mean
        idleW += (idleSlow - idleW) * aFast + 0.66f * P.idleWander * std::sqrt(2.0f * aFast) * push;
        idleW = std::min(std::max(idleW, -4.0f * P.idleWander), 4.0f * P.idleWander);
    }
    // The heat of a charge's fuel, from last cycle's fresh charge (this one's is not in yet).
    float q = c.mIvc * (1.0f - c.residual) / 14.0f * 44e6f * P.burnEfficiency;
    if (!als) {
        float r = pops.Uni(), heat = 0;
        if (P.afterfireModel == 1) {   // inventory: the probabilities pick events, the inventory sets what burns
            if (overrun && rpm > 3000.0f && r < P.overrunPopProb) Afterfire(i, false, true, 0, 0, "overrun pop");
            else if ((limiter || shift) && r < P.cutBangProb) Afterfire(i, false, true, 0, 0, limiter ? "limiter bang" : "shift bang");
            return;
        }
        if (overrun && rpm > 3000.0f && r < P.overrunPopProb) heat = 0.25f * q;
        else if ((limiter || shift) && r < P.cutBangProb) heat = q;
        if (heat > 0) AddBang(heat, rpm, 0.004f * pops.Uni());
        return;
    }
    c.spark = P.alsIgnitionDeg + sparkJitter;
    c.burn *= 1.6f;
    // The rich excess of every cycle gathers in the manifold until it lights off: a bang burns about one charge's
    // worth, a pop alsPopHeat of one (a third by default); a cut cycle (skip-fire) sends its whole charge, which bangs
    // with cutBangProb.
    float heat = 0, r = pops.Uni(), ms = kBangMs;
    if (P.afterfireModel == 1) {
        // Anti-lag runs rich: ~25% excess fuel per firing reaches the manifold with the bypass air's oxygen.
        if (c.fire) Afterfire(i, true, false, 0.25f * fuelMass * c.fuel, 0.0f, "anti-lag rich excess");
        if (c.fire ? r < P.alsBangProb + P.alsPopProb : r < P.cutBangProb) Afterfire(i, false, true, 0, 0, "anti-lag bang");
        return;
    }
    if (c.fire) {
        if (r < P.alsBangProb) heat = q;
        else if (r < P.alsBangProb + P.alsPopProb) { heat = q * P.alsPopHeat; ms = P.alsPopMs; }
    }
    else if (r < P.cutBangProb) heat = q;
    if (heat > 0) AddBang(heat, rpm, 0.004f * pops.Uni(), ms);
}

// Afterfire inventory (afterfire = inventory). fuelIn: a packet of fuel and oxygen leaves cylinder i for the bang
// node, arriving after the exhaust stroke and the runner. ignite: the per-car probabilities picked an event: it burns
// what is there (limited by fuel and by oxygen, stoichiometric 3.25 kg O2 per kg), if the gas is hot enough.
void Engine::State::Afterfire(int i, bool fuelIn, bool ignite, float fuel, float oxygen, const char* cause)
{
    (void)i;
    if (fuelIn || oxygen > 0) {
        if (nPackets < (int)(sizeof(packets) / sizeof(packets[0]))) {
            Packet& k = packets[nPackets++];
            k.wait = (360.0f + P.evoDeg) / (6.0f * std::max(rpm, 500.0f));
            k.fuel = std::max(fuel, 0.0f);
            k.oxygen = std::max(oxygen, 0.0f);
        } else {   // full: straight into the manifold (bounded, nothing lost)
            invFuel += std::max(fuel, 0.0f); invOxygen += std::max(oxygen, 0.0f);
        }
    }
    if (!ignite || exh.BangNode() < 0) return;
    if (tExit < 750.0f) return;   // too cold to light off
    float burnFuel = std::min(invFuel, invOxygen / 3.25f);
    if (burnFuel <= 1e-9f) return;
    // A manifold light-off can only consume a charge's worth before the pressure wave leaves: a bigger packet (the
    // inventory gathered over a long rich period) leaves the rest for the next event instead of injecting a volume
    // pulse the pipes cannot pass (the Fabia's 15-30 kJ events drove the network to NaN).
    const Cylinder& c = cyls[std::min(std::max(i, 0), (int)cyls.size() - 1)];
    const float maxFuel = std::max(c.mIvc * (1.0f - c.residual) / 14.0f, 1e-9f);   // one charge's fuel
    burnFuel = std::min(burnFuel, maxFuel);
    invFuel = std::max(invFuel - burnFuel, 0.0f);
    invOxygen = std::max(invOxygen - burnFuel * 3.25f, 0.0f);
    const float heat = burnFuel * 44e6f * P.burnEfficiency;
    if (shaft) afHeat += heat;   // counted once: the turbine's inlet energy (shaft model)
    afLastJ = heat;
    ++afEvents;
    afCause = cause;
    AddBang(heat, rpm, 0.004f * pops.Uni());
}

// Packets arrive; what waits is flushed down the pipe by the exhaust flow (and a sustained fuel cut leaves none).
void Engine::State::Inventory(float dtb)
{
    int w = 0;
    for (int k = 0; k < nPackets; ++k) {
        packets[k].wait -= dtb;
        if (packets[k].wait <= 0) { invFuel += packets[k].fuel; invOxygen += packets[k].oxygen; }
        else packets[w++] = packets[k];
    }
    nPackets = w;
    const float flush = std::exp(-dtb / 0.25f);
    invFuel *= flush;
    invOxygen *= flush;
}

// A light-off of heat (J) at the exhaust's bang node: the gas expands by dV = Q (gamma - 1) / (gamma p) at the
// node's mean pressure p, fed in as a volume-velocity pulse once this cycle's gas reaches the manifold (exhaust valve
// opening), plus extra seconds. With the density at the same p, its sound (rho dV) doesn't depend on p.
// A procedural sound source, not an energy balance: there is no unburned-fuel inventory. Under anti-lag a bang
// burns up to a whole charge's worth on top of the charge the cylinder burns (the first try, the physical ~25%
// rich excess, didn't stand out), so its heat is sound-calibrated. It is kept out of the
// exhaust gas temperature on purpose: fed into tExit it heats the gas to ~10000 K and the backflow overheats the
// cylinders. The spool is the prescribed map, not turbine work, so louder bangs don't spool the turbo.
void Engine::State::AddBang(float heat, float atRpm, float extra, float ms)
{
    if (heat <= 0 || exh.BangNode() < 0 || bangs.size() >= 16) return;
    Bang b;
    b.wait = (360.0f + P.evoDeg) / (6.0f * std::max(atRpm, 500.0f)) + extra;
    const float mean = ms * 1e-3f * P.afterfireDurationScale;
    b.dur = mean * (0.7f + 0.6f * pops.Uni());
    // A shorter outlet pulse is louder by the square: a crack keeps a third of the scatter, or some would stand 10 dB over others.
    b.width = 0.35f * (P.afterfireCrack > 0 ? mean + (b.dur - mean) / 3 : b.dur);
    b.dv = heat * (kGamma - 1.0f) / (kGamma * exh.NodePressure(exh.BangNode()));
    bangs.push_back(b);
}

// Control-rate updates every n = ctlN samples (a fixed cadence, not the render block): manifold pressure and the
// gas in the pipes.
void Engine::State::Block(int n)
{
    float dtb = n / fs;
    // Manifold pressure from the throttle: the plate's flow area rises steeply near closed. Turbo cars reach
    // boostPressure (bar absolute) at full throttle once spooled: the preset's spool map (no boost below
    // spoolStartRpm, all of it from spoolFullRpm), followed with spoolUpTime / spoolDownTime. Not yet a turbine
    // power balance.
    float shut = P.closedThrottleMap * 1e5f;
    // Less to pull than the foot asks for (MixTrim::load): that much less air, boost and fuel, down to the closed plate's.
    const float pullTo = std::min(std::max(trim.load, 0.0f), 1.0f);
    pull = pull < 0 || std::fabs(pullTo - pull) < 1e-4f ? pullTo : pull + (pullTo - pull) * (1.0f - std::exp(-dtb / 0.05f));
    float open = (1.0f - std::pow(1.0f - std::min(std::max(thr, 0.0f), 1.0f), 3.0f)) * pull;
    float full = kAtm;
    // Anti-lag off throttle above alsMinRpm, for at most alsMaxTime; launch control at a standing start, foot
    // flat, on the clutch or handbrake (the game holds the rpm).
    bool armed = P.turbo && P.als && alsArmed;
    if (thr > 0.5f) alsTimer = 0;
    alsActive = armed && thr < P.alsThrottle && rpm > P.alsMinRpm && alsTimer < P.alsMaxTime;
    if (alsActive) alsTimer += dtb;
    // Crackle after a sharp lift without anti-lag, each light-off 0.3-1 x crackleGain of a charge's fuel, the charge
    // taken as the lift begins (the rich fuel of the transient, not the shut throttle's thin charge).
    // An inferred (low-confidence) throttle makes no lift-off events.
    if (!armed && in.throttleConf >= 0.5f && thrPrev > 0.5f && (thrPrev - thr) / dtb > 4.0f) {
        float q = 0;
        for (const Cylinder& c : cyls) q += c.mIvc * (1.0f - c.residual) / 14.0f * 44e6f * P.burnEfficiency;
        crackleQ = q / std::max<size_t>(cyls.size(), 1);
        crackleEnv = std::max(crackleEnv, 0.3f);
    }
    thrPrev = thr;
    crackleEnv *= std::exp(-dtb / 0.6f);
    if (crackleEnv > 0.02f && rpm > 1500.0f && P.crackleRate > 0) {
        // Poisson arrivals over the block, each at a random time in it.
        float mean = P.crackleRate * crackleEnv * dtb;
        for (float stop = std::exp(-mean), prod = pops.Uni(); prod > stop && bangs.size() < 16; prod *= pops.Uni())
            AddBang(crackleQ * P.crackleGain * (0.3f + 0.7f * pops.Uni()), rpm, dtb * pops.Uni());
    }
    // Gear changes (RBR's numbering: 0 reverse, 1 neutral, 2 first). Every change clunks as the dogs engage; a flat
    // upshift (a forward change between driving gears: neutral to first is not one) on a credible load cuts the
    // ignition. The first gear an engine sees (a new preset, a seek) only initialises.
    const int gear = in.gear;
    if (gear != lastGear) {
        bool up = es::IsForwardUpshift(lastGear, gear);
        if (lastGear != -1000) {
            if (up && P.flatShift && thr > 0.5f && in.throttle > 0.5f && rpm > 3000.0f && in.throttleConf >= 0.5f)
                shiftCut = P.shiftCutMs * 1e-3f;
            clunkExc = P.clunkGain * (0.6f + 0.4f * gears.Uni());
        }
        lastGear = gear;
    }
    {   // Whine targets: the input shaft's mesh (rpm x the gear's teeth) while a gear carries the drive, the final drive
        // at road speed; louder with load and on overrun (the coast flanks). Rattle when unloaded near idle.
        bool disengaged = gear == 1 || in.clutch > 0.5f;
        if (gear == 0) gZ = P.reverseTeeth;
        else if (gear >= 2) gZ = P.gearTeeth[std::min<size_t>((size_t)(gear - 2), P.gearTeeth.size() - 1)];
        float speed = std::max(in.speedKph, 0.0f);
        float load = std::min(std::max(thr, 0.0f), 1.0f) * pull * (P.turbo || blower ? 0.45f + 0.55f * spool : 1.0f);
        float over = (thr < 0.1f && rpm > P.idleRpm + 700.0f)
            ? std::min(std::max((rpm - P.idleRpm) / std::max(1.0f, P.limiterRpm - P.idleRpm), 0.0f), 1.0f) : 0.0f;
        float torque = 0.2f + load + P.whineOverrun * over;
        if (P.gearTorque) {
            // The flanks carry the torque the gears transmit: the engine's cycle-averaged brake torque (indicated less a
            // Chen-Flynn friction estimate) while a gear is engaged and the clutch closed, through zero smoothly (the
            // average) from the drive flanks to the coast flanks. Coast flanks whine louder per N m (whineOverrun); a
            // tenth of the peak torque on the coast side reads as full overrun.
            const float vd = P.cylinders() * geom.vDisp;
            const float sp = 2.0f * geom.stroke * rpm / 60.0f;
            const float fmep = (P.frictionMep + 0.09f * sp + 0.0009f * sp * sp) * 1e5f;
            const float drive = blower ? sc.Power() / std::max(rpm * 2.0f * kPi / 60.0f, 50.0f) : 0.0f;   // the blower's belt
            const float brake = torqueCyc - fmep * vd / (4.0f * kPi) - drive;
            const float engaged = gear >= 2 || gear == 0 ? std::min(std::max(1.0f - 2.0f * (in.clutch - 0.25f), 0.0f), 1.0f) : 0.0f;
            gearTorqueNow = brake * engaged;
            const float ref = std::max(P.simMaxTorque, 50.0f);
            torque = 0.2f + (gearTorqueNow >= 0 ? std::min(gearTorqueNow / ref, 1.5f)
                                                 : P.whineOverrun * std::min(-gearTorqueNow / (0.1f * ref), 1.0f));
        }
        tF1 = disengaged ? gF1 : rpm / 60.0f * gZ;
        tA1 = disengaged ? 0.0f : P.whineGain * torque * std::min(speed / 15.0f, 1.0f);
        tF2 = speed / 3.6f / (2.0f * kPi * P.wheelRadius) * P.finalDriveRatio * P.pinionTeeth;
        tA2 = P.finalWhineGain * torque * std::min(speed / 25.0f, 1.0f);
        tRattle = ((disengaged || speed < 3.0f) && rpm < P.idleRpm + 800.0f) ? P.rattleGain : 0.0f;
        // The wander is the free engine's: with the wheels driving it, or a foot on the throttle, the trace has it all.
        tIdleIn = (disengaged || speed < 3.0f) && !alsActive && !launch
            ? std::min(std::max(1.0f - (rpm - P.idleRpm - 150.0f) / 450.0f, 0.0f), 1.0f) * IdleFoot(thr) : 0.0f;
        // The narrow-band part of each whine: a resonator ~1.5% wide on its mesh frequency, normalised so that white
        // noise of variance 1/3 comes out at a unit sine's rms.
        const float q = 35.0f;
        auto norm = [&](float hz) { return 0.7071f / std::sqrt(2.0f * 1.5708f * hz / q / fs / 3.0f); };
        float f1 = std::max(gF1, 20.0f), f2 = std::max(gF2, 20.0f);
        whineNB1.Set(f1, q, fs); nbNorm1 = norm(f1);
        whineNB2.Set(f2, q, fs); nbNorm2 = norm(f2);
    }
    launch = armed && P.launchRpm > 0 && in.speedKph < 2.0f && thr > 0.8f && (in.clutch > 0.5f || in.handbrake > 0.5f) && in.gear >= 2;
    if (torqueN > 0) { torqueMean = (float)(torqueAcc / torqueN); torqueAcc = 0; torqueN = 0; }
    {   // Cycle-averaged crank torque (gearbox flanks): a one-pole over one engine cycle.
        const float cyc = std::min(std::max(120.0f / std::max(rpm, 300.0f), 0.01f), 0.4f);
        torqueCyc += (torqueMean - torqueCyc) * (1.0f - std::exp(-dtb / cyc));
    }
    if (shaft) TurboShaft(dtb, open, full);
    else if (blower) Blower(dtb, open, full);
    else if (P.turbo) {
        float range = std::max(100.0f, P.spoolFullRpm - P.spoolStartRpm);
        float want = std::min(std::max((rpm - P.spoolStartRpm) / range, 0.0f), 1.0f) * open;
        if (alsActive) want = std::max(want, P.alsSpool * std::min(std::max((rpm - P.alsMinRpm + 500.0f) / 1000.0f, 0.0f), 1.0f));
        if (launch) want = std::max(want, P.alsSpool);
        float tau = std::max(0.01f, want > spool ? P.spoolUpTime : P.spoolDownTime);
        spool += (want - spool) * (1.0f - std::exp(-dtb / tau));
        full = kAtm * (1.0f + (std::max(P.boostPressure, 1.0f) - 1.0f) * spool);
        thrSlow += (thr - thrSlow) * (1.0f - std::exp(-dtb / 0.15f));
    }
    if (twinBlowerSound) {
        // Estimated share of the combined pressure rise across the Roots stage.
        // As the turbo comes on boost the pockets unload; the timing gears keep turning.
        const float range = std::max(100.0f, P.spoolFullRpm - P.spoolStartRpm);
        const float share = std::clamp((P.spoolFullRpm - rpm) / range, 0.0f, 1.0f);
        blLoad = open * share * std::max(full - kAtm, 0.0f) / 1e5f;
    }
    if ((blower || twinBlowerSound) && P.superchargerGearTeeth > 0) {
        const float f = std::clamp(rpm * P.superchargerRatio * P.superchargerGearTeeth / 60.0f, 20.0f, 0.45f * fs);
        blNB.Set(f, 35.0f, fs);
        blNbNorm = 0.7071f / std::sqrt(2.0f * 1.5708f * f / 35.0f / fs / 3.0f);
    }
    if (turboSrc && P.turbo) {
        // Wastegate: shut until the boost is there, then it passes the exhaust the turbine doesn't need, more of it
        // the further the engine runs past the speed where the turbo is fully spooled (the shaft model has its own).
        if (shaft) wgOpen = turbo.Wastegate();
        else {
            const float past = std::min(std::max((rpm - P.spoolFullRpm) / std::max(P.spoolFullRpm, 1000.0f), 0.0f), 1.0f);
            wgOpen = std::min(std::max((spool - 0.8f) / 0.2f, 0.0f), 1.0f) * open * (0.3f + 0.7f * past);
        }
        // A sharp lift on boost (map model; the shaft model has its bypass valve and surge line). The compressor still
        // spins and the plate is shut: with a bypass valve the charge pipe vents through it (bypassPa); the flow
        // through the wheel stalls and reverses in bursts until the pipe is empty (surgePa). Anti-lag keeps air
        // flowing past the plate, so there is neither, unless alsSurge says how much flutter a mild one leaves. An inferred (low-confidence) throttle makes no lift events.
        const bool lift = thr < thrSlow - 0.25f;
        if (!shaft && lift && !liftPrev && in.throttleConf >= 0.5f) {
            const float share = std::min(std::max((pComp - kAtm) / (std::max(P.boostPressure - 1.0f, 0.05f) * kAtm), 0.0f), 1.0f);
            const bool held = armed && rpm > P.alsMinRpm;   // anti-lag is about to take over
            if (share > 0.15f && (!held || P.alsSurge > 0)) {
                surgeEnv = surgeEnv0 = std::max(surgeEnv, share);
                surgeGain = held ? P.alsSurge : 1.0f;
                if (P.surgeHz > 0) surgeGain *= 0.35f + 0.65f * turboRng.Uni();
                if (!held) ventEnv = std::max(ventEnv, share);
            }
        }
        liftPrev = lift;
        if (thr > thrSlow + 0.1f) surgeEnv *= std::exp(-dtb / 0.03f);   // back on the throttle: the flow goes forward again
        surgeEnv *= std::exp(-dtb / 0.28f);
        ventEnv *= std::exp(-dtb / 0.10f);
    }
    // A restrictor in front of the compressor passes at most its choked flow, 0.0404 A p0 / sqrt(T0) (air, kg/s):
    // above the rpm where the engine would draw more, the boost falls to what it lets through. The compressor's
    // delivery is capped at pRestr, which an integral moves until the measured throttle flow (the manifold's mass
    // balance: in steady state what the engine draws) sits at the choked flow, or under it with the cap open.
    // Only a numerical floor far under any operating point (kRestrictorFloor) can hold it up, and it is reported.
    // The same holds for any throat in the intake's own pipes (mSupply): a restrictor the network has but restrictorMm
    // doesn't name (the Porsche's, behind its throttle) chokes the engine's flow too.
    restrictorFloor = false;
    float mMax = mSupply;
    if (P.restrictorMm > 0) mMax = std::min(mMax, 0.0404f * 0.25f * kPi * P.restrictorMm * P.restrictorMm * 1e-6f * kAtm / std::sqrt(kTAmb));
    if (mMax < 1e8f) {
        pRestr *= 1.0f + dtb / kRestrictorS * (mMax - std::max(mThr, 0.0f)) / mMax;
        pRestr = std::min(std::max(pRestr, kRestrictorFloor), std::max(full, kAtm) * 1.05f);
        restrictorFloor = pRestr <= kRestrictorFloor && mThr > mMax;
        full = std::min(full, pRestr);
    }
    float target = shut + (full - shut) * open;
    if (P.dieselIdleFuel > 0) {
        target = full;   // no plate: all the air the turbo gives, whatever the pedal does
        load = P.dieselIdleFuel + (1.0f - P.dieselIdleFuel) * std::min(std::max(thr, 0.0f), 1.0f) * pull;
    } else {
        // Full throttle's pressure at this rpm, the turbo spooled up (a blower: what it delivers now).
        float most = std::max(full, kAtm);
        if (P.turbo) {
            const float spooled = std::min(std::max((rpm - P.spoolStartRpm) / std::max(100.0f, P.spoolFullRpm - P.spoolStartRpm), 0.0f), 1.0f);
            most = std::max(most, kAtm * (1.0f + (std::max(P.boostPressure, 1.0f) - 1.0f) * spooled));
            if (mMax < 1e8f) most = std::min(most, std::max(pRestr, full));
        }
        load = std::min(target / most, 1.0f);
    }
    // The anti-lag bypass keeps air flowing with the plate shut; at launch the ECU holds the throttle nearly shut.
    if (alsActive) target = std::max(target, kAtm * (1.0f + 0.3f * spool));
    if (launch) target = std::min(target, kAtm * (1.0f + 0.3f * spool));
    if (mMax < 1e8f) target = std::min(target, pRestr);   // the bypass's air comes through the restrictor too
    // Between the compressor and the throttle: the boost the spool holds now (what a wide-open plate would let
    // into the manifold), never under the manifold.
    pComp += (std::max(full, target) - pComp) * (1.0f - std::exp(-dtb / 0.03f));
    Manifold(target, dtb);
    // Throttle plates: the acoustic resistance of each from its orifice flow linearised at the operating point,
    // dm / d(p_down), in volume flow at the plate's gas: R = rho / (dm/dp). Wide open it is ~0 (transparent); shut it
    // is large (both sides reflect); the network bounds it. Individual throttle bodies share the area by bore.
    if (!intk.Plates().empty() || (intk.Throttle() >= 0 && intk.Nodes()[intk.Throttle()].plate)) {
        const double rt = kR * intakeT;
        const double p0 = intk.Compressor() >= 0 ? std::max(pComp, 0.5f * kAtm) : kAtm;
        auto setPlate = [&](Node& nd) {
            const double a = thrA * nd.openShare;
            const double dp = std::max(50.0, 1e-3 * p0);
            const double g = (Orifice(a, p0, pMan - dp, rt) - Orifice(a, p0, pMan + dp, rt)) / (2.0 * dp);   // kg/s per Pa
            const double rho = std::max((double)pMan, 1000.0) / rt;
            nd.plateRa = P.throttleAcoustic == 0 ? 0 : g > 1e-15 ? (float)(P.throttleAcoustic * rho / g) : 1e12f;
            // Thin-aperture approximation for the extra air accelerated at the plate.
            // Use an equivalent circular opening; fade its end correction to zero at full bore.
            const double bore = thrAMax / kThrOpen * nd.openShare;
            const double opening = std::max(a, 0.001 * bore);
            const double radius = std::sqrt(opening / kPi);
            const double length = 1.7 * radius * std::max(0.0, 1.0 - std::sqrt(opening / bore));
            nd.plateMassFs = (float)(P.throttleAcoustic * rho * length / opening * fs);
        };
        for (int pl : intk.Plates()) setPlate(intk.Nodes()[pl]);
        if (intk.Throttle() >= 0 && intk.Nodes()[intk.Throttle()].plate) setPlate(intk.Nodes()[intk.Throttle()]);
    }
    Ancillary(dtb);
    if (P.afterfireModel == 1) Inventory(dtb);
    // Exhaust gas temperature: what the cylinders pushed out over the last ~0.2 s.
    if (mAcc > 1e-9f) {
        float tNow = hAcc / mAcc;
        tExit += (tNow - tExit) * (1.0f - std::exp(-dtb / 0.2f));
    }
    hAcc = mAcc = 0;
    // Exhaust mean pressure: the waves hold what the mean flow loses on its way out (pipes, junctions, the turbine
    // as its nozzle throat) over each side's pressure. A turbine takes more out of the flow than its throat: the old
    // core's turbine pressure ratio, 1 + 0.9 (boostPressure - 1) spool, sets its inlet's over what is left past its
    // throat, and the gas ahead of it sits at that (clamped to 1-5 atm).
    if (exh.Turbine() >= 0) {
        // Shaft model: the expansion ratio from its turbine map (the spool formula is off).
        float ratio = shaft ? turbo.ExpansionRatio() : P.turbo ? 1.0f + 0.9f * (std::max(P.boostPressure, 1.0f) - 1.0f) * spool : 1.0f;
        const auto ahead = [&](int t) { return ratio * (kAtm + exh.NodeDCBeyond(t, 2)) - exh.NodeDC(t, 0); };
        float want = ahead(exh.Turbine());
        if (Twin()) want = 0.5f * (want + ahead(exh.Turbines()[1]));
        want = std::min(std::max(want, kAtm), 5.0f * kAtm);
        pTurb += (want - pTurb) * (1.0f - std::exp(-dtb / 0.1f));
    }
    const float pExhaust[3] = {pTurb, kAtm, kAtm};
    exh.SetGas(tExit, kTAmb, kExhCoolLen, pExhaust, kGamma);
    walls.Heat(exh, dtb);
    // Intake gas by side: the manifold behind the throttle, the compressor's delivery ahead of it, the
    // atmosphere up to the compressor. The waves' DC is continuous across the compressor node, so the losses
    // ahead of it (filter, restrictor) would reach the manifold too; but the compressor holds its delivery (the
    // restrictor's limit is already in `full`, its choked flow), so its outlet's DC is lifted off everything
    // behind it. The losses from there to the valves stay.
    if (intk.Compressor() >= 0) {
        float want = -Over(intk.Compressors(), [&](int c) { return intk.NodeDC(c, 1); });
        compLift += (want - compLift) * (1.0f - std::exp(-dtb / 0.1f));
    }
    const float pIntake[3] = {pMan + compLift, pComp + compLift, kAtm};
    intk.SetGas(intakeT, intakeT, 1.0f, pIntake, 1.4f);
    exh.BalanceMeans(dtb);
    intk.BalanceMeans(dtb);
    // Node admittances follow the gas: the whistle's p = q / sum(Y) and the dump noise's sum(Y).
    compSy = intk.Compressor() >= 0 ? intk.NodeAdmittance(intk.Compressor()) : 0.0f;
    compSy2 = intk.Compressors().size() > 1 ? intk.NodeAdmittance(intk.Compressors()[1]) : 0.0f;
    for (DumpNoise& d : dump) d.sy = d.net->NodeAdmittance(d.node);
    if (wgNode >= 0) wgSy = exh.NodeAdmittance(wgNode);
    // Jet noise band from the last block's rms exit velocity; density follows the gas there.
    for (Radiator& r : rad) {
        const Pipe& pp = r.net->Pipes()[r.net->Nodes()[r.node].pipes[0]];
        float urms = (float)std::sqrt(r.u2 / std::max(n, 1));
        r.u2 = 0;
        float fc = std::min(std::max(0.3f * urms / pp.diam, 150.0f), 0.4f * fs);
        r.jet.Set(fc, 0.5f, fs);
        r.jetNorm = std::sqrt(fs / (kPi * fc / 0.5f));   // RBJ band, 0 dB peak: noise bandwidth ~ pi fc / (2 Q)
        // Dipole flow noise (Watanabe et al.; Sakurai & Yoshimoto): p_rms = K rho |u|^3 D / (c r).
        r.jetSrc = P.jetNoise * pp.rho * pp.diam / kCAir / paPerFs;
    }
    for (Source& sr : srcs)
        if (sr.exhRadIdx >= 0 && sr.exhRadIdx < (int)rad.size()) {
            const Radiator& r = rad[sr.exhRadIdx];
            const Pipe& pp = r.net->Pipes()[r.net->Nodes()[r.node].pipes[0]];
            sr.jetMach = std::clamp(pp.mach * pp.c / kCAir, 0.0f, 0.35f);
        }
    // Throttle jet: the air the engine draws goes through the throttle gap from the gas ahead of the plate (the
    // compressor's delivery on a turbo car, else the atmosphere) down to the manifold pressure, isentropically,
    // choking below p/p0 = 0.528. Its sound power W enters the intake network
    // at the throttle node as a volume-velocity source, q_rms = sqrt(W sum(Y)) (p = q / sum(Y) sends W into the
    // pipes there), and leaves by whatever the ducts, airbox and mouth let through.
    thrQ = 0;
    if (intk.Throttle() >= 0) {
        float mAir = std::max(mThr, 0.0f);                            // kg/s through the throttle
        const float p0 = intk.Compressor() >= 0 ? std::max(pComp, kAtm * 0.5f) : kAtm;
        float pr = std::min(std::max(pMan / p0, 0.528f), 1.0f);
        float tj = intakeT * std::pow(pr, 0.4f / 1.4f);
        float u = std::sqrt(std::max(2.0f * 1005.0f * (intakeT - tj), 0.0f));
        if (u > 1.0f && mAir > 0) {
            float area = mAir / (p0 * pr / (kR * tj) * u);
            float m = u / kCAir;
            float w = P.throttleJetK * m * m * m * m * m * 0.5f * mAir * u * u;
            float fc = std::min(std::max(kThrJetSt * u / std::sqrt(4.0f * area / kPi), 200.0f), 0.4f * fs);
            thrJet.Set(fc, 0.5f, fs);
            thrQ = std::sqrt(w * intk.NodeAdmittance(intk.Throttle())) * std::sqrt(fs / (kPi * fc / 0.5f));
        }
    }
    // Dump noise bands from the last block's dumping flow.
    for (DumpNoise& d : dump) {
        float u = d.w > 0 ? (float)(d.wu / d.w) : 0.0f, D = d.w > 0 ? (float)(d.wd / d.w) : 0.05f;
        float fc = std::min(std::max(kDumpSt * u / std::max(D, 0.01f), 100.0f), 0.4f * fs);
        d.bp.Set(fc, 0.5f, fs);
        d.lp1.Set(fc, fs); d.lp2.Set(fc, fs);
        d.norm = 2.0f * std::sqrt(fs / (kPi * fc / 0.5f));   // x2: the two poles' -6 dB at the peak
        d.w = d.wu = d.wd = 0;
    }
    // Road layer levels from the speed.
    kph += (std::max(in.speedKph, 0.0f) - kph) * (1.0f - std::exp(-dtb / 0.1f));
    float v = std::max(kph, 1.0f), fadeIn = std::min(kph / 5.0f, 1.0f);   // rolling from walking pace
    const float roadTrim = std::max(trim.road, 0.0f), windTrim = std::max(trim.wind, 0.0f);
    const float mountWind = std::pow(10.0f, P.mountWindDb / 20.0f);
    for (int b = 0; b < kOct; ++b) {
        float roll = kRollA[b] + kRollB[b] * std::log10(v / 70.0f) + P.roadNoiseDb + (P.roadSurface == 1 ? kGravelDb[b] : 0.0f);
        float wind = windRefDb + kWindShapeDb[b] + 60.0f * std::log10(v / kWindEqualKph) + P.windNoiseDb;
        float wr = 1e-12f * std::pow(10.0f, roll / 10.0f) * roadTrim * roadTrim;
        float ww = 1e-12f * std::pow(10.0f, wind / 10.0f) * windTrim * windTrim;
        band[b].gainIn = fadeIn * std::sqrt(wr * rollGeoIn + ww * windGeoIn) / paPerFs;
        band[b].gainWind = mountWind * fadeIn * std::sqrt(ww * windGeoIn) / paPerFs;   // a car-mounted camera: the wind on its mic
    }
    // The tyres outside: the surface the caller names (else the preset's), and how fast each axle's tread slides.
    TyreSlip(dtb);
    TyreInput ti;
    ti.speedMs = kph / 3.6f;
    ti.surface = (float)(in.surface >= 0 ? std::min(in.surface, 1) : (P.roadSurface == 1 ? 1 : 0));
    ti.slip[0] = tyreSlip[0]; ti.slip[1] = tyreSlip[1];
    ti.levelDb = P.roadNoiseDb;
    ti.trim = roadTrim;
    tyres.Control(ti, dtb);
}

// How fast each axle's tread slides over the ground, m/s, from what the engine is told:
//  - sideways, from the car's pose history (world-space cameras only): the velocity across the car at the rear axle.
//    The front tyres are steered into a slide, so they get a share of it.
//  - wheelspin: the engine turning the wheels faster than the road speed through the gear. The gear's ratio is the
//    slowest rpm per m/s seen under power while running straight with the brakes released; until then, use the
//    preset with a wide margin.
//  - locked wheels: the handbrake's rear axle, and a share of the road speed on a hard foot brake.
void Engine::State::TyreSlip(float dtb)
{
    const float v = std::max(in.speedKph, 0.0f) / 3.6f;
    float lat = 0;
    if (world && poses.Count() >= 2 && poses.Oldest().audioTime <= clock - kSlipWindowS) {
        const es::Pose a = poses.Car(clock - kSlipWindowS), b = poses.Car(clock);
        const es::Vec3 vel = (b.p - a.p) * (1.0 / kSlipWindowS);
        const es::Vec3 loc = b.q.Unrotate(vel);
        const double yaw = a.q.Forward().Cross(b.q.Forward()).Dot(b.q.Up()) / kSlipWindowS;   // rad/s, small angles
        const double speed = vel.Norm();
        // A pose that jumped (a replay's own cut, a reset to the road) is not a slide.
        if (vel.Finite() && std::isfinite(yaw) && speed < 1.5 * v + 5.0)
            lat = (float)std::fabs(loc.y + yaw * wheelX[1]);
    }
    lat = std::max(lat - 0.02f * v - 0.2f, 0.0f);   // the slip angles of a car that is not sliding, and the poses' noise
    const bool handbraking = in.handbrakeConf >= 0.5f && in.handbrake > 0.5f;
    const bool braking = in.brakeConf >= 1.0f && in.brake > 0.05f;
    float spin = 0;
    const int g = in.gear - 2;
    if (g >= 0 && g < 10 && in.clutch < 0.3f && in.rpm > 0) {
        float& seen = gearRatio[g];
        // Under braking the wheels and engine can slow while replay pose speed still follows the car.
        // Learning that low ratio would report wheelspin long after the wheels regain grip.
        if (v > kRatioFromMs && lat < kRatioMaxSideSlipMs && in.throttle > 0.1f && !handbraking && !braking) {
            const float r = in.rpm / v;
            seen = seen <= 0 || r < seen ? r : seen * (1.0f + kRatioCreep * dtb);
        }
        float k = seen, dead = kSpinDead;
        if (!(k > 0) && (size_t)g < P.simGearRatios.size()) {
            k = P.simGearRatios[g] * P.finalDriveRatio * 60.0f / (2.0f * kPi * std::max(P.wheelRadius, 0.05f));
            dead = kSpinDeadPreset;
        }
        if (k > 0 && (v <= 1.0f || std::max(in.throttle, thr) > 0.05f))
            spin = std::min(std::max(in.rpm / k - v * (1.0f + dead) - 0.5f, 0.0f), 30.0f);
    }
    const float hand = handbraking ? v : 0.0f;
    const float foot = in.brakeConf >= 1.0f ? 0.15f * v * std::min(std::max((in.brake - 0.8f) / 0.2f, 0.0f), 1.0f) : 0.0f;
    const float rearLock = std::max(hand, 0.6f * foot);
    tyreSlip[0] = std::sqrt(0.36f * lat * lat + 0.5625f * spin * spin + foot * foot);
    tyreSlip[1] = std::sqrt(lat * lat + 0.5625f * spin * spin + rearLock * rearLock);
}


// Ancillaries' state: the ECU switches the radiator fan on the coolant temperature with
// hysteresis (~1.5 s to spin up, ~4 s to run down); the rear diff's oil (no telemetry) warms towards ~30 C + 0.55 C per
// km/h, more under load, over ~1 min, its fan pulling it ~15 C lower; the fuel lift pumps run with the engine.
void Engine::State::Ancillary(float dtb)
{
    const float coolant = in.coolantC, speed = std::max(in.speedKph, 0.0f);
    const float load = std::min(std::max(thr, 0.0f), 1.0f) * std::max(pull, 0.0f);
    if (coolant >= P.fanOnC) fanOn = true;
    else if (coolant <= P.fanOffC) fanOn = false;
    coolantFanSpeed += ((fanOn ? 1.0f : 0.0f) - coolantFanSpeed) * (1.0f - std::exp(-dtb / (fanOn ? 1.5f : 4.0f)));
    float diffEq = 30.0f + 0.55f * speed * (0.7f + 0.6f * load) - (diffFanOn ? 15.0f : 0.0f);
    diffT += (diffEq - diffT) * (1.0f - std::exp(-dtb / 60.0f));
    if (diffT >= P.diffFanOnC) diffFanOn = true;
    else if (diffT <= P.diffFanOffC) diffFanOn = false;
    diffFanSpeed += ((diffFanOn ? 1.0f : 0.0f) - diffFanSpeed) * (1.0f - std::exp(-dtb / (diffFanOn ? 1.0f : 3.0f)));
    pumpRun += ((rpm > 300.0f ? 1.0f : 0.0f) - pumpRun) * (1.0f - std::exp(-dtb / 0.3f));
}

// Turbo shaft model (turboModel = shaft): one energy balance per control block. The compressor's delivery (the boost a
// wide-open plate would see) and the turbine's expansion ratio come from the shaft, not the spool map; spool reports
// how much of boostPressure the delivery is. The wastegate holds boostPressure at full throttle, less part-open.
void Engine::State::TurboShaft(float dtb, float open, float& full)
{
    Turbo::Input ti;
    ti.dt = dtb;
    ti.mAir = std::max(mThr, 0.0f);
    ti.mExh = std::max(mThr, 0.0f) * (1.0f + 1.0f / 14.0f);
    ti.t1 = kTAmb; ti.p1 = kAtm;
    ti.t3 = tExit;
    ti.p4 = kAtm + Over(exh.Turbines(), [&](int t) { return exh.NodeDCBeyond(t, 2); });
    ti.heat = afHeat;
    afHeat = 0;
    ti.boostTarget = kAtm * (1.0f + (std::max(P.boostPressure, 1.0f) - 1.0f) * open);
    thrSlow += (thr - thrSlow) * (1.0f - std::exp(-dtb / 0.15f));
    ti.lift = thr < thrSlow - 0.25f;
    ti.pMan = pMan;
    turbo.Step(ti);
    full = std::max(turbo.PressureRatio(), 1.0f) * kAtm;
    spool = std::min(std::max((turbo.PressureRatio() - 1.0f) / std::max(P.boostPressure - 1.0f, 0.05f), 0.0f), 1.0f);
}

// Roots supercharger (supercharger = 1): the delivery from the blower's balance (Supercharger.h) is the boost a wide-open
// plate would see; spool reports how much of boostPressure it is. The engine's wide-open draw per pascal is its pumping
// as measured over the last cycle (its net VE), held in a sane range while the engine settles.
void Engine::State::Blower(float dtb, float open, float& full)
{
    const float rt = kR * intakeT;
    const float swept = cyls.size() * geom.vDisp * std::max(rpm, 0.0f) / 120.0f;   // m^3/s
    const float veNet = swept > 1e-6f && pManCyc > 1 ? flowCyc * rt / (pManCyc * swept) : 0.9f;
    Supercharger::Input bi;
    bi.dt = dtb;
    bi.rpm = rpm;
    bi.open = open;
    bi.mThr = std::max(mThr, 0.0f);
    bi.kDraw = std::min(std::max(veNet, 0.5f), 1.5f) * swept / rt;
    bi.t1 = kTAmb; bi.p1 = kAtm;
    bi.rt = rt;
    sc.Step(bi);
    full = sc.Delivery();
    spool = std::min(std::max((sc.PressureRatio() - 1.0f) / std::max(P.boostPressure - 1.0f, 0.05f), 0.0f), 1.0f);
    // What the audio glides to: blower speed, the delivery's rise over the inlet, the displacement rate, the load.
    blLoad = std::min(std::max((sc.Delivery() - kAtm) / 1e5f, 0.0f), 1.5f);
}

Engine::Engine(int sampleRate) : fs_(sampleRate), s_(new State)
{
    s_->fs = (float)sampleRate;
}

Engine::~Engine() = default;

bool Engine::setPreset(const es::Preset& p)
{
    std::unique_ptr<State> n(new State);
    n->Build(p, (float)fs_);
    std::unique_ptr<State> oldRetired, oldPending;   // freed here, off the audio thread, after the lock is dropped
    std::lock_guard<std::mutex> g(lock_);
    err_ = n->err;
    // A preset that doesn't build is refused whole: the engine keeps playing the last one that did (or stays silent
    // if none has).
    if (!n->ok) return false;
    oldRetired = std::move(retired_);
    oldPending = std::move(pending_);
    pending_ = std::move(n);
    pendingSeek_ = false;
    ++gen_;   // a room still pending was built for the last preset: render drops it
    return true;
}

bool Engine::setSpatial(float stereoWidth, float cabinReflections, float outsideReverbM)
{
    es::Preset q;   // the cabin's and the field's own keys, copied under the lock (nothing allocated there)
    unsigned gen;
    {
        std::lock_guard<std::mutex> g(lock_);
        const State* cur = pending_ ? pending_.get() : s_.get();
        if (!cur->ok) return false;
        const es::Preset& P = cur->P;
        q.cabinLength = P.cabinLength; q.cabinWidth = P.cabinWidth; q.cabinHeight = P.cabinHeight; q.cabinRT60 = P.cabinRT60;
        q.outsideRT60 = P.outsideRT60; q.outsideReverbHz = P.outsideReverbHz;
        gen = gen_;
    }
    if (!std::isfinite(stereoWidth) || !std::isfinite(cabinReflections) || !std::isfinite(outsideReverbM)) return false;
    q.stereoWidth = stereoWidth; q.cabinReflections = cabinReflections; q.outsideReverbM = outsideReverbM;
    std::unique_ptr<Room> r(new Room);
    r->gen = gen;
    r->Build(q, (float)fs_);
    std::unique_ptr<Room> oldPending, oldRetired;   // freed here, after the lock is dropped
    std::lock_guard<std::mutex> g(lock_);
    if (gen != gen_) return false;   // a new preset came in meanwhile, with its own spatial keys
    oldPending = std::move(pendingRoom_);
    oldRetired = std::move(retiredRoom_);
    pendingRoom_ = std::move(r);
    return true;
}

// Inputs, and two lifecycle events. A camera frame goes into a bounded queue (render moves it into the pose history),
// its capture time bridged to the audio clock once per continuous segment when the caller didn't give an audio time.
// A new seekId is a replay seek: a fresh engine is built here, off the audio thread, from the preset playing (the room
// with it), and handed over like a new preset; render fades the old one out first, and the fresh one fades in from the
// new state. A camera cut is not a seek and changes nothing here.
// Kept out of the per-sample loop (and out of line): code added in that loop moved the compiler's float scheduling
// enough to break the exact mono of stereoWidth 0 (SynthTest OutsideStereo, SpatialKeepsEngine).
__declspec(noinline) void Engine::State::CtlTargets()
{
    if (!ctlOn) return;   // untimed: render set the targets at its start
    const double at = clock - ctlBridge, end = at + (double)ctlN / fs;   // this step on the readings' clock
    rpmTgt = rpmK.Eval(at);
    thrTgt = thrK.Eval(at);
    rpmStep = (rpmK.Peek(end) - rpmTgt) / ctlN;
    thrStep = (thrK.Peek(end) - thrTgt) / ctlN;
}

void Engine::setInput(const es::EngineInput& in)
{
    es::Preset seekPreset;
    bool seek = false;
    unsigned gen = 0;
    {
        std::lock_guard<std::mutex> g(lock_);
        bool jump = input_.listenerJump;   // a camera cut is kept until a render has taken it
        const es::EngineInput last = input_;
        input_ = in;
        input_.listenerJump |= jump;
        es::SanitizeInput(input_, last);
        if (input_.captureTime >= 0) {
            const double c = input_.captureTime;
            if (c < ctlLastCapture_) { ctlCount_ = 0; ctlReset_ = true; }   // a new clock origin: start again
            if (c > ctlLastCapture_ || ctlReset_) {
                if (ctlCount_ == kCtlQueue) {   // full (no render for a while): keep the newest
                    for (int i = 1; i < kCtlQueue; ++i) ctlQ_[i - 1] = ctlQ_[i];
                    --ctlCount_;
                }
                ctlQ_[ctlCount_++] = {c, std::max(input_.rpm, 0.0f), input_.throttle};
                ctlLastCapture_ = c;
            }
        }
        if (input_.seekId != last.seekId) {
            frameCount_ = 0;               // frames from before the seek don't belong to the new history
            bridged_ = false;
            const State* cur = pending_ ? pending_.get() : s_.get();
            if (cur->ok) { seekPreset = cur->P; seek = true; gen = gen_; }
        }
        if (input_.camera.valid) {
            es::CameraFrame f = input_.camera;
            if (f.audioTime < 0) {
                if (!bridged_ || f.captureTime < lastCapture_ || f.captureTime - lastCapture_ > kWorldStaleS) {
                    bridge_ = clockAtLock_ + kBridgeLeadS - f.captureTime;
                    bridged_ = true;
                }
                lastCapture_ = f.captureTime;
                f.audioTime = f.captureTime + bridge_;
            }
            if (frameCount_ == kFrameQueue) {   // full (no render for a while): keep the newest
                for (int i = 1; i < kFrameQueue; ++i) frames_[i - 1] = frames_[i];
                --frameCount_;
            }
            frames_[frameCount_++] = f;
        }
    }
    if (!seek) return;
    std::unique_ptr<State> fresh(new State);
    fresh->Build(seekPreset, (float)fs_);
    std::unique_ptr<State> oldPending, oldRetired;   // freed here, after the lock is dropped
    std::lock_guard<std::mutex> g(lock_);
    if (!fresh->ok || gen != gen_) return;   // a new preset came in meanwhile: it starts fresh anyway
    oldPending = std::move(pending_);
    oldRetired = std::move(retired_);
    pending_ = std::move(fresh);
    pendingSeek_ = true;
}

void Engine::setMixTrim(const es::MixTrim& t)
{
    std::lock_guard<std::mutex> g(lock_);
    const es::MixTrim last = trim_;
    trim_ = t;
    es::SanitizeTrim(trim_, last);
}

void Engine::captureWaves(std::shared_ptr<WaveCapture> to)
{
    std::lock_guard<std::mutex> g(lock_);
    pendingWaves_ = std::move(to);
    oldWaves_.reset();
}

// What a recording of this engine holds; false when it does not fit. The sources stand in the order render adds them up.
bool Engine::State::DescribeWaves(WaveCapture& w) const
{
    w.lines.clear(); w.sources.clear();
    w.stride = 0;
    for (const Network* net : {&exh, &intk})
        for (size_t i = 0; i < net->Pipes().size(); ++i) {
            if (w.lines.size() == WaveCapture::kMaxLines) return false;
            const int points = std::max(2, (int)std::ceil(net->Pipes()[i].len / WaveCapture::kPointM) + 1);
            w.lines.push_back({net == &exh, (int)i, points, w.stride});
            w.stride += points;
        }
    auto source = [&](WaveCapture::Kind kind, es::Vec3 at, const Emitter* e) {
        WaveCapture::Source to{kind, at, w.stride++, {0, 0, -1}, 0};
        for (const Source& s : srcs) if (s.e == e) { to.at = {s.x, s.y, s.z}; to.out = field->Places()[s.place].out; to.gain = s.outsideGain; }
        w.sources.push_back(to);
    };
    if (rad.size() + walls.Groups() + 11 > WaveCapture::kMaxSources) return false;
    for (const Radiator& r : rad) {
        const Node& n = r.net->Nodes()[r.node];
        source(r.net == &exh ? WaveCapture::kExhaustEnd : WaveCapture::kIntakeEnd, {n.x, n.y, n.z}, &r.path);
    }
    for (int i = 0; i < walls.Groups(); ++i) source(WaveCapture::kWall, walls.Position(i), &wallPath[i]);
    source(WaveCapture::kBlock, {P.engineX, 0, P.engineZ}, &castPath);
    source(WaveCapture::kBlock, {P.engineX, 0, P.engineZ}, &blockPath);
    source(WaveCapture::kTurbo, {P.turboX, P.turboY, P.turboZ}, &turboPath);
    source(WaveCapture::kGearbox, {P.gearboxX, 0, P.engineZ - 0.1f}, &gearPath);
    source(WaveCapture::kFan, {P.fanX, 0, 0.5f}, &ancPath[0]);
    source(WaveCapture::kDiffFan, {P.diffFanX, P.diffFanY, 0.3f}, &ancPath[1]);
    source(WaveCapture::kPump, {P.fuelPumpX, P.fuelPumpY, 0.2f}, &ancPath[2]);
    for (int a = 0; a < 2; ++a) source(a ? WaveCapture::kRearBrakes : WaveCapture::kFrontBrakes, {wheelX[a], 0, brakeZ}, &brakePath[a]);
    for (int a = 0; a < 2; ++a) source(a ? WaveCapture::kRearTyres : WaveCapture::kFrontTyres, {wheelX[a], 0, kRoadZ}, &roadPath[a]);
    w.cylinders = (int)cyls.size();
    w.cylinderOffset = w.stride;
    w.stride += w.cylinders;
    w.motionOffset = w.stride;
    w.stride += WaveCapture::kMotions;
    w.room = (long long)(w.data.size() / w.stride);
    w.start = clock;
    return w.room > 64;
}

void Engine::State::RecordWaves(WaveCapture& w)
{
    const long long frame = w.frames.load(std::memory_order_relaxed);
    float* to = w.Frame(frame);
    for (const auto& line : w.lines) {
        const Pipe& pipe = (line.exhaust ? exh : intk).Pipes()[line.pipe];
        for (int i = 0; i < line.points; ++i) to[line.offset + i] = pipe.PressureInside((float)i / (line.points - 1));
    }
    for (size_t i = 0; i < w.sources.size(); ++i) {
        to[w.sources[i].offset] = waveSum[i] * paPerFs / WaveCapture::kEvery;
        waveSum[i] = 0;
    }
    for (int i = 0; i < w.cylinders; ++i) to[w.cylinderOffset + i] = cyls[i].p;
    const auto turn = [&](float& turns, float perSecond) { turns += perSecond / w.rate; turns -= std::floor(turns); };
    turn(turboTurns, shaft ? turbo.ShaftRpm() / 60 : P.turbo ? 1800 * spool : 0);   // no shaft model: some 110000 rpm fully spooled
    turn(blowerTurns, blower ? sc.BlowerRpm() / 60 : 0);
    turn(wheelTurns, kph / 3.6f / (2 * kPi * std::max(P.wheelRadius, 0.1f)));
    const float motion[WaveCapture::kMotions] = {(float)phase, gPhShaft, fanPh, diffFanPh, turboTurns, blowerTurns, wheelTurns};
    std::copy(std::begin(motion), std::end(motion), to + w.motionOffset);
    w.frames.store(frame + 1, std::memory_order_release);
}

std::string Engine::error() const
{
    std::lock_guard<std::mutex> g(lock_);
    return err_;
}

es::EngineStatus Engine::status() const
{
    std::lock_guard<std::mutex> g(statusLock_);
    return status_;
}

void Engine::render(float* out, int n, Stems* stems)
{
    bool captureReceivers = false;
    if (stems) {
        for (const float* receiver : stems->receiver) captureReceivers |= receiver != nullptr;
    }
    bool fadeOutFirst = false, moved = false, respaced = false, fresh = false;
    if (std::unique_lock<std::mutex> g(lock_, std::try_to_lock); g.owns_lock()) {
        // A seek's fresh engine waits until the old one has faded out (one render call at most), then takes over.
        if (pending_ && pendingSeek_ && !seekFaded_ && s_->ok && s_->fade > 1e-3f && !s_->in.paused) fadeOutFirst = seekFaded_ = true;
        else if (pending_) {
            seekFaded_ = false;
            const bool seek = pendingSeek_;
            State& o = *s_;
            pending_->clock = o.clock;
            if (seek) {
                // The fresh seek state already owns an empty pose ring.
                pending_->st.seeks = o.st.seeks + 1;
                // Prime from the new state: no 0 -> rpm sweep, the throttle where it is.
                pending_->rpm = std::max(input_.rpm, 0.0f);
                pending_->thr = input_.throttle;
            } else {
                if (o.ok) {
                    std::swap(pending_->poses, o.poses);
                    pending_->rpm = o.rpm;
                    pending_->thr = o.thr;
                    pending_->pMan = pending_->pManCyc = o.pMan;
                }
                pending_->st.seeks = o.st.seeks;
            }
            pending_->cuts = o.cuts;
            retired_ = std::move(s_);
            s_ = std::move(pending_);
            pendingSeek_ = false;
            fresh = true;
        }
        if (waves_ && (fresh || pendingWaves_)) waves_->ended.store(true);
        if ((fresh || pendingWaves_) && !oldWaves_) oldWaves_ = std::move(waves_);
        if (pendingWaves_ && !waves_) {
            waves_ = std::move(pendingWaves_);
            std::fill(std::begin(s_->waveSum), std::end(s_->waveSum), 0.0f);
            s_->waveTick = 0;
            if (s_->ok && s_->DescribeWaves(*waves_)) waves_->described.store(true);
            else waves_->ended.store(true);
        }
        const es::EngineInput& in = input_;
        State& S = *s_;
        if (pendingRoom_ && !retiredRoom_) {   // setSpatial always leaves retiredRoom_ empty: nothing is freed here
            respaced = pendingRoom_->gen == gen_ && S.ok;
            if (respaced) S.TakeRoom(*pendingRoom_);
            retiredRoom_ = std::move(pendingRoom_);   // holds the old fields (or the unused room) for setSpatial to free
        }
        moved = fresh || respaced || in.listenerSet != S.in.listenerSet || in.listenerX != S.in.listenerX ||
                     in.listenerY != S.in.listenerY || in.listenerZ != S.in.listenerZ || in.listenerYawDeg != S.in.listenerYawDeg ||
                     in.listenerNearer != S.in.listenerNearer;
        S.in = in;
        S.trim = es::ApplyPresetSourceGains(S.P, trim_);
        // Controls: timestamped readings go on the audio clock a fixed lead behind their capture (A), the lead kept
        // through clock drift by a slow correction; a replay's recorded pedal knots only where it moves (C). Untimed
        // input, or a fresh engine (seek, preset) until its first reading: taken as it is, as before.
        if (in.captureTime < 0 || fresh || ctlReset_) {
            S.rpmK.Clear(); S.thrK.Clear();
            S.ctlOn = false; S.thrLastC = -1;
            ctlReset_ = false;
        }
        if (in.captureTime >= 0 && ctlCount_ > 0) {
            const bool pedal = in.source == 1 && in.throttleConf >= 1.0f;
            for (int i = 0; i < ctlCount_; ++i) {
                const CtlPoint& q = ctlQ_[i];
                S.rpmK.Push(q.c, q.rpm);
                if (!pedal || !S.thrK.n) S.thrK.Push(q.c, q.thr);
                else if (q.thr != S.thrLastV) {
                    if (S.thrLastC > S.thrK.Back().c && q.c - S.thrK.Back().c > kPedalHoldS) S.thrK.Push(S.thrLastC, S.thrLastV);
                    S.thrK.Push(q.c, q.thr);
                }
                S.thrLastC = q.c; S.thrLastV = q.thr;
            }
            const double lead = in.source == 1 ? kBridgeLeadS : kCtlLeadLiveS;
            const double off = ctlQ_[ctlCount_ - 1].c + S.ctlBridge - (S.clock + lead);
            if (!S.ctlOn || std::fabs(off) > kCtlRebridgeS) { S.ctlBridge = S.clock + lead - ctlQ_[ctlCount_ - 1].c; S.ctlOn = true; }
            else S.ctlBridge -= kCtlTrack * off;
        }
        ctlCount_ = 0;
        if (!S.ctlOn) { S.rpmTgt = std::max(in.rpm, 0.0f); S.thrTgt = in.throttle; S.rpmStep = S.thrStep = 0; }
        if (!fadeOutFirst) {
            for (int i = 0; i < frameCount_; ++i) S.poses.Push(frames_[i]);
            frameCount_ = 0;
        }
        input_.listenerJump = false;
        clockAtLock_ = S.clock;
    } else if (seekFaded_) { std::fill(out, out + 2 * n, 0.0f); return; }
    State& S = *s_;
    float corner = S.P.outsideLowpassHz;
    if (corner > 0 && S.P.outsideLowpassFarHz > 0 && S.P.outsideLowpassFarHz < corner)   // the polar corner curve sits lower away from the car
        corner *= std::pow(S.P.outsideLowpassFarHz / corner, FarFall(S.micDist, S.P.outsideLowpassFarM));
    const float hifi = std::clamp(S.trim.hifi < 0 ? S.P.hifi : S.trim.hifi, 0.0f, 1.0f);
    const float cut = corner > 0 ? corner * std::min(std::max(S.trim.highCut, 0.1f), 4.0f) * (1.0f + 1.5f * hifi) : 0.0f;
    if (cut != S.outLpHz) S.OutsideLowpass(cut);
    if (moved && S.ok && !S.world) S.Listener(S.ctlN, fresh || S.in.listenerJump);
    if (respaced && S.ok) { S.AimCabin(0); if (S.world) S.worldPrimed = false; }
    S.mix = mix_.load();
    S.alsArmed = als_.load();
    if (!S.ok) { std::fill(out, out + 2 * n, 0.0f); return; }
    const float vol = volume_.load();
    const float trimExh = std::max(S.trim.exhaust, 0.0f), trimInt = S.intakeSourceGain * std::max(S.trim.intake, 0.0f);
    const float trimMech = std::max(S.trim.mech, 0.0f), trimGbx = std::max(S.trim.gearbox, 0.0f);
    const float trimAnc = std::max(S.trim.ancillary, 0.0f);
    const float brightTrim = std::min(std::max(S.trim.bright, 0.0f), 4.0f);   // the Outside brightness setting
    const bool hifiOn = hifi > 0;
    const float srcGain = kRhoAir / (4.0f * kPi) * S.fs / S.paPerFs;   // p r = rho / (4 pi) dq/dt; x (q[n] - q[n-1]) = dq/dt / fs
    const float dt = 1.0f / S.fs;
    const float aRpm = 1.0f - std::exp(-dt / 0.01f), aFade = 1.0f - std::exp(-dt / 0.1f);
    // Smooth recorded pedal steps briefly; manifold filling and boost supply the engine response.
    // The replay estimator already smooths its lower-confidence signal and can step between estimates.
    const bool measuredPedal = S.in.throttleConf >= 1.0f;
    const float aPedalClose = 1.0f - std::exp(-dt / (measuredPedal ? 0.006f : 0.020f));
    const float aPedalOpen = measuredPedal ? aRpm : aPedalClose;
    const float aPause = 1.0f - std::exp(-dt / 0.02f);   // a pause fades out in ~0.1 s, then the engine freezes
    const int nc = (int)S.cyls.size();
    double sumSq = 0;
    float limMin = 1.0f;
    int limHeld = 0;
    const float aFlow = 1.0f - std::exp(-dt / 0.5f);
    // Full scale stands for fullScaleDb outside and cabinFullScaleDb at the head; played back at loudness + volume.
    // The compensation follows on the control cadence, not per render call, so it doesn't depend on the block size.
    const float play = loudness_.load();
    const float playDb = play > 0 && vol > 1e-4f ? play + 20.0f * std::log10(vol) : 0.0f;
    const float lateShare = std::sqrt(std::max(1.0f - S.P.cabinEarlyShare, 0.0f));
    const float earlyGain = S.cabin.Wet() * std::sqrt(std::max(S.P.cabinEarlyShare, 0.0f));
    // A seek waiting: this call fades the old engine out over ~5 ms, then plays silence until the fresh one takes over.
    int fadeOutLeft = fadeOutFirst ? std::min(n, std::max(1, (int)(0.005f * S.fs))) : -1;
    const int fadeOutN = fadeOutLeft;
    for (int k = 0; k < n; ++k) {
        const bool finishedSeekFade = fadeOutFirst && fadeOutLeft <= 0;
        // Paused: fade to silence, then freeze the sources (the clock goes on).
        if (finishedSeekFade || (S.in.paused && S.fade < 1e-4f)) {
            out[2 * k] = out[2 * k + 1] = 0;
            if (!finishedSeekFade) S.clock += dt;
            if (stems) {
                for (float* p : stems->source) if (p) p[k] = 0;
                if (stems->tyres) stems->tyres[k] = 0;
                if (stems->wind) stems->wind[k] = 0;
                for (float* p : stems->receiver) if (p) { p[2 * k] = p[2 * k + 1] = 0; }
            }
            continue;
        }
        if (S.ctlLeft <= 0) {
            S.CtlTargets();
            S.Block(S.ctlN);
            // Receivers on the control cadence: the camera's history decides world or legacy.
            const bool worldNow = !S.poses.Empty() && S.poses.Newest().audioTime > S.clock - kWorldStaleS;
            if (worldNow != S.world) {
                S.world = worldNow;
                if (!worldNow) {
                    S.worldPrimed = false; S.role = es::ListenerRole::Unknown; S.cutLeft = 0; S.wOld = 0;
                    for (State::Source& sr : S.srcs)
                        for (int t : {State::kOldL, State::kOldR, State::kOldGndL, State::kOldGndR, State::kOldFeed, State::kGndL, State::kGndR})
                            sr.e->Mute(t);
                    S.Listener(S.ctlN, true);
                }
            }
            if (S.world) {
                S.AimWorld(S.ctlN, false);
                S.poses.Forget(S.clock - (kMaxPathM + 20.0f) / kCAir - 0.1);
            }
            S.AimCabin(S.ctlN);
            S.UpdateReceivers();
            float extDist = S.P.cameraDistance;
            if (S.world && S.micDist > 0.0f) extDist = S.micDist;
            else if (!S.world && S.in.listenerSet)
                extDist = std::sqrt(S.in.listenerX * S.in.listenerX + S.in.listenerY * S.in.listenerY + S.in.listenerZ * S.in.listenerZ);
            const float extTunedDb = S.P.fullScaleDb - 20.0f * std::log10(std::max(extDist / 2.5f, 1.0f));
            const float cabinShare = std::min(std::max(S.rcvW[1] + S.rcvW[2], 0.0f), 1.0f);
            const float tunedDb = extTunedDb + (S.P.cabinFullScaleDb - extTunedDb) * cabinShare;
            S.loud.Update(tunedDb, playDb, S.ctlN);
            if (S.voiced) {
                for (State::Radiator& r : S.rad) r.remix.Control(S.rpm, S.thr * std::max(S.pull, 0.0f));
                S.remixCab.Control(S.rpm, S.thr * std::max(S.pull, 0.0f));
            }
            {
                BrakeInput bi;
                bi.brake = S.in.brake; bi.conf = S.in.brakeConf; bi.speedMs = std::max(S.in.speedKph, 0.0f) / 3.6f;
                bi.handbrake = S.in.handbrakeConf >= 0.5f ? S.in.handbrake : 0.0f;
                bi.discC[0] = S.in.discC[0]; bi.discC[1] = S.in.discC[1];
                bi.raceTime = S.in.raceTime;
                S.brakes.Control(bi, S.ctlN / S.fs);
            }
            S.ctlLeft = S.ctlN;
        }
        --S.ctlLeft;
        S.clock += dt;
        S.rpm += (S.rpmTgt - S.rpm) * aRpm;
        S.thr += (S.thrTgt - S.thr) * (S.thrTgt < S.thr ? aPedalClose : aPedalOpen);
        S.rpmTgt += S.rpmStep;
        S.thrTgt += S.thrStep;
        S.fade += ((S.in.active && !S.in.paused ? 1.0f : 0.0f) - S.fade) * (S.in.paused ? aPause : aFade);
        float dphi = S.rpm / 60.0f * 360.0f * dt;   // crank degrees: the 720 deg cycle takes two revolutions
        S.idleIn += (S.tIdleIn - S.idleIn) * S.aSlow;
        dphi *= 1.0f + S.idleIn * S.idleW;
        if (S.P.crankInertia > 0 && S.rpm > 60.0f) {
            // Crank speed from the torque: the alternating part of the crank torque (gas + piston inertia, its running
            // mean over a cycle taken out) integrated over the rotating inertia, J dw/dt = T - mean(T); the deviation
            // leaks back over ~2 cycles so the mean speed stays the commanded one, and the crank never runs below half
            // of it (no reversal at start).
            const float w0 = S.rpm * 2.0f * kPi / 60.0f;
            const float cyc = 4.0f * kPi / std::max(w0, 1.0f);
            float tq = 0;
            for (const Cylinder& c : S.cyls) tq += c.torque;
            S.torqueMeanCrank += (tq - S.torqueMeanCrank) * std::min(dt / cyc, 1.0f);
            S.crankDw += (tq - S.torqueMeanCrank) / S.P.crankInertia * dt - S.crankDw * std::min(dt / (2.0f * cyc), 1.0f);
            S.crankDw = std::min(std::max(S.crankDw, -0.5f * w0), 0.5f * w0);
            dphi = (w0 + S.crankDw) * dt * 180.0f / kPi;
        } else if (S.P.crankRipple > 0 && S.rpm > 60.0f) {
            // Each compression stroke brakes the crank and each firing kicks it: crank speed ripples at the firing
            // frequency, slowest at each firing TDC (the torque's integral: braking before it, driving after it).
            // Torsional ripple falls ~1/rpm^2, so it shapes the idle and fades with revs.
            // The law is in crank angle, w(theta) = w0 (1 - d cos(n theta)) / sqrt(1 - d^2): the time per firing,
            // the integral of dtheta / w, is then exactly the unrippled one, so the cycle rate (and the pitch) is the
            // commanded rpm at any depth. Without the 1 / sqrt(1 - d^2) the mean speed would be w0 sqrt(1 - d^2).
            float r = S.P.idleRpm / S.rpm;
            float th = (S.phase - S.P.firingAngles[0]) * nc / 720.0f;
            // At most half the mean speed either way: the crank never stops or runs backwards (that would read as
            // a firing TDC in the cylinders).
            float depth = std::min(S.P.crankRipple * std::min(1.0f, r * r), 0.5f);
            dphi *= (1.0f - depth * std::cos(2.0f * kPi * th)) / std::sqrt(1.0f - depth * depth);
        }
        // The cylinders see the instantaneous crank speed (piston inertia torque, Woschni's piston speed).
        const float rpmNow = dphi / (360.0f * dt) * 60.0f;
        S.phase += dphi;
        if (S.phase >= 720.0f) S.phase -= 720.0f;
        if (S.phase < 0.0f) S.phase += 720.0f;
        // The voicing's reference: the half-order angle, one turn per 720 deg cycle.
        float vCos = 1, vSin = 0;
        if (S.voiced) { const float a = S.phase * (2.0f * kPi / 720.0f); vCos = std::cos(a); vSin = std::sin(a); }

        S.exh.Arrive();
        S.intk.Arrive();
        float flowIn = 0;
        // How far the engine is at idle: 1 up to 100 rpm over it with the foot off, 0 from 800.
        const float idling = std::min(std::max(1.0f - (S.rpm - S.P.idleRpm - 100.0f) / 700.0f, 0.0f), 1.0f) * IdleFoot(S.thr);
        const float valveJet = idling > 0 && S.P.idleValveNoise > 0
            ? idling * S.P.idleValveNoise * S.valveNorm * S.valveLp.Run(S.valveHp.Run(S.valveJetRng.Gauss())) : 0.0f;
        for (int i = 0; i < nc; ++i) {
            float th = S.phase - S.P.firingAngles[i];
            while (th < 0) th += 720.0f;
            while (th >= 720.0f) th -= 720.0f;
            const Pipe& pe = S.exh.PortPipe(i);
            const Pipe& pi = S.intk.PortPipe(i);
            Port e, in;
            e.incoming = S.exh.PortIncoming(i);
            e.pMean = pe.base; e.rho = pe.rho; e.c = pe.c; e.T = pe.c * pe.c / (kGamma * kR); e.area = pe.area;
            in.incoming = S.intk.PortIncoming(i);
            in.pMean = pi.base; in.rho = pi.rho; in.c = pi.c; in.T = S.intakeT; in.area = pi.area; in.gamma = 1.4f;
            e.vol = S.exh.PortPipeVolume(i); in.vol = S.intk.PortPipeVolume(i);
            if (S.cyls[i].Step(S.geom, S.P, th, rpmNow, dt, e, in)) S.BeginCycle(i);
            // Combustion-attributable pressure rise this step: dp = (gamma - 1) dQ / V.
            // Valve seating: the impact velocity ~ cam speed ~ rpm.
            float ae = Geometry::At(S.geom.aExh, th), ai = Geometry::At(S.geom.aInt, th);
            int seats = (S.aePrev[i] > 0 && ae <= 0) + (S.aiPrev[i] > 0 && ai <= 0);
            S.aePrev[i] = ae; S.aiPrev[i] = ai;
            // Near idle the block's small knocks (injectors, valves, piston slap) stand clear of the quiet exhaust.
            const float seat = S.P.valvetrainPa * S.rpm / 6000.0f, seatPa = seat * (1.0f - idling);
            if (seats && idling > 0) {   // no two alike: 6 dB either way at most
                const float hit = seats * idling * std::max(seat, S.P.idleBlockPa * std::min(S.rpm / 500.0f, 1.0f))
                                * std::exp(0.35f * std::min(std::max(S.knockRng.Gauss(), -2.0f), 2.0f));
                S.knockEnv = std::sqrt(S.knockEnv * S.knockEnv + hit * hit);
                for (State::Mode& m : S.modes) m.lean = kBlockCoherent + kBlockScatter * S.knockRng.Gauss();
            }
            if (seats && seatPa > 0) {
                float kick = seats * seatPa * (0.8f + 0.4f * S.valveRng.Uni());
                for (State::Mode& m : S.modes) m.y1 += kick * m.kick * (kBlockCoherent + kBlockScatter * S.valveRng.Gauss());
            }
            // The gas leaving a valve that has just opened is a jet: its thrust, 2 dp x the open area, is unsteady, and the
            // unsteady part leaves along the port as a wave (half each way). It follows each blowdown, strong or weak.
            if (valveJet != 0 && ae > 0) e.out += valveJet * std::max(S.cyls[i].p - e.pMean, 0.0f) * std::min(ae / e.area, 1.0f);
            S.exh.SetPortOut(i, e.out);
            S.intk.SetPortOut(i, in.out);
            if (e.mdot > 0) { S.hAcc += e.mdot * S.cyls[i].T; S.mAcc += e.mdot; }
            flowIn -= in.mdot;
        }
        if (S.shiftCut > 0) S.shiftCut -= dt;   // count the full cut from the gear edge, including its first block
        S.intakeFlow += (flowIn - S.intakeFlow) * aFlow;
        S.flowCyc += (flowIn - S.flowCyc) * S.aCyc;
        float junctionNoise = S.trim.junctionNoise >= 0 ? S.trim.junctionNoise : S.P.junctionNoise;
        if (S.trim.junctionNoise < 0 && S.P.cabinJunctionNoise >= 0) {   // crossfades with the change of view
            const float inside = std::min(std::max(S.rcvW[1] + S.rcvW[2], 0.0f), 1.0f);
            junctionNoise = junctionNoise * (1.0f - inside) + S.P.cabinJunctionNoise * inside;
        }
        for (State::DumpNoise& d : S.dump) {   // every junction and volume: this also clears last sample's sources
            Node& nd = d.net->Nodes()[d.node];   // dump of the last Scatter
            nd.qSrc = 0;
            if (junctionNoise <= 0) continue;
            if (d.still) { S.noise.Gauss(); continue; }   // its draw all the same: the others keep theirs
            d.w += nd.dumpW; d.wu += nd.dumpU; d.wd += nd.dumpD;
            nd.qSrc = junctionNoise * std::sqrt(nd.dumpW * d.sy) * d.norm * d.lp2.Run(d.lp1.Run(d.bp.Run(S.noise.Gauss())));
        }
        float outletFlow = 0;
        if (S.exh.BangNode() >= 0 && !S.bangs.empty()) {
            float q = 0;
            for (State::Bang& b : S.bangs) {
                if (b.wait > 0) { b.wait -= dt; continue; }
                if (b.t == 0) ++S.exhaustPops;
                // The flame front accelerates, then runs out of mixture: x^3 (1 - x), integral dv. It ends at q = 0
                // (the x^3 ramp alone stopped at its peak, a step in q and a click in the radiated dq/dt).
                float x = b.t / b.dur;
                q += 20.0f * b.dv / b.dur * x * x * x * (1.0f - x);
                if (S.outletSharePerMouth > 0 && b.t < b.width) {
                    // A local release has a fast rise and a tapered decay. The integral
                    // of 168*x^2*(1-x)^5 is one; flow and slope vanish at both ends.
                    const float width = b.width;   // shorter expansion near the open end
                    const float u = b.t / width, end = 1.0f - u, e2 = end * end;
                    outletFlow += 168.0f * b.dv / width * u * u * e2 * e2 * end;
                }
                b.t += dt;
            }
            S.bangs.erase(std::remove_if(S.bangs.begin(), S.bangs.end(), [](const State::Bang& b) { return b.wait <= 0 && b.t >= b.dur; }),
                          S.bangs.end());
            S.exh.Nodes()[S.exh.BangNode()].qSrc += q * (1.0f - S.P.afterfireOutletShare);
        }
        float housing = 0, chirp = 0;
        if (S.intk.Compressor() >= 0 && S.P.whistlePa > 0 && S.spool > 0.01f) {
            // Blade-pass tone, its frequency with the shaft speed (the shaft model's own with turboBlades; else the spool
            // between whistleMinHz and whistleMaxHz), a slow wander, and a second harmonic; the blades' loading
            // (~ throttle) sets its level with the spool. q = p sum(Y) puts p at the node.
            float f = S.shaft && S.P.turboBlades > 0 ? S.turbo.WhistleHz(S.P.turboBlades) + 400.0f * S.whJit.Run(S.whistleRng.Gauss())
                                                     : S.P.whistleMinHz + (S.P.whistleMaxHz - S.P.whistleMinHz) * S.spool + 400.0f * S.whJit.Run(S.whistleRng.Gauss());
            f = std::min(std::max(f, 20.0f), 0.45f * S.fs);
            S.whPhase += f * dt;
            S.whPhase -= std::floor(S.whPhase);
            // The tone's rms is sqrt((0.8^2 + 0.2^2) / 2): divided out, so whistlePa is the pressure's rms.
            constexpr float kToneRms = 0.58310f;
            float tone = 0.8f * std::sin(2.0f * kPi * S.whPhase) + 0.2f * std::sin(4.0f * kPi * S.whPhase);
            float pa = S.P.whistlePa / kToneRms * S.spool * S.spool * (0.25f + 0.75f * S.thr * std::max(S.pull, 0.0f)) * std::max(S.trim.turbo, 0.0f);
            S.intk.Nodes()[S.intk.Compressor()].qSrc += pa * tone * S.compSy;
            if (S.intk.Compressors().size() > 1) {
                S.TwinWhistle(f, pa, dt);
            }
        }
        float blCase = 0;   // the blower's casing and timing gears, Pa at 1 m (into the housing's path below)
        if (S.blower || S.twinBlowerSound) {
            // The pockets, crank-locked (the instantaneous crank speed x the belt): as each opens to the delivery, gas at
            // the delivery pressure flows back to fill it, dV = Vpocket dp / (gamma p2), a raised-cosine pulse over
            // superchargerPulseWidth of the time between pockets. Its mean is the blower's steady flow (the control
            // rate's); what rides on it goes into the delivery side. The inlet side sees the pockets' intake ripple.
            const float delivery = S.blower ? S.sc.Delivery() : kAtm + S.blLoad * 1e5f;
            S.blP2 += (delivery - S.blP2) * aRpm;
            const float nRev = std::max(rpmNow, 0.0f) / 60.0f * S.P.superchargerRatio;
            const int pk = S.blowerPockets;
            S.blPh += (double)nRev * pk * dt;
            S.blPh -= std::floor(S.blPh);
            const float x = (float)S.blPh, w = S.P.superchargerPulseWidth;
            const float s = x < w ? (1.0f - std::cos(2.0f * kPi * x / w)) / w : 0.0f;   // mean 1 over a pocket
            const float dp = std::max(S.blP2 - kAtm, 0.0f);
            if (S.blower) {
                S.blQ += (S.sc.VolumeRate() - S.blQ) * aRpm;
                const float qMean = S.sc.PocketLitres() * 1e-3f * dp / (1.4f * std::max(S.blP2, 1000.0f)) * nRev * pk;
                const float pul = std::max(S.P.superchargerPulsation, 0.0f) * std::max(S.trim.turbo, 0.0f);
                Node& bn = S.intk.Nodes()[S.intk.Blower()];
                bn.qSrc -= pul * qMean * (s - 1.0f);
                bn.qSrcAhead = -std::max(S.P.superchargerInletRipple, 0.0f) * std::max(S.trim.turbo, 0.0f) * S.blQ * std::sin(2.0f * kPi * x);
            }
            const float speed = nRev * 60.0f / 10000.0f;   // re the levels' 10000 blower rpm
            if (S.P.superchargerHousingPa > 0)
                blCase += S.P.superchargerHousingPa * (s - 1.0f) / std::sqrt(1.5f / w - 1.0f) * (dp / 1e5f) * speed;
            if (S.P.superchargerGearTeeth > 0 && S.P.superchargerGearPa > 0) {
                // The rotor timing gears' mesh: a tone and its second harmonic, with the narrow band of their transmission
                // error; with the speed squared, and only partly with the load (it stays on a closed throttle).
                S.blGearPh += (double)nRev * S.P.superchargerGearTeeth * dt;
                S.blGearPh -= std::floor(S.blGearPh);
                const float g = 2.0f * kPi * (float)S.blGearPh;
                const float tone = (std::sin(g) + 0.35f * std::sin(2.0f * g)) / 0.7492f;
                const float nb = S.blNB.Run((S.twinBlowerSound ? S.twinGearRng : S.turboRng).Bi()) * S.blNbNorm;
                blCase += S.P.superchargerGearPa * speed * speed * (0.6f + 0.4f * std::min(S.blLoad, 1.0f)) * (0.8f * tone + 0.45f * nb);
            }
        }
        if (S.turboSrc) {
            // The housing radiates the blade-pass tone into the bay; the bypass valve's relief flow hisses; past the
            // surge line the flow reverses in bursts (flutter, ~20 Hz); the open wastegate's jet hisses.
            const float trimT = std::max(S.trim.turbo, 0.0f);
            if (S.shaft) {
                const float shaftShare = std::min(S.turbo.ShaftRpm() / std::max(S.P.turboMaxRpm, 1.0f), 1.0f);
                if (S.P.turboHousingPa > 0 && S.P.turboBlades > 0) {
                    S.housePh += std::min(S.turbo.WhistleHz(S.P.turboBlades), 0.45f * S.fs) * dt;
                    S.housePh -= std::floor(S.housePh);
                    housing += S.P.turboHousingPa * shaftShare * shaftShare * std::sin(2.0f * kPi * S.housePh);
                }
                S.bovEnv += (S.turbo.ReliefFlow() - S.bovEnv) * (1.0f - std::exp(-dt / 0.01f));
                if (S.P.bypassPa > 0 && S.bovEnv > 1e-5f) housing += S.P.bypassPa * S.bovEnv * 3.0f * S.bovBP.Run(S.turboRng.Gauss());
                if (S.P.surgePa > 0 && S.turbo.Surging()) {
                    S.surgePh += 20.0f * dt; S.surgePh -= std::floor(S.surgePh);
                    housing += S.P.surgePa * (0.5f + 0.5f * std::sin(2.0f * kPi * S.surgePh)) * S.bovBP.Run(S.turboRng.Gauss()) * 3.0f;
                }
            } else if (S.P.turbo) {
                // Map model. The spool whine follows the spool alone (not the pedal), so it is heard running down on a
                // lift; its pitch is the whistle's, an octave down (the housing passes the shaft's lower orders).
                if (S.P.turboHousingPa > 0 && S.spool > 0.01f) {
                    const float f = 0.5f * (S.P.whistleMinHz + (S.P.whistleMaxHz - S.P.whistleMinHz) * S.spool);
                    S.housePh += std::min(f, 0.45f * S.fs) * dt;
                    S.housePh -= std::floor(S.housePh);
                    housing += S.P.turboHousingPa * 1.4142f * S.spool * S.spool *
                               (0.85f * std::sin(2.0f * kPi * S.housePh) + 0.15f * std::sin(4.0f * kPi * S.housePh));
                }
                // The bypass valve's vent: the charge pipe's air out in ~0.2 s (0.25 kg/s: a full-load flow).
                if (S.P.bypassPa > 0 && S.ventEnv > 1e-3f) housing += S.P.bypassPa * 0.25f * S.ventEnv * 3.0f * S.bovBP.Run(S.turboRng.Gauss());
                // Surge flutter: bursts of reversed flow through the wheel, each a sharp chuff that dies away, ~24 a
                // second at first and slowing to ~9 as the pipe empties.
                if (S.P.surgePa > 0 && S.P.surgeHz > 0 && (S.surgeEnv > 0.2f * S.surgeEnv0 || S.chirpAmp > 1e-4f) && S.surgeEnv0 > 0) {
                    // As chirps (measured on the Fabia RS Rally2's roadside recording): 3-5 short tones with a second
                    // harmonic and some breath, ~14 a second slowing to ~7, the pitch falling ~15% as the wheel slows.
                    const float rel = S.surgeEnv / S.surgeEnv0;
                    const bool on = rel > 0.2f;
                    S.surgePh += (5.0f + 9.0f * rel) * dt;
                    if (S.surgePh >= 1.0f && on) {
                        S.surgePh -= 1.0f + 0.25f * S.turboRng.Bi();
                        S.surgeBurst = (0.75f + 0.25f * S.turboRng.Uni()) * std::sqrt(rel);
                        S.chirpHz = S.P.surgeHz * (0.82f + 0.18f * rel) * (1.0f + 0.015f * S.turboRng.Bi());
                    }
                    S.surgeBurst *= std::exp(-dt / 0.014f);
                    S.chirpAmp += (S.surgeBurst - S.chirpAmp) * (1.0f - std::exp(-dt / 0.003f));
                    S.chirpHz *= 1.0f - 1.5f * dt;   // each chirp droops a little
                    S.chirpPh += std::min(S.chirpHz, 0.45f * S.fs) * dt;
                    S.chirpPh -= std::floor(S.chirpPh);
                    const float x = 2.0f * kPi * S.chirpPh;
                    chirp = S.P.surgePa * S.surgeEnv0 * S.surgeGain * S.chirpAmp * 1.4142f *
                               (std::sin(x) + 0.2f * std::sin(2.0f * x) + 0.8f * S.bovBP.Run(S.turboRng.Gauss()));
                } else if (S.P.surgePa > 0 && S.P.surgeHz <= 0 && S.surgeEnv > 0.01f) {
                    const float rel = S.surgeEnv / std::max(S.surgeEnv0, 1e-3f);
                    S.surgePh += (9.0f + 15.0f * rel) * dt;
                    if (S.surgePh >= 1.0f) { S.surgePh -= 1.0f; S.surgeBurst = 0.7f + 0.3f * S.turboRng.Uni(); }
                    S.surgeBurst *= std::exp(-dt / 0.012f);
                    const float n = S.turboRng.Gauss();
                    housing += S.P.surgePa * S.surgeGain * S.surgeEnv * S.surgeBurst * 3.0f * (S.surgeBP.Run(n) + 0.6f * S.bovBP.Run(n));
                } else { S.surgePh = 1.0f; S.surgeBurst = S.chirpAmp = 0; }   // the next lift starts with a burst
            }
            // Wastegate: the gate's jet into the turbine outlet, broadband, ~ the square of its opening.
            S.wgEnv += (S.wgOpen - S.wgEnv) * (1.0f - std::exp(-dt / 0.04f));
            if (S.P.wastegatePa > 0 && S.wgEnv > 1e-3f) {
                const float n = S.turboRng.Gauss();
                const float jet = S.P.wastegatePa * S.wgEnv * S.wgEnv * 2.5f * (S.wgBP.Run(n) + 0.5f * S.wgBP2.Run(n));
                if (S.wgNode < 0) housing += jet;
                else S.exh.Nodes()[S.wgNode].qSrc += jet * trimT * S.wgSy;
            }
            housing += blCase;
            housing *= trimT / S.paPerFs;
            chirp *= trimT / S.paPerFs;
        }
        S.exh.Scatter();
        if (S.intk.Throttle() >= 0) S.intk.Nodes()[S.intk.Throttle()].qSrc += S.thrQ > 0 ? S.thrQ * S.thrJet.Run(S.throttleRng.Gauss()) : 0.0f;
        S.intk.Scatter();

        // ---- Sources (pressure x distance per full scale, Pa m / paPerFs) into their emitters ----
        // Compact-source radiation at the existing tailpipe position. The coupling
        // accounts for the expansion vented as bulk flow rather than radiated pressure.
        float outletPop = 0.095f * srcGain * S.outletGain * S.outletSharePerMouth * (outletFlow - S.outletFlowPrev);
        S.outletFlowPrev = outletFlow;
        if (S.P.afterfireCrack > 0 && S.outletSharePerMouth > 0) {
            // The burning gas breaks up as it leaves: noise that follows the pulse's front and dies away.
            S.crackEnv = std::max(std::fabs(outletPop), S.crackEnv * S.crackDecay);
            outletPop += S.P.afterfireCrack * S.crackNorm * S.crackEnv * S.crackLp2.Run(S.crackLp.Run(S.crackHp.Run(S.crackRng.Gauss())));
        }
        float srcExh = 0, srcInt = 0;
        float* wave = waves_ && !waves_->ended.load(std::memory_order_relaxed) ? S.waveSum : nullptr;   // the recording's sources, in DescribeWaves' order
        for (State::Radiator& r : S.rad) {
            float q = r.net->Nodes()[r.node].q;
            float tr = r.net == &S.exh ? trimExh : trimInt;
            float s = srcGain * (q - r.qPrev);
            r.qPrev = q;
            if (S.P.jetNoise > 0) {
                const Pipe& pp = r.net->Pipes()[r.net->Nodes()[r.node].pipes[0]];
                float u = q / pp.area;
                r.u2 += (double)u * u;
                float au = std::fabs(u);
                s += r.jetSrc * au * au * au * r.jetNorm * r.jet.Run(S.jetRng.Gauss());
            }
            if (r.remix.On()) s = r.remix.Run(s, vCos, vSin);   // [voicing.exhaust]: each order to the recordings' balance
            if (r.bright) {
                // Outside only: the shelf's share of the pulse (its own harmonics from the corner up) and the pulse's
                // roughness, which follows the pulse's envelope (more of it where a pulse stands over the running mean:
                // a bang cracks) and the load.
                float b = r.brightShelf.Run(s) - s;
                if (S.brRasp > 0) {
                    const float e = r.brEnv.Run(std::fabs(s)), slow = r.brSlow.Run(e);
                    const float m = e * std::min(e / (slow + 1e-9f), kRaspCrest);
                    const float load = 0.4f + 0.6f * std::min(std::max(S.thr, 0.0f), 1.0f) * std::max(S.pull, 0.0f);
                    // Shaped after the pulse has modulated it: the band stays the filters' however sharp the pulse is.
                    b += S.brRasp * load * r.brLp2.Run(r.brLp1.Run(r.brHp2.Run(r.brHp.Run(m * S.brightRng.Gauss()))));
                }
                r.brightPath.Push(tr * brightTrim * b);
            }
            if (hifiOn && r.net == &S.exh) {
                // The pulse's own highs: at the open end the flow's roughness rides on each pulse, so the highs come and go
                // with it and fuse with the note, where a steady noise floor reads as hiss beside a dull tone.
                const float env = r.raspEnv.Run(std::fabs(s));
                s += hifi * kRasp * env * r.raspLp.Run(r.raspHp.Run(S.hifiRng.Gauss()));
            }
            if (r.net == &S.exh) s += outletPop;
            r.path.Push(tr * s);
            if (wave) *wave++ += tr * s;
            (r.net == &S.exh ? srcExh : srcInt) += tr * s;
        }
        if (S.knockEnv > 1e-6f) {
            const float x = S.knockLp.Run(S.knockHp.Run(S.knockEnv * S.knockNorm * S.knockRng.Gauss()));
            S.knockEnv *= S.knockDecay;
            for (State::Mode& m : S.modes) m.y1 += x * m.kick * m.lean;
        }
        float blk = 0;
        for (State::Mode& m : S.modes) {
            float y = m.c1 * m.y1 + m.c2 * m.y2;
            m.y2 = m.y1; m.y1 = y;
            blk += y;
        }
        // The modes are kicked one way only (a seating valve, a pressure rise), and a two-pole resonator passes the mean
        // of its kicks: a constant pressure no source radiates. In the car it stood at 4-8% of full scale under the
        // sound (the body's mass law passes it whole), took headroom and thumped on every fade.
        blk = S.blockDc.Run(blk);
        const float blockSrc = blk * trimMech / S.paPerFs;   // the block's pressure at 1 m
        S.blockPath.Push(blockSrc);
        const float castSrc = S.structure.Run(S.cyls, (float)S.phase, S.rpm) * trimMech / S.paPerFs;
        S.castPath.Push(castSrc);
        float mechSrc = blockSrc + castSrc;
        if (!S.walls.Empty()) {   // the exhaust's walls, after its open ends in the same trim and stem
            const auto wall = S.walls.Run(S.exh);
            for (int i = 0; i < S.walls.Groups(); ++i) {
                const float x = wall[i] * trimExh / S.paPerFs;
                S.wallPath[i].Push(x);
                srcExh += x;
                if (wave) *wave++ += x;
            }
        }
        if (wave) { *wave++ += castSrc; *wave++ += blockSrc; *wave++ += housing + chirp; }
        // Gearbox: whines, rattle and clunk then out of the casing as air and into the body.
        // Always run (its draws and filters advance the same whatever the trim), scaled by the trim at the end.
        float gbx = 0;
        {
            S.gF1 += (S.tF1 - S.gF1) * S.aSlow;
            S.gF2 += (S.tF2 - S.gF2) * S.aSlow;
            S.gA1 += (S.tA1 - S.gA1) * S.aSlow;
            S.gA2 += (S.tA2 - S.gA2) * S.aSlow;
            S.rattleAmp += (S.tRattle - S.rattleAmp) * S.aSlow;
            // Transmission error (tooth spacing and profile errors, shaft deflection) wanders the mesh pitch.
            float te1 = S.teLP1.Run(S.gears.Bi()) * 25.0f * S.P.whineJitter;
            float te2 = S.teLP2.Run(S.gears.Bi()) * 25.0f * S.P.whineJitter;
            S.gPh1 += S.gF1 * (1.0f + te1) * dt; S.gPh1 -= std::floor(S.gPh1);
            S.gPh2 += S.gF2 * (1.0f + te2) * dt; S.gPh2 -= std::floor(S.gPh2);
            S.gPhShaft += S.gF1 / std::max(1.0f, S.gZ) * dt; S.gPhShaft -= std::floor(S.gPhShaft);
            const float tw = 2.0f * kPi, nb = std::min(std::max(S.P.whineNoise, 0.0f), 1.0f);
            float w1 = (1.0f - nb) * (std::sin(tw * S.gPh1) + 0.35f * std::sin(2.0f * tw * S.gPh1) + 0.1f * std::sin(3.0f * tw * S.gPh1))
                     + nb * S.whineNB1.Run(S.gears.Bi()) * S.nbNorm1;
            float w2 = (1.0f - nb) * (std::sin(tw * S.gPh2) + 0.3f * std::sin(2.0f * tw * S.gPh2))
                     + nb * S.whineNB2.Run(S.gears.Bi()) * S.nbNorm2;
            if (S.P.finalWhine2Gain > 0) {
                S.gPh3 += S.gF2 * S.P.finalWhine2Ratio * (1.0f + te1) * dt; S.gPh3 -= std::floor(S.gPh3);
                w2 += S.P.finalWhine2Gain * std::sin(tw * S.gPh3);
            }
            gbx = S.gA1 * w1 * (1.0f + 0.25f * std::sin(tw * S.gPhShaft)) + S.gA2 * w2;
            float knock = 0;
            for (float& w : S.rattleWait)
                if (w > 0 && (w -= 1.0f) <= 0) {
                    w = 0;
                    knock += (0.2f + 0.8f * S.rattleRng.Uni()) * 12.5f * S.rattleAmp;   // many small ones: a chatter, not ticks
                    for (float& m : S.rattleW) m = S.rattleRng.Gauss();
                }
            knock = S.knockLP2.Run(S.knockLP1.Run(knock)) * 6.0f;   // tooth contact lasts ~0.3 ms, not one sample
            for (int k = 0; k < kRattleModes; ++k) gbx += kRattleLevel * S.rattleRes[k].Run(knock * S.rattleW[k]);
            float ce = S.clunkExc;
            S.clunkExc = 0;
            gbx += S.clunk[0].Run(ce) + S.clunk[1].Run(ce) * 0.7f + S.clunk[2].Run(ce) * 0.4f + S.thump.Run(ce) * 1.5f;
            gbx *= trimGbx;
        }
        S.gearPath.Push(gbx * S.gearOut);
        if (wave) *wave++ += gbx * S.gearOut;
        // Road layer: outside from each axle's tyres over its own path; on board (outside the body) as spread over the
        // car, plus the wind over the body; the wind alone for a car-mounted camera.
        float roadIn = 0;
        S.windOut = 0;
        for (State::Band& b : S.band)
            if (b.gainIn > 0 || b.gainWind > 0) {
                float x = b.norm * b.bp.Run(S.roadRng.Gauss());
                roadIn += b.gainIn * x;
                S.windOut += b.gainWind * x;
            }
        {
            float tf = 0, tr = 0;
            S.tyres.Run(tf, tr);
            S.roadPath[0].Push(tf);
            S.roadPath[1].Push(tr);
            if (wave) { wave[5] += tf; wave[6] += tr; }   // after the ancillaries and the brakes, still to come
            if (stems && stems->tyres) stems->tyres[k] = tf + tr;
            if (stems && stems->wind) stems->wind[k] = S.windOut;
        }
        // Ancillaries (their own draws).
        float ancSig[3] = {0, 0, 0};
        if (S.P.fanGain > 0 && S.coolantFanSpeed > 1e-3f) {
            // 7-blade radiator fan at ~2800 rpm: blade pass ~330 Hz over broadband blade noise.
            float bpf = 327.0f * S.coolantFanSpeed * (1.0f + 0.01f * S.fanWobble.Run(S.anc.Bi()) * 40.0f);
            S.fanPh += bpf * dt; S.fanPh -= std::floor(S.fanPh);
            float tone = std::sin(2.0f * kPi * S.fanPh) + 0.4f * std::sin(4.0f * kPi * S.fanPh);
            ancSig[0] = (0.35f * tone + 2.5f * S.fanBP.Run(S.anc.Bi())) * S.P.fanGain * S.coolantFanSpeed * S.coolantFanSpeed;
        }
        if (S.P.diffFanGain > 0 && S.diffFanSpeed > 1e-3f) {
            // Small 5-blade cooler fan at ~3600 rpm: ~300 Hz blade pass, brighter noise.
            S.diffFanPh += 300.0f * S.diffFanSpeed * dt; S.diffFanPh -= std::floor(S.diffFanPh);
            ancSig[1] = (0.3f * std::sin(2.0f * kPi * S.diffFanPh) + 2.0f * S.diffFanBP.Run(S.anc.Bi())) * S.P.diffFanGain *
                        S.diffFanSpeed * S.diffFanSpeed;
        }
        if (S.P.fuelPumpGain > 0 && S.pumpRun > 1e-3f) {
            // Two brushed lift pumps a few percent apart in speed: their whines beat at ~25 Hz.
            const float pf[2] = {550.0f, 575.0f};
            float pump = 0;
            for (int i = 0; i < 2; ++i) {
                S.pumpPh[i] += pf[i] * dt; S.pumpPh[i] -= std::floor(S.pumpPh[i]);
                pump += std::sin(2.0f * kPi * S.pumpPh[i]) + 0.3f * std::sin(6.0f * kPi * S.pumpPh[i]);
            }
            ancSig[2] = (0.5f * pump + 0.6f * S.pumpBP.Run(S.anc.Bi())) * S.P.fuelPumpGain * S.pumpRun;
        }
        float ancSum = 0;
        for (int i = 0; i < 3; ++i) {
            if (!S.ancPath[i].Taps() || S.ancPath[i].MaxDelay() < 100) continue;
            float x = ancSig[i] * S.P.ancillaryPa * trimAnc / S.paPerFs;
            S.ancPath[i].Push(x);
            ancSum += x;
            if (wave) wave[i] += x;
        }
        if (S.turboSrc) S.turboPath.Push(housing);
        if (S.chirpSrc) S.chirpPath.Push(chirp);
        float brakeSrc = 0;
        {
            float bf, br, bc;
            S.brakes.Run(bf, br, bc);   // always run: its state advances the same whatever the trim
            const float tb = std::max(S.trim.brakes, 0.0f);
            S.brakePath[0].Push(bf * tb * S.brakeOut);
            S.brakePath[1].Push(br * tb * S.brakeOut);
            brakeSrc = (bf + br) * tb * S.brakeOut;
            S.brakeStruct = bc * tb * S.brakeIn;
            if (wave) {
                wave[3] += bf * tb * S.brakeOut; wave[4] += br * tb * S.brakeOut;
                if (++S.waveTick == WaveCapture::kEvery) { S.waveTick = 0; S.RecordWaves(*waves_); }
            }
        }

        // ---- Paths: every source to the exterior receiver, the field feeds and the cabin entries ----
        float pl = 0, pr = 0, gl = 0, gr = 0, ol = 0, orr = 0, ogl = 0, ogr = 0, feed = 0, oldFeed = 0, carFeed = 0, headOut = 0;
        float ent[3] = {0, 0, 0};
        const bool fading = S.cutLeft > 0;
        for (State::Source& sr : S.srcs) {
            Emitter& e = *sr.e;
            // Each left/right pair through one call site: two inlined copies of Read may be compiled with a different
            // summation order (32-bit build), and a mono pair (stereoWidth 0) then differed by an ulp on ~18% of samples.
            auto pair = [&e](int left, float& l, float& r) {
                float y[2];
                for (int c = 0; c < 2; ++c) y[c] = e.Read(left + c);
                l += y[0]; r += y[1];
            };
            pair(State::kExtL, pl, pr); feed += e.Read(State::kFeed);
            if (S.world) {
                pair(State::kGndL, gl, gr);
                if (fading) {
                    pair(State::kOldL, ol, orr);
                    pair(State::kOldGndL, ogl, ogr); oldFeed += e.Read(State::kOldFeed);
                }
            }
            carFeed += e.Read(State::kCarFeed);
            headOut += e.Read(State::kHead);
            for (int i = 0; i < 3; ++i) ent[i] += e.Read(State::kEntry0 + i);
        }
        // The cut's fade: complementary raised cosine (the gains add to one).
        float wNew = 1, wO = 0;
        if (fading) {
            --S.cutLeft;
            wO = 0.5f + 0.5f * std::cos(kPi * (1.0f - (float)S.cutLeft / S.cutN));
            wNew = 1.0f - wO;
            S.wOld = wO;
            if (S.cutLeft == 0) {
                S.wOld = 0;
                for (State::Source& sr : S.srcs)   // the old shot retires: its paths stop reading
                    for (int t : {State::kOldL, State::kOldR, State::kOldGndL, State::kOldGndR, State::kOldFeed}) sr.e->Mute(t);
            }
        }
        // Car-mounted exterior roles: the wind on the mount and the body's vibration (the block's, band-limited), per shot.
        const float vibIn = S.vibLp.Run(S.vibHp.Run(mechSrc));
        auto extra = [&](es::ListenerRole r) {
            if (r == es::ListenerRole::Bonnet || r == es::ListenerRole::Bumper)
                return S.windOut + (r == es::ListenerRole::Bonnet ? S.P.bonnetVibration : S.P.bumperVibration) * vibIn;
            return 0.0f;
        };
        const float exNew = S.world ? extra(S.role) : 0.0f, exOld = fading ? extra(S.roleOld) : 0.0f;
        float dirL = wNew * (pl + exNew) + wO * (ol + exOld), dirR = wNew * (pr + exNew) + wO * (orr + exOld);
        float gndL = wNew * gl + wO * ogl, gndR = wNew * gr + wO * ogr;
        float fieldL = 0, fieldR = 0, carField = 0;
        if (S.outdoorGain > 0) {   // the surroundings answer the sources; the car sits in its own field around it
            S.outdoor.Run(S.outdoorGain * S.outdoorLp.Run(S.outdoorHp.Run(wNew * feed + wO * oldFeed)), fieldL, fieldR);
            float cl, cr;
            S.outdoorCar.Run(S.outdoorGain * S.outdoorCarLp.Run(S.outdoorCarHp.Run(carFeed)), cl, cr);
            carField = 0.5f * (cl + cr);
        }
        float extL = dirL + gndL + fieldL, extR = dirR + gndR + fieldR;
        if (S.outLpHz > 0) {   // the high cut, on what the outside mics hear (the cabin is not filtered)
            float* o[2] = {&extL, &extR};
            for (int c = 0; c < 2; ++c) {
                float x = *o[c], y = S.rb0 * x + S.lz[c][0];
                S.lz[c][0] = S.rb1 * x - S.ra1 * y + S.lz[c][1];
                S.lz[c][1] = S.rb2 * x - S.ra2 * y;
                *o[c] = y;
            }
        }
        {
            float agcShare = 0.0f;
            if (S.trim.cameraAgc > 0.0f) {
                float dCam = 0.0f;
                bool placed = false;
                if (S.world) {
                    placed = S.role == es::ListenerRole::Exterior && !S.worldFromMount;
                    dCam = S.micDist;
                } else if (S.in.listenerSet) {
                    placed = true;
                    dCam = std::sqrt(S.in.listenerX * S.in.listenerX + S.in.listenerY * S.in.listenerY + S.in.listenerZ * S.in.listenerZ);
                }
                if (placed && dCam > 6.5f) {
                    const float u = std::clamp((dCam - 6.5f) / (14.0f - 6.5f), 0.0f, 1.0f);
                    agcShare = std::clamp(S.trim.cameraAgc, 0.0f, 1.0f) * u * u * (3.0f - 2.0f * u);
                }
            }
            if (agcShare > 0.0f || std::fabs(S.camAgc.g - 1.0f) > 1e-4f) S.camAgc.Run(extL, extR, agcShare);
        }
        if (S.replayTracksideGain != 1.0f) {
            const bool trackside = S.in.source == 1 && S.world && S.role == es::ListenerRole::Exterior && !S.worldFromMount;
            const float target = trackside ? S.replayTracksideGain : 1.0f;
            S.replayTracksideLevel += (target - S.replayTracksideLevel) * aFade;
            extL *= S.replayTracksideLevel;
            extR *= S.replayTracksideLevel;
        }
        // ---- Cabin: each entry through the body (its own filter), then to the receivers ----
        const float h = headOut + roadIn + carField;   // outside the body at the head, as before (the pressure chamber)
        const float mono = S.cabinScale * (S.massLawHead.Run(h) + S.leak * h);
        for (int i = 0; i < 3; ++i) {
            const float p = ent[i] + std::sqrt(kEntryShare[i]) * (roadIn + carField);
            S.entry[i].Push(S.cabinScale * (S.massLaw[i].Run(p) + S.leak * p));
        }
        float torque = 0;
        for (const Cylinder& c : S.cyls) torque += c.torque;
        S.torqueAcc += torque; ++S.torqueN;
        float structure = trimMech * S.structGain * S.panel2.Run(S.panel1.Run(S.torqueHp.Run(torque))) + S.gearIn * gbx + S.brakeStruct;
        if (S.rockGain[0] > 0 || S.rockGain[1] > 0) {   // the pistons' rocking couple through the mounts: orders 1 and 2 of the crank
            const float r = S.rpm / std::max(S.P.rockingRpm, 100.0f), rise = std::min(r * r, 1.0f), a = S.phase * (kPi / 180.0f);
            structure += trimMech * rise * (S.rockGain[0] * std::cos(a) + S.rockGain[1] * std::cos(2.0f * a));
        }
        float lo, lateL, lateR;
        S.cabin.Field(mono + structure, lateShare, lo, lateL, lateR);
        float cab[2][2];
        const float dry = S.cabin.Dry();
        const float aPow = 1.0f / (2.0f * S.fs);   // the level followers' 2 s
        const float ref = S.hiRef.Hi(mono + structure);
        S.pRef += (ref * ref - S.pRef) * aPow;
        for (int r = 0; r < 2; ++r) {
            if (r == 1 && S.rcvW[2] == 0 && !captureReceivers) { cab[1][0] = cab[1][1] = 0; continue; }
            float pd = 0, pe = 0;
            for (int pt = 0; pt < 2; ++pt) {
                float dir = structure, early = structure;   // the structure-borne part: no direction, in every share
                for (int i = 0; i < 3; ++i) {
                    const int base = (r * 2 + pt) * kImages;
                    dir += S.entry[i].Read(base);
                    for (int im = 1; im < kImages; ++im) early += S.entry[i].Read(base + im);
                }
                const float hd = S.hiDir[r][pt].Hi(dir), he = S.hiEarly[r][pt].Hi(early);
                pd += 0.5f * hd * hd; pe += 0.5f * he * he;
                float y = lo + dry * S.gDir[r] * hd + earlyGain * S.gEarly[r] * he + (pt == 0 ? lateL : lateR);
                if (S.cabinModeOn) y = S.cabinMode[r][pt].Run(y);
                if (S.cabinEqOn) {
                    std::vector<es::ac::Peaking>& eq = S.cabinEq[r][pt];
                    for (size_t b = 0; b < eq.size(); ++b) {
                        const float f = eq[b].Run(y);   // always run: its state stays current when the setting changes
                        y = hifiOn && S.cabinEqChain[b] ? y + (1.0f - hifi) * (f - y) : f;
                    }
                }
                cab[r][pt] = y;
            }
            S.pDir[r] += (pd - S.pDir[r]) * aPow;
            S.pEarly[r] += (pe - S.pEarly[r]) * aPow;
            if (S.pRef > 1e-20) {
                S.gDir[r] = (float)std::min(std::max(std::sqrt(S.pRef / std::max(S.pDir[r], 1e-30)), 0.25), 4.0);
                S.gEarly[r] = (float)std::min(std::max(std::sqrt(S.pRef / std::max(S.pEarly[r], 1e-30)), 0.25), 4.0);
            }
        }
        if (S.remixCab.On()) {
            // [voicing.cabin]: the orders of the cabin receiver that plays (its two ears' mean, the correction to both).
            const int cr = S.rcvW[2] > S.rcvW[1] ? 1 : 0;
            const float m = 0.5f * (cab[cr][0] + cab[cr][1]);
            const float c = S.remixCab.Run(m, vCos, vSin) - m;
            cab[0][0] += c; cab[0][1] += c; cab[1][0] += c; cab[1][1] += c;
        }
        // ---- Receivers: weights (the role's fade), then the playback stages once ----
        if (S.rcvLeft > 0) {
            --S.rcvLeft;
            const float u = 0.5f - 0.5f * std::cos(kPi * (1.0f - (float)S.rcvLeft / S.rcvN));
            for (int i = 0; i < 3; ++i) S.rcvW[i] = S.rcvFrom[i] + (S.rcvTo[i] - S.rcvFrom[i]) * u;
        }
        float l = (S.rcvW[0] * extL + S.rcvW[1] * cab[0][0] + S.rcvW[2] * cab[1][0]) * S.fade * vol;
        float r = (S.rcvW[0] * extR + S.rcvW[1] * cab[0][1] + S.rcvW[2] * cab[1][1]) * S.fade * vol;
        if (stems) {
            const float src[Stems::kSources] = {srcExh, srcInt, mechSrc, housing + chirp, gbx * S.gearOut, ancSum, brakeSrc};
            for (int i = 0; i < Stems::kSources; ++i) if (stems->source[i]) stems->source[i][k] = src[i];
        }
        if (captureReceivers) {
            // The active cabin receiver (the driver unless the backseat plays); structure-borne = its direct, unshadowed
            // part through the same split; late = the late field; airborne = the rest, so the three add up exactly.
            const int cr = S.rcvW[2] > S.rcvW[1] ? 1 : 0;
            const float sAp = S.stemLo.Run(structure);
            const float sPart = 0.5f * (structure + sAp) + dry * 0.5f * (structure - sAp);
            const float rcvSt[Stems::kReceivers][2] = {
                {dirL, dirR}, {gndL, gndR}, {fieldL, fieldR},
                {cab[cr][0] - sPart - lateL, cab[cr][1] - sPart - lateR}, {sPart, sPart}, {lateL, lateR}};
            for (int i = 0; i < Stems::kReceivers; ++i)
                if (stems->receiver[i]) { stems->receiver[i][2 * k] = rcvSt[i][0]; stems->receiver[i][2 * k + 1] = rcvSt[i][1]; }
        }
        if (fadeOutFirst) {
            const float g = (float)--fadeOutLeft / fadeOutN;
            l *= g; r *= g;
        }
        S.loud.Run(l, r);
        S.lim.Run(l, r);
        limMin = std::min(limMin, S.lim.Gain());
        limHeld += S.lim.Gain() < 0.944f;   // more than 0.5 dB down
        sumSq += 0.5 * ((double)l * l + (double)r * r);
        out[2 * k] = std::min(std::max(l, -1.0f), 1.0f);
        out[2 * k + 1] = std::min(std::max(r, -1.0f), 1.0f);
    }

    clockNow_.store(S.clock);
    es::EngineStatus& st = S.st;
    st.rpm = S.rpm; st.throttle = S.thr; st.map = S.pMan; st.load = S.load;
    st.level = (float)std::sqrt(sumSq / std::max(n, 1));
    st.limiterMinGain = limMin; st.limiterShare = (float)limHeld / std::max(n, 1);
    st.tExit = S.tExit;
    float pExh = 0;
    for (int i = 0; i < nc; ++i) pExh += S.exh.PortPipe(i).pm;
    st.pExh = pExh / std::max(nc, 1);   // mean pressure in the exhaust runners
    st.cExh = std::sqrt(kGamma * kR * S.tExit);
    st.boost = S.spool;
    // Mean exhaust flow Mach: the fastest runner, the pipe(s) out of the node the runners meet at, the tail.
    st.machRunner = st.machOut = st.machTail = 0;
    st.machMax = 0;
    for (int i = 0; i < nc; ++i) st.machRunner = std::max(st.machRunner, S.exh.PortPipe(i).mach);
    for (const Network* net : {&S.exh, &S.intk})
        for (const Pipe& p : net->Pipes()) st.machMax = std::max(st.machMax, p.machRaw);
    for (const Pipe& p : S.exh.Pipes())
        if (S.exh.Nodes()[p.b].kind == NodeKind::Open) st.machTail = std::max(st.machTail, p.mach);
    // The pipe out of the node the runners meet at: a step (a head/manifold joint) is not that node, the flow runs
    // on through it, so the chain of steps is followed to the next real junction.
    for (int i = 0; i < nc; ++i) {
        int pipe = S.exh.PortPipeIndex(i);
        int node = S.exh.Pipes()[pipe].b;   // the node the runner ends at
        for (int guard = 0; guard < 16; ++guard) {
            const Node& nd = S.exh.Nodes()[node];
            if (!nd.step) break;
            int other = -1;
            for (int k : nd.pipes) if (k != pipe) other = k;
            if (other < 0) break;
            const Pipe& op = S.exh.Pipes()[other];
            pipe = other;
            node = op.a == node ? op.b : op.a;
        }
        for (const Pipe& p : S.exh.Pipes())
            if (p.a == node) st.machOut = std::max(st.machOut, p.mach);
    }
    float imep = 0, pmax = 0;
    for (const Cylinder& c : S.cyls) { imep += c.imep; pmax = std::max(pmax, c.pmax); }
    st.imep = imep / std::max(nc, 1); st.pmax = pmax;
    float ve = 0, res = 0, spark = 0, retard = 0;
    float resMax = 0;
    for (const Cylinder& c : S.cyls) {
        ve += c.mIvc * (1.0f - c.residual); res += c.residual; spark -= c.spark; retard += c.retard;
        resMax = std::max(resMax, c.residual);
    }
    st.spark = spark / std::max(nc, 1);
    st.knockRetard = retard / std::max(nc, 1);
    st.ve = ve / std::max(nc, 1) / (S.pMan / (kR * S.intakeT) * S.geom.vDisp);
    st.restrictorFloor = S.restrictorFloor;
    st.intakeFlow = S.intakeFlow;
    st.clamps = 0; st.outflowLimits = 0; st.clampMass = 0; st.clampEnergy = 0;
    for (const Cylinder& c : S.cyls) {
        st.clamps += c.clamps; st.outflowLimits += c.outflowLimits;
        st.clampMass += (float)c.clampMass; st.clampEnergy += (float)c.clampEnergy;
    }
    st.residual = res / std::max(nc, 1);
    st.residualMax = resMax;
    st.imep0 = S.cyls.empty() ? 0 : S.cyls[0].imep;
    st.cycles0 = S.cyls.empty() ? 0 : S.cyls[0].cycles;
    st.gear = S.in.gear;
    st.limiter = S.RevLimitShare() > 0 || S.AtLaunchLimit();
    st.als = S.alsActive || S.launch;
    st.role = S.world ? (int)S.role : 0;
    st.listenerDistance = S.world ? S.micDist : -1.0f;
    st.cuts = S.cuts;
    st.paused = S.in.paused;
    st.outOfRange = S.world && S.outOfRange;
    st.shaftRpm = S.shaft ? S.turbo.ShaftRpm() : S.blower ? S.sc.BlowerRpm() : 0.0f;
    st.compressorPr = S.shaft ? S.turbo.PressureRatio() : S.blower ? S.sc.PressureRatio() : 1.0f;
    st.superchargerPower = S.blower ? S.sc.Power() : 0.0f;
    st.turbinePr = S.shaft ? S.turbo.ExpansionRatio() : 1.0f;
    st.wastegate = S.turboSrc ? S.wgOpen : 0.0f;
    st.mapEdge = S.shaft ? S.turbo.MapEdge() : 0;
    st.turboNonConverged = S.shaft ? S.turbo.NonConverged() : 0;
    st.afterfireFuel = S.invFuel; st.afterfireOxygen = S.invOxygen; st.afterfireLastJ = S.afLastJ;
    st.afterfireEvents = S.afEvents; st.afterfireCause = S.afCause;
    st.brakeWear = S.brakes.Wear(0); st.brakeDiscC = S.brakes.DiscC(0);
    auto& motion = st.motion;
    motion.crankDeg = S.phase; motion.speedKph = S.kph; motion.gearTurns = S.gPhShaft;
    motion.fanBladePhase = S.fanPh; motion.diffFanBladePhase = S.diffFanPh; motion.pumpPhase = S.pumpPh[0];
    motion.fanSpeed = S.coolantFanSpeed; motion.diffFanSpeed = S.diffFanSpeed; motion.pumpRun = S.pumpRun;
    motion.brake = std::max(S.in.brake, S.in.handbrake);
    motion.exhaustPops = S.exhaustPops;
    motion.bypass = S.shaft ? S.bovEnv > 1e-5f : S.blower ? S.sc.Bypass() > 1e-5f : S.ventEnv > 1e-3f;
    motion.surge = S.shaft && S.turbo.Surging();
    for (int i = 0; i < nc; ++i) {
        const Cylinder& c = S.cyls[i];
        motion.cylinders[i] = {c.spark, c.burn, c.fire};
    }
    std::unique_lock<std::mutex> g(statusLock_, std::try_to_lock);
    if (!g.owns_lock()) return;
    status_ = st;
}

}
