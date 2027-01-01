// Car sound preset: every tunable of the synth, loaded from a plain key=value .ini file.
#pragma once
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace es {

struct Preset {
    // [car]
    std::string name = "Unnamed";
    std::vector<int> rsfCarIds;          // RSF car ids this preset replaces (see rsfdata/cache/cars.json)

    // [engine]
    std::vector<float> firingAngles = {0, 540, 180, 360};  // per cylinder, degrees in the 720 cycle
    std::vector<float> firingOrder, firingIntervals;     // optional 1-based cylinder order and degrees after each firing
    std::vector<float> cylinderTrim = {1, 1, 1, 1};        // per cylinder pulse strength
    float idleRpm = 1100, limiterRpm = 7500, limiterBand = 90, limiterCutProb = 0.75f;
    float evoDeg = 130;                  // exhaust valve opening after firing TDC
    float exhaustOpenDeg = 230;          // duration of the exhaust pulse
    float cycleVariance = 0.049f, idleVariance = 0.156f;   // standard deviations of the charge
    float combustionJitterDeg = 1.06f;    // cycle-to-cycle scatter of combustion phasing (x3 at idle)
    float burnVariance = 0.085f;          // cycle-to-cycle scatter of burn duration / pulse shape
    float idleWander = 0.022f;            // rms wander of the crank speed at idle, out of gear (fraction; gone by idle + 600 rpm)
    float idleUneven = 0.35f;             // cylinder-to-cylinder charge spread at idle (rms fraction; fixed per car)
    float idlePartialBurn = 0.15f;        // share of idle cycles that burn late and weakly (diluted charge)
    float idleBlockPa = 0.35f;            // the block's clatter at idle (injectors, valves, piston slap): Pa at 1 m per knock
    float idleValveNoise = 0.1f;          // the roughness of the gas leaving a just opened exhaust valve at idle: the unsteady
                                          // share of the jet's thrust (it makes the burble between the firing notes)
    float crankRipple = 0.03f;           // instantaneous crank speed ripple per firing at idle (falls ~1/rpm^2)
    std::vector<float> torqueRpm = {0, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 7500};
    std::vector<float> torqueCurve = {0.5f, 0.6f, 0.8f, 0.92f, 1.0f, 0.95f, 0.8f, 0.68f, 0.6f};

    // [physical]  cylinder thermodynamics + valve flow drive the pipes (lengths in m).
    float bore = 0.086f, stroke = 0.086f, conrod = 0.145f, compressionRatio = 10.5f;
    float pistonMass = 0;                // kg, piston + pin + rings + rod small end (0 = from the bore)
    float ignitionDeg = 28;              // spark advance, deg before firing TDC
    float alsIgnitionDeg = 35;           // anti-lag spark, deg AFTER TDC: combustion runs on into the exhaust
    float burnDeg = 55;                  // 0-100% burn duration (Wiebe)
    float wiebeA = 5, wiebeM = 2;        // Wiebe shape: xb = 1 - exp(-a x^(m+1)); a = 5 -> 99.3% at burnDeg
    // Double Wiebe (Hellstrom et al. 2013): this share of the charge burns on a second Wiebe that starts
    // wiebe2StartDeg after the spark and lasts wiebe2Deg. 0 = single Wiebe.
    float wiebe2Frac = 0, wiebe2StartDeg = 20, wiebe2Deg = 25, wiebe2M = 2;
    float frictionMep = 0.4f;            // bar, constant part of the friction mean pressure (tester --dyno only)
    float ivoDeg = 20, intakeOpenDeg = 250;   // intake opens before overlap TDC, and stays open for
    float exhaustValveDiam = 0.029f, intakeValveDiam = 0.034f, valveLift = 0.010f, valvesPerSide = 2;
    // Intake and exhaust can override the shared peak lift (m) and count per cylinder independently.
    std::optional<float> intakeValveLift, exhaustValveLift;
    std::optional<float> intakeValveCount, exhaustValveCount;
    std::optional<float> intakeCloseDeg, exhaustCloseDeg; // degrees after intake BDC and overlap TDC, respectively
    // Flat pairs of (fraction of open duration, measured lift in mm).
    std::vector<float> intakeCamLift, exhaustCamLift;
    float IntakeDuration() const { return intakeCloseDeg ? 180.0f + ivoDeg + *intakeCloseDeg : intakeOpenDeg; }
    float ExhaustDuration() const { return exhaustCloseDeg ? 360.0f - evoDeg + *exhaustCloseDeg : exhaustOpenDeg; }
    float boostPressure = 2.0f;          // bar absolute at full spool (turbo only)
    float closedThrottleMap = 0.3f;      // bar absolute with the throttle shut (individual throttle bodies leak more)
    float dieselIdleFuel = 0;            // over 0: a diesel. No throttle plate, the pedal meters the fuel: this share of the
                                         // full-load fuel per kg of air with the foot off, all of it flat out (0 = petrol)
    float wallLoss = 10.0f;              // x viscothermal pipe loss (roughness, bends, joints, turbulent pulsating flow)
    float shape = 0;                    // use the pipe drawing in the acoustic network (0 or 1)
    // The exhaust's walls (PipeWalls.h): their metal and thickness, and a trim on the sound they radiate. No material:
    // silent walls. The manifold (ahead of the turbine or the first junction) is as the rest unless it has its own.
    std::string exhaustMaterial, manifoldMaterial;
    float bodyLength = 4.1f, bodyWidth = 1.8f, bodyHeight = 1.4f;   // the car outside, m (WaveField.h)
    float truckBody = 0;                // 1 = a cab-over tractor: tall cab over the engine, open chassis behind it
    float wheelbase = 0;                // m; 0 = 3.75 for a truck and 2.55 for a car (WaveField.h)
    float TruckWheelbase() const { return wheelbase > 0 ? wheelbase : 3.75f; }
    float tankSide = 1;                 // a truck's fuel tank: 1 on the left, -1 on the right
    float exhaustWallMm = 1.5f, manifoldWallMm = 0, exhaustWallDb = 0;
    float hifi = 0;                     // default high fidelity mix for this preset
    bool bendLossSet = false;            // a drawn bend defaults to scale 1 unless this key was given
    float bendLoss = 0.0f;               // scale of the optional [network.*] bend model (0 = disabled)
    // Spark at MBT (50% burned 8 deg after TDC) less a knock controller's retard. Knock = the
    // Livengood-Wu integral of the Douaud-Eyzat ignition delay in the unburned end gas reaching 1 before 90% of
    // the charge has burned. Fuel octane number; 0 = fixed ignitionDeg (the default).
    float octane = 0;
    // Intake networks with a throttle node: acoustic efficiency of the jet through the part-shut throttle, K in K M^5
    // (Lighthill's constant: ~1e-5..1e-4).
    float throttleJetK = 1e-4f;
    // Flow noise where pipe flow dumps into a junction or volume, as the rms fluctuating force over the
    // mean loss force (sigma; 0 = off). 0.15: scored best of 0.15 / 0.3 / 0.6.
    float junctionNoise = 0.15f;
    // The same for the listener inside the car, where the intake's share reads as a hiss of air; < 0 = junctionNoise.
    float cabinJunctionNoise = -1;
    float burnEfficiency = 0.95f;        // share of the fuel's heat released into the gas (the walls take their own share: Woschni)
    float heatTransfer = 1.0f;           // x Woschni's wall heat transfer coefficient
    float wallTempK = 450;               // combustion chamber wall temperature
    // Gas pushed back through a valve keeps its composition in that port's runner (burned gas reverted
    // into the intake comes back burned, fresh charge short-circuited into the exhaust comes back fresh). Off: all
    // intake inflow is fresh and all exhaust inflow burned (the simpler accounting, which
    // burns re-ingested exhaust a second time).
    bool  portComposition = true;
    // With portComposition: the gas pushed back into a port's runner mixes with the rest of that runner's
    // gas over this many engine cycles (turbulent dispersion: D ~ 10 r u*, so sqrt(2 D t) per cycle is about a
    // runner's length at any rpm). 0 = never: a pure plug, which leaves a cylinder that breathes no net flow
    // re-ingesting only its own exhaust forever (the 207 and the Escort lost cylinders 1 and 4 at idle that way).
    float portMixCycles = 1.0f;
    float whistlePa = 0;                 // compressor blade-pass tone at its inlet at full spool, Pa rms (whistleMinHz..MaxHz with the spool)
    float restrictorMm = 0;              // intake air restrictor diameter (0 = none): the boost can't pass more than its choked flow
    float fullScaleDb = 120;             // sound pressure level (dB re 20 uPa) at the listener that maps to 0 dBFS
    float jetNoise = 0.01f;              // flow noise at open ends: p_rms = jetNoise rho |u|^3 D / (c r) (dipole, Strouhal ~0.3)
    // Second-order low-pass on everything the outside listener hears, Hz; 0 = off. The highs over ~5 kHz came out
    // 6-13 dB over the roadside recordings: the pipes (no silencer packing or turbine wheel in the networks, the
    // junction flow noise) and the road layer each carry part. The in-car listener is not filtered. The High cut
    // setting scales it.
    float outsideLowpassHz = 0;
    // The high cut's corner far away, Hz (0 = the same corner however far). The base corner above is what the near
    // views hear (the chase camera sits ~6 m from the car); the roadside recordings it was fitted on were taken at
    // ~30 m, where air and the recording chain have already taken the highs — a corner fitted there muffles the near
    // views. Set the far corner to what the distant recordings want: the cut glides down to it from half
    // outsideLowpassFarM to outsideLowpassFarM.
    float outsideLowpassFarHz = 0;
    float outsideLowpassFarM = 30;       // the distance at which the far corner is fully in
    // Trim on the intake mouth's exterior radiation, dB (0 = as built). The intake network has no airbox / filter, so
    // its open mouth radiates more than the real car's intake; this subtracts that from the outside paths only (the
    // cabin keeps the source as built, where the fitted intake level already includes the body).
    float intakeRadiationDb = 0;
    float intakeSourceDb = 0;       // intake mouth level in every view, before receiver processing
    // The same trim for the turbo housing's sounds (wastegatePa, surgePa, bypassPa, turboHousingPa), dB (0 = as built).
    // The housing is modelled as a bare source in the bay; on the car the wastegate vents into the downpipe and the
    // heat shields and undertray stand round it. Outside paths only: the cabin keeps the housing as built.
    float turboRadiationDb = 0;
    // The same trim for the block (valvetrainPa, idleBlockPa), dB: outside paths only, so the block can
    // be heard in the car without ruling a replay.
    float blockRadiationDb = 0;
    float valvetrainPa = 1.0f;           // valve seating impacts: peak pressure at 1 m from the block at 6000 rpm (~ rpm)
    // Road layer: tyre/road rolling noise per octave from speed (CNOSSOS-EU, light vehicles) and wind noise ~ v^6.
    int roadSurface = 0;                 // 0 tarmac (the CNOSSOS reference surface), 1 gravel
    float roadNoiseDb = 0;               // trim on the rolling noise (model error, reported by the scoring)
    float windNoiseDb = 0;               // trim on the wind noise
    // The road layer for the outside listeners, dB on top of roadNoiseDb (0 = the same level as on board). roadNoiseDb is
    // fitted on onboard recordings, whose rolling noise is mostly structure-borne (suspension, stones on the floor): from
    // the roadside only the tyres' airborne part is heard, well under the engine. The cabin keeps the level as fitted.
    float outsideRoadDb = 0;
    // The exhaust's own top end for the outside listeners. The pipe networks radiate almost nothing above 2 kHz (no
    // flow roughness on the pulses, the fronts don't steepen on their way out), so from outside the note was dull and
    // every high came from steady noise beside it (road layer, turbo housing, block): muffled, with a hiss on top.
    // outsideExhaustBrightDb: a high shelf on each exhaust open end's radiated pulse, dB above outsideExhaustBrightHz
    // (its harmonics from there up). outsideExhaustRasp: the pulse's roughness, noise from ~1.5 kHz up (falling above
    // 2 kHz, faster above 6 kHz) whose level follows each radiated pulse: its rms per unit of the pulse's envelope at
    // full load, 0.4 x that off the throttle; the highs come and go with the firing, so they are heard as the note's and
    // not as a hiss. Both on the exterior paths and the outdoor field only: the cabin keeps the exhaust as built (the
    // body takes those highs, and the cabin is fitted on its own recordings). 0 / 0 = off.
    float outsideExhaustBrightDb = 0, outsideExhaustBrightHz = 2000, outsideExhaustRasp = 0;
    // In-car listener: airborne sound through the body (mass law up from the panels' coincidence-free region,
    // limited by leaks) into a diffuse cabin (cabin* sizes, cabinRT60), plus the structure-borne path from the
    // engine's crank torque through the mounts into the body panels.
    float panelMass = 8;                 // kg/m^2, mean over the body around the cabin (steel, glass, polycarbonate)
    float cabinLeakDb = 20;              // the most the body can block: vents, gaps, hatches
    float cabinExhaustDb = 0;            // tailpipe pressure gain at the cabin's body and entry paths
    // The vibrating masses heard outside (Structure.h): the engine without its gearbox, kg (0 = from the displacement);
    // the castings' structure attenuation at its lowest, around 2 kHz, dB between the pressure in the cylinders and 1 m
    // away; the angle between the banks of a V, deg (0 = in line; the first half of firingAngles is one bank).
    float engineMass = 0, blockAttenuationDb = 95, bankAngle = 0;
    float structurePa = 2;               // cabin pressure (Pa) per 1000 N m of crank torque fluctuation
    float cabinFullScaleDb = 130;        // sound pressure level at the driver's head that maps to 0 dBFS
    float panelHz = 180;                 // body panels' first resonance: the structure-borne path rolls off above it
    // The reciprocating masses' shake through the mounts, heard in the car at engine orders 1 and 2: cabin pressure
    // amplitude (Pa) of each, load-independent (inertia), constant with rpm above rockingRpm (the mounts isolate as fast
    // as the force grows) and falling as rpm^2 below it. An inline-3's pistons leave a first- and second-order rocking
    // couple; a flat-plane four balances both (its second-order force is left). 0 = off (every preset before the Yaris).
    float rocking1Pa = 0, rocking2Pa = 0, rockingRpm = 3000;
    // The body / cabin low-frequency resonance ("boom") on everything heard in the car, a peaking filter at
    // cabinModeHz, +cabinModeDb, quality cabinModeQ. The diffuse-field model has no modes; onboards of the BMW show
    // engine order 1 (100-145 Hz) 10-16 dB stronger against the firing order than outside. 0 dB = off.
    float cabinModeHz = 130, cabinModeDb = 0, cabinModeQ = 4;
    // Cabin receiver tone correction, pairs of (Hz, dB), "63:+2, 125:0". The top band is a high shelf. Empty =
    // flat. A calibration trim for the recording chain (a helmet mic, a camera), not a physical cabin element.
    std::vector<float> cabinEq;
    // Structure-borne combustion noise: the block radiates the cylinder pressure-rise rate (dp/dt) through its
    // attenuation (high-passed, ringing at blockResHz), on top of the per-firing mechanical kick. 0 = off.
    float nonlinearity = 1.0f;           // amplitude-dependent wave speed: pulses steepen down the pipe

    // [exhaust]  lengths in metres
    float meanFlow = 1.0f;               // physical: mean gas flow carries the waves (c + u downstream, c - u back)
                                         // and damps the tail reflection; 0 = still gas


    // [turbo]
    bool  turbo = true;
    float spoolStartRpm = 2500, spoolFullRpm = 4300, spoolUpTime = 0.35f, spoolDownTime = 1.2f;
    float whistleMinHz = 2200, whistleMaxHz = 7800;

    // [antilag]
    bool  als = true;
    float alsThrottle = 0.15f, alsMinRpm = 2800, alsMaxTime = 4.0f, alsSpool = 0.85f;
    float alsBangProb = 0.20f, alsPopProb = 0.35f;
    float alsPopHeat = 0.35f;            // a pop's heat as a share of the charge's fuel (alsPopProb per firing)
    float alsPopMs = 3.0f;               // how long a pop's light-off takes
    float alsCutProb = 0;                // anti-lag skip-fire: share of cycles the ECU cuts, their charge may bang in the manifold (cutBangProb)
    float crackleRate = 50, crackleGain = 0.3f;
    float launchRpm = 0;                 // ECU launch control: standing start, foot flat, held on clutch or handbrake (0 = none)
    bool  flatShift = true;
    float shiftCutMs = 70, cutBangProb = 0.45f, overrunPopProb = 0.03f;

    // [intake] / [mechanical]
    std::vector<float> blockResHz = {420, 1150, 2600};

    // [gearbox]
    std::vector<float> gearTeeth = {13, 16, 19, 22, 24};
    float reverseTeeth = 12, finalDriveRatio = 4.5f, pinionTeeth = 9, wheelRadius = 0.32f;
    float whineGain = 0.05f, whineOverrun = 1.4f, finalWhineGain = 0.03f;
    float finalWhine2Ratio = 0, finalWhine2Gain = 0;   // second road-speed mesh (e.g. transfer / output gear)
    float clunkGain = 0.4f, rattleGain = 0.03f;
    float whineJitter = 0.0f;            // random pitch wander of the meshes (relative); above ~0.001 it sounds like tape flutter
    float whineNoise = 0.3f;             // share of each whine that is narrow-band noise rather than a pure tone
    // The gearbox signal above (whines, rattle, clunk, in its own units) as pressure. gearboxPa: Pa at
    // 1 m from the gearbox (gearboxX) per unit, airborne to both listeners; gearboxCabinPa: Pa in the cabin per unit,
    // structure-borne through the tunnel and bulkhead. The defaults' gearbox-to-engine balance on the
    // Rally2 cars (A-weighted, 4500-6500 rpm sweep: outside -20 to -23 dB, in the car -8 to -10 dB under the rest).
    float gearboxPa = 80.0f, gearboxCabinPa = 10.0f;

    // [brakes] (src/synth/Brakes.h). brakePa: the pad grind's rms pressure at 1 m from the brakes at full pedal and
    // 108 km/h (both axles together; it scales with the square root of the friction power). brakeCabinPa: the same grind's
    // structure-borne pressure in the cabin (the groan, caliper knock and handbrake lever ride on it). brakeSquealPa: a
    // squeal's peak pressure at 1 m; brakeSquealHz its pitch (+-6% per application); brakeSquealProb the share of
    // applications that squeal on fresh brakes (x1.5 on discs under 150 C, more with wear). brakeGrooves: slots per disc
    // face (the whirr's rate, 0 = plain discs). brakeBias: the front axle's share of the braking. 0 Pa = off.
    float brakePa = 1.0f, brakeCabinPa = 0.3f, brakeSquealPa = 2.5f, brakeSquealHz = 3700, brakeSquealProb = 0.3f;
    float brakeGrooves = 12, brakeBias = 0.65f;
    // Wear: the pads glaze and the discs score with the braking done. brakeWearKm: stage kilometres at rally pace (a
    // tenth of the distance on the brakes) that take fresh brakes to fully worn-in ones; 0 = they stay as brakeWear.
    // brakeWear: where they start, 0 fresh .. 1 worn. Worn brakes squeal on more applications (x1 .. x3), at higher
    // speeds (up to ~150 km/h instead of ~45) and louder, and their grind is rougher and lower. brakeWhirr: the slotted
    // discs' whirr (the pads over the slots: a buzz at slots x wheel revolutions, falling with the speed) re the grind.
    float brakeWearKm = 20, brakeWear = 0, brakeWhirr = 1.0f;

    // [lowend]  firing-synchronous rumble carried by the engine block and body

    // [space]  where the sources are (m from the driver's head: x forward, y left) and how the two listeners
    // hear them. In-car: head model + cabin wall reflections + a short tail. Outside: a chase camera
    // behind the car, with a ground reflection.
    float engineX = 1.3f, gearboxX = 0.4f, driverY = 0.38f;
    float engineZ = 0.5f, headHeight = 1.0f;   // the block's middle (the gearbox 0.1 m under it) and the driver's head, above the road
    float cameraDistance = 6.0f, cameraHeight = 1.4f;
    float groundReflection = 0.0f;       // outside: image source under the road, 0..1. Off: a fixed comb did not match the M3 onboard (+1 dB order error); real distance, height and rough gravel smear it
    float cabinReflections = 0.4f;       // early reflections + tail level, 0 = dry
    float cabinRT60 = 0.15f;             // seconds; bare metal and glass, few absorbers
    float cabinLength = 1.9f, cabinWidth = 1.4f, cabinHeight = 1.1f;
    // Outside: the surroundings' reverberant field (road, banks, trees, buildings). Its level doesn't depend on
    // where the listener stands, so the farther away, the more of it is heard.
    float outsideReverbM = 16;           // critical distance, m: where the field is as loud as a source's direct sound; 0 = dry. At the chase camera, ~4 m from the tailpipe, it sits 12 dB under. 8 was too much by ear
    // How the field falls past the critical distance: p ~ (outsideReverbM / r) ^ decay. 0 = a room's field,
    // the same level however far the car is (masks the direct sound's distance and direction past outsideReverbM);
    // 1 = open air, the scattered sound falls with distance like the direct sound. Nearer than outsideReverbM: no change.
    float outsideFieldDecay = 0;
    float outsideRT60 = 0.8f;            // seconds; not fitted: the scores can't tell 0.4 from 1.5
    float outsideReverbHz = 2500;        // not fitted; foliage and air take the highs (one-pole low-pass)
    float stereoWidth = 0.25f;           // 1 = a real head (very wide on speakers), 0 = mono; 0.25 matches onboard camera coherence
    // Outside listener: each source reaches it over its own path, with travel time (Doppler when the distance
    // changes), spreading loss, air absorption and the tailpipe's directivity. Levels stay as tuned at the chase
    // camera (the exterior* gains), the paths scale them elsewhere.
    float replayDistanceScale = 1.0f;   // in RBR, multiplies the replay distance setting for spreading past 5 m
    float replayTracksideDb = 0;        // placed replay microphone gain after camera AGC
    float outsideDistanceExp = 1.0f;    // exterior direct-sound spreading exponent past 5 m (1 = 6 dB/doubling, 0.65 = ~3.9 dB/doubling)
    float tailDirection = 180;           // where the tailpipe points, deg in the car: 0 forward, 90 left, 180 back, 270 right
    float seed = 0;                      // random draws (cycle scatter, bangs, jitter); 0 = the fixed default sequence
    // [mix]  two separate listener positions; interiorMix blends them (the plugin follows the camera)
    float interiorMix = 0.7f;   // output then goes through a -1 dBFS limiter
    // Baked source balance. Live level sliders multiply these gains.
    float sourceExhaustGain = 1.0f, sourceIntakeGain = 1.0f, sourceTurboGain = 1.0f, sourceBrakeGain = 1.0f;

    // [ancillary]  heard at idle and stage starts. Gains are relative to the engine mix (0 = absent).
    float fanGain = 0, fanOnC = 89, fanOffC = 87, fanX = 1.9f;              // ECU radiator fan, coolant hysteresis
    float diffFanGain = 0, diffFanOnC = 90, diffFanOffC = 85, diffFanX = -1.4f, diffFanY = -0.6f;   // rear diff oil cooler fan
    float fuelPumpGain = 0, fuelPumpX = -0.9f, fuelPumpY = -0.3f;           // two lift pumps, run with the engine

    // [sim]  only used by the standalone tester's drive mode
    float simMaxTorque = 420, simMass = 1430, simEngineInertia = 0.20f;
    std::vector<float> simGearRatios = {2.92f, 2.05f, 1.60f, 1.30f, 1.08f};
    float simReverseRatio = 3.1f;

    // ---- Realism keys (docs/preset-keys.md). Every key here is optional; the
    // defaults keep the presets' fitted behaviour unless a key says otherwise.
    // Cabin entries (WP4): where outside sound comes through the body, m in the vehicle frame (x forward, y left, z up
    // from the road, origin on the centre line at the driver's head). Empty = defaults from the cabin's size and
    // gearboxX: firewall (intake, engine), floor / rear body (exhaust, road), gearbox tunnel.
    std::vector<float> firewallEntry, floorEntry, tunnelEntry;
    // Car-mounted receivers: backseat mic, bonnet and bumper cameras (x y z, m); empty = defaults.
    std::vector<float> backseatMic, bonnetMic, bumperMic;
    float cabinEarlyShare = 0.3f;        // share of the cabin's reverberant energy in the six first-order reflections
    float bonnetVibration = 0, bumperVibration = 0;   // body vibration picked up by the mount, x the block signal (0 = none)
    // The wind on a car-mounted camera's mic, dB re the wind over the whole body 1 m away (what the cabin's walls hear):
    // the mic is one small spot in the flow, behind a windshield.
    float mountWindDb = -12;
    float ancillaryPa = 0.5f;            // Pa at 1 m per unit of the [ancillary] signal (fanGain etc.)
    // Throttle plate (WP5): scale of the plate's acoustic resistance from the linearised orifice flow; 0 = the plate is
    // acoustically transparent (the junction as before).
    float throttleAcoustic = 1.0f;
    bool  physicalVariation = false;     // WP6: cycle scatter scaled by residual gas, trapped charge, rpm and load
    float crankInertia = 0;              // WP6: kg m^2 rotating inertia; > 0 integrates the crank speed ripple from the
                                         // torque (crankRipple then unused)
    bool  gearTorque = true;             // WP6: gear whine follows the transmitted torque (drive / coast flanks), not the pedal
    // Turbocharger (WP7): map = the spool map above (spoolStartRpm ...); shaft = shaft energy balance on the
    // [turbo.compressorMap] / [turbo.turbineMap] tables.
    int   turboModel = -1;               // -1 auto, 0 spool map, 1 shaft
    bool UseShaftTurbo() const;
    float turboInertia = 0;              // kg m^2 (shaft model; required > 0)
    float turboBlades = 0;               // compressor blades: whistle at shaft rpm x blades / 60 (0 = whistleMin/MaxHz)
    float turboMechEff = 0.95f;          // shaft bearing efficiency
    float turboMaxRpm = 250000;          // overspeed limit, reported when held
    // The turbo's own sounds, radiated by the housing in the engine bay (both models), Pa rms at 1 m; 0 = none.
    float turboHousingPa = 0;            // spool whine at full spool (map: half the whistle's pitch, with the spool; shaft: blade pass)
    float bypassPa = 0;                  // blow-off / bypass valve noise, Pa at 1 m per kg/s relief flow (map: the vent on a lift)
    float surgePa = 0;                   // surge flutter on a lift from full boost (map: without anti-lag; shaft: needs [turbo.surgeLine])
    float surgeHz = 0;                   // map: the flutter as chirps at this pitch out of the intake mouth, outside only (0 = chuffs of noise)
    float alsSurge = 0;                  // map: the flutter's level with anti-lag armed, x surgePa (0 = anti-lag holds the flow, none)
    float wastegatePa = 0;               // the open wastegate's jet, holding the boost flat out at high rpm
    std::string wastegateOutlet;         // optional exhaust junction/volume after the turbine; empty radiates in the bay
    float turboX = 1.1f, turboY = -0.3f, turboZ = 0.5f;   // housing position
    float afterfireOutletShare = 0;   // fraction of each light-off radiated locally at the exhaust outlet(s)
    float afterfireOutletDb = 0;      // level of that outlet part
    float afterfireCrack = 0;         // noise after the outlet part's front, rms x the pulse's peak: a rough bang, not one clean tick
    float afterfireCrackHz = 500;     // the noise's pitch: the middle of its band
    float afterfireCrackMs = 15;      // how fast it dies away
    float afterfireDurationScale = 1; // time scale of the manifold and outlet pulses
    int   afterfireModel = 0;            // 0 legacy (probabilities, sound-calibrated heat), 1 inventory (fuel and oxygen
                                         // carried to the bang node, heat limited to what is there)
    // Roots supercharger (src/synth/Supercharger.h): crank-driven, needs a blower = <node> in [network.intake];
    // boostPressure is its overpressure valve's setting (bar absolute). Not with turbo = 1 (twincharging is not modelled).
    bool  supercharger = false;
    float superchargerRatio = 1;         // blower revolutions per crank revolution (the belt's ratio)
    float superchargerDisplacement = 0;  // litres of inlet air per blower revolution (both rotors)
    float superchargerLobes = 2;         // lobes per rotor: 2 x this many pockets open to the delivery per revolution
    float superchargerVolEff = 0.95f;    // filling of the pockets at the inlet (before the leak)
    float superchargerLeakMm2 = 100;     // effective clearance area, delivery back to inlet, mm^2
    float superchargerBypassMm2 = 0;     // bypass valve, delivery to inlet, mm^2 fully open: open x (1 - throttle opening)^2 (0 = none)
    float superchargerMechEff = 0.9f;    // drive power = displacement rate x pressure rise / this
    float superchargerGearTeeth = 0;     // rotor timing gear teeth: their mesh whine at blower rev/s x this (0 = none)
    float superchargerPulseWidth = 0.3f; // a pocket's backflow pulse, share of the time between pockets (0.05..1)
    float superchargerPulsation = 1;     // scale on the pockets' backflow pulses into the delivery (1 = as computed)
    float superchargerInletRipple = 0.015f;  // the pockets' intake ripple on the inlet side, share of the displacement rate
    float superchargerHousingPa = 0;     // casing radiation, Pa rms at 1 m at 10000 blower rpm and 1 bar of boost
    float superchargerGearPa = 0;        // timing gear whine, Pa rms at 1 m at 10000 blower rpm

    // [network.exhaust], [network.intake]: the pipe network (src/synth), kept as raw lines (comments
    // stripped) with their section name. [turbo.compressorMap], [turbo.turbineMap] and
    // [turbo.surgeLine] rows are kept here the same way. [geometry.*] rows are the pipe drawing.
    std::vector<std::pair<std::string, std::string>> network;

    int cylinders() const { return (int)firingAngles.size(); }
    float torqueAt(float rpm) const;
};

// Unknown keys are reported in err (as warnings) but do not fail the load. overrides: "key=value" lines
// applied after the file, as if appended to it (the tester's --set).
bool LoadPreset(const std::wstring& path, Preset& p, std::string& err, const std::vector<std::string>& overrides = {});
// The same parser for an unsaved draft.
bool LoadPresetText(const std::string& text, Preset& p, std::string& err);
struct PresetField {
    std::string key, value;
    enum Kind { Text, Number, Toggle } kind = Text;
    std::optional<std::pair<float, float>> limits;
};
// Default values and validated numeric bounds from the same definitions used by the loader.
std::vector<PresetField> PresetFields();
// Fills the per-cylinder and per-group lists to the cylinder count (their last value repeats), as LoadPreset does.
void NormalizePreset(Preset& p);
// Whether the engines can build p: the values they compute with are finite and in their domains (bore 0 divides by
// zero, a NaN firing angle reaches a table index), and the per-cylinder lists are long enough. err says which.
bool ValidatePreset(const Preset& p, std::string& err);

}
