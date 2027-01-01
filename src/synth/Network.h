// Acoustic pipe network of the engine: pipes between nodes, described in the preset. Waves are pressure
// perturbations in pascals about the network's mean pressure; each pipe is a pair of delay lines (one per
// direction) with viscothermal wall loss, tuned to its gas temperature.
//
// Preset sections [network.exhaust] and [network.intake], one element per line:
//   pipe   = <from> <to> <length m> <inner diameter mm> [<end diameter mm>]
//   bend   = <from> <to> <total angle deg> <mean centreline radius / diameter>
//                                             lumped bend fallback on pipes without an active drawing
//   pipeSpec = <from> <to> <length m|-> <bore mm|-> [<end bore mm|->]
//                                             override known dimensions on a pipe; '-' keeps the authored value
//   volume = <node> <litres>                  the node is a lumped volume (airbox, plenum, silencer can)
//   open   = <node> <x> <y> <z>               the node radiates: an open pipe end at (x, y, z) m from the driver's
//                                             head (x forward, y left, z up)
//   closed = <node>                           a rigid end
//   throttle = <node>                         the throttle plate sits at this junction or volume (intake): the
//                                             engine feeds the noise of the jet through its gap in here
//   compressor = <node>                       the turbo compressor's inlet (intake): its blade-pass tone goes in here
//   blower = <node>                           a Roots supercharger (intake, supercharger = 1; instead of compressor): the
//                                             compressor node for the mean pressures, and a two-port between its delivery
//                                             (towards the ports) and its inlet that passes the mean flow but next to no
//                                             sound (the rotors seal it); its pockets' pulses come in on each side
//   turbine = <node>                          the turbine inlet (exhaust): anti-lag bangs in the manifold go in here
//                                             A twin-turbo engine has two of these, and two compressors: one a row
//   bang = <node>                             where unburned fuel lights off in the exhaust (pops, crackle, bangs);
//                                             default the turbine
//   plate  = <node> [<bore mm>]               a throttle plate (repeatable: one per individual throttle body) at a
//                                             junction between the pipes behind it (towards the ports) and ahead: a
//                                             passive series two-port whose acoustic resistance follows the
//                                             linearised flow through the plate (Engine sets it). A throttle node is a
//                                             plate too when its pipes split cleanly into behind / ahead.
//   step   = <node>                           a head/manifold joint: a plain change of section between two pipes
//                                             (the node is a junction of exactly two), the gas flows straight
//                                             through it, so it costs no dynamic head the way a junction does: a
//                                             series two-port, the Bernoulli change of section plus the loss
//                                             (Borda-Carnot) between the two bores. Not a plate, the throttle,
//                                             the compressor, the turbine or the blower.
//   absorb = <nodeA> <nodeB> <high loss dB>   the pipe between A and B is absorptive (perforated pipe in wool): little
//                                             loss below ~300 Hz, this much per pass above; 0 = none
//   steepen = <nodeA> <nodeB>                 the pipe between A and B carries finite-amplitude waves: each travels at
//                                             c + (gamma+1)/2 u+ + (3-gamma)/2 u- (shock-like fronts on big pulses)
//   axis   = <openNode> <forward> <left> <up> the open end points along this direction (vehicle frame): its highs beam
//                                             along it. Then the active drawing's end tangent, then tailDirection
//                                             for a single exhaust outlet.
//   loss   = <node> <exit K> <entry K>        flow loss where pipes meet a junction or volume, total-pressure loss
//                                             coefficients x 1/2 rho u|u| on the instantaneous velocity: exit = flow
//                                             from a pipe into the node (the jet's dynamic head, ~1), entry = from the
//                                             node into a pipe (~0.5 sharp edge, ~0.05 bellmouth). Default 1 and 0.5.
//                                             The waves carry the static pressure and the node is still gas, so the
//                                             static step at the pipe end is (K_exit - 1) 1/2 rho u^2 on the way out
//                                             (a free jet keeps the node's pressure) and (1 + K_entry) 1/2 rho u^2 on
//                                             the way in (Bernoulli's acceleration plus the loss).
//                                             This row overrides angle-dependent entry loss on drawn junctions.
// [sound] shape = 1 reads the [geometry.exhaust/intake] paths in pipe order for each ordered pair of endpoints.
// Bend and bore positions are fractions of the centreline applied to the configured pipe length. Geometry adds at
// most eight cells per pipe, merging close bends to fit. Drawn junctions with at least three drawn ends interpolate
// entry loss from zero at a straight connection to the default at 90 degrees. Volumes retain their configured losses.
// Nodes named port1 .. portN are the valves of cylinder 1 .. N (in the order of firingAngles); any other node
// with two or more pipes is a junction (pressure continuity, volume flow conservation; mass flow where the mean
// pressure steps, see Pipe::Y(pRef)). A node where the mean pressure steps (throttle, compressor, turbine) is a
// compact two-port: the step is the sides' base pressures, the waves about them are continuous across it. The
// mean flow rides on the waves, so it keeps its volume where the gas cools; Network::BalanceMeans closes its mass.
#pragma once
#include "../core/Acoustics.h"
#include "Drawing.h"

#include <deque>
#include <emmintrin.h>
#include <string>
#include <vector>

namespace syn {

namespace ac = es::ac;

struct Pipe {
    int a = -1, b = -1;              // nodes at its ends; a is the one nearer the ports
    float len = 1, diam = 0.04f, area = 1e-3f;
    struct EndLoss { float exit = 1, entry = 0.5f; };
    EndLoss lossA, lossB;
    const EndLoss& LossAt(int node) const { return node == a ? lossA : lossB; }
    float PressureAt(int node) const { return node == a ? inA + outA : inB + outB; }
    // Pressure (Pa over base) at a fraction of the way from end a to end b: the two waves passing that point now.
    float PressureInside(float fromA) const { return fwd.Tap(fromA * fwd.d) + bwd.Tap((1 - fromA) * bwd.d); }
    float bendShortening = 0;        // metres, applied to the acoustic delay only
    float x0 = 0;                    // distance of end a from the nearest port along the network, m
    // These four lie together, as do their targets and their glide's first stage: Arrive moves them as one.
    float c = 340;                   // sound speed of its gas
    float base = 101325;             // mean pressure of its side, Pa: the waves are perturbations about it
    float pm = 101325;               // mean pressure of its gas, Pa: the side's, plus what the waves' DC holds (the
                                     // mean flow's losses on the way out)
    float rho = 1.2f;                // density of its gas, from the other three
    // What SetGas last asked for (once per control block): c, rho, base and pm glide to these per sample (Arrive).
    // Stepping them at the control rate stepped every junction's admittances and the pressure the valves flow
    // against under the waves' large mean, a click 750 times a second: after the radiation's dq/dt, a hiss that
    // rose to Nyquist and was the exhaust's whole spectrum above ~4 kHz (-9 dB re its 500 Hz band at 16 kHz; glided,
    // -70 dB).
    float cT = 340, baseT = 101325, pmT = 101325, spareT = 0;
    float cG = 340, baseG = 101325, pmG = 101325, spareG = 0;   // the glide's first stage (two poles: no kink either)
    float gamma = 1.4f;              // of its gas: rho = gamma pm / c^2 follows the glided pm and c
    int side = 0;                    // which mean pressure its side is at (SplitIntake, SplitExhaust): intake 0 behind
                                     // the throttle, 1 compressor delivery up to the throttle, 2 ambient (up to the
                                     // compressor); exhaust 0 up to the turbine, 2 after it
    ac::LowPass dc;                  // ~3 Hz mean of outA + outB: the pressure the waves hold over base
    ac::VarDelay fwd, bwd;           // fwd runs a -> b
    float inA = 0, inB = 0;          // waves arriving at end a and end b this sample
    float outA = 0, outB = 0;        // waves leaving end a and end b this sample
    // Mean flow, from the waves' own DC: q = Y (p+ - p-), so M = |mean(p+ - p-)| / (rho c^2).
    ac::LowPass qMean;               // ~3 Hz mean of outA - inA
    float mach = 0;
    float machRaw = 0;               // the same, unclamped: how far a pipe runs past the waveguide model's 0.5 cap
    ac::LowPass meanA, meanB;        // open ends: ~3 Hz mean of the wave sent back in (OutLossy leaves it alone)
    float machSigned = 0;            // mean flow Mach along a -> b (+ = away from the ports), from the same mean; the
                                     // waves travel at c + u downstream and c - u back (Network::SetGas)
    float gF = 1, gB = 1;            // the delays' glided bases (samples): the nonlinear modulation rides on them
    bool absorb = false;             // absorb directive: an absorber per direction
    bool steepen = false;            // steepen directive: finite-amplitude travel time
    ac::NlPair nl;
    float cross = ac::kCross, nlK = 0;                   // relative delay change per pascal
    float lastAf = 0, lastBb = 0;    // waves read at the far end (forward) and near end (backward) last sample
    // What few samples need comes last, out of the way of the rest in the processor's cache.
    ac::Absorber abF, abB;
    float absorbDb = 0;
    float absorbShare = 1;           // fraction of the named pipe's total absorption
    ac::WallLoss lf, lb;             // the design, and its delay; Network::walls_ runs it
    float Y() const { return area / (rho * c); }   // admittance, m^3/s per Pa
    // Admittance in volume flow at mean pressure pRef. Where the mean pressure steps (throttle, compressor) the
    // nodes conserve the mass, not the volume: the gas through a throttle keeps its temperature (isenthalpic, ideal
    // gas), so sum(p q) = 0. Where it doesn't, this is Y and the node conserves the volume (the waves at a hot / cold
    // interface: p' and u' continuous). Not A / c everywhere: that would turn the admittance ratio at a temperature
    // step upside down. The mean flow's mass at such a step is closed by Network::BalanceMeans.
    float Y(float pRef) const { return Y() * pm / pRef; }
};

enum class NodeKind { Port, Junction, Volume, Open, Closed };

struct Node {
    std::string name;
    NodeKind kind = NodeKind::Junction;
    int cyl = -1;                    // ports: cylinder index
    std::vector<int> pipes;          // connected pipes
    float litres = 0, p = 0;         // volumes: size and pressure (Pa, re the mean)
    float x = 0, y = 0, z = 0;       // open ends: position
    float kExit = 1.0f, kEntry = 0.5f;   // junctions and volumes: flow loss coefficients
    bool explicitLoss = false;
    ac::TailRadiation rad;
    float q = 0;                     // open ends: volume velocity out into the air, m^3/s
    float qSrc = 0;                  // junctions and volumes: source volume velocity into the node this sample, m^3/s
    ac::LowPass srcMean;             // ~3 Hz mean of qSrc
    float qBal = 0;                  // the mean flow's own source here (BalanceMeans), m^3/s: the gas cooling on its
                                     // way through shrinks, a sink the waves (volume across a temperature step) miss
    // Junctions and volumes, this sample: the flow dumping in from the pipes. dumpW = sum over the inflowing ends of
    // dp^2 S / (rho c), dp = K_exit 1/2 rho u^2 (the sound power of a fluctuating force sigma dp S is sigma^2 dumpW);
    // dumpU, dumpD: velocity and diameter of those ends, weighted by their share of it.
    float dumpW = 0, dumpU = 0, dumpD = 0.05f;
    // Plates: the pipes behind (towards the ports) and ahead, the plate's acoustic resistance (Pa per m^3/s, set by the
    // engine every block), the slow means of each side's open-circuit pressure (the mean passes the plate: its drop is
    // the manifold's), and the volume flow through the plate this sample (behind -> ahead).
    bool plate = false;
    std::vector<int> behind, ahead;
    float plateRa = 0, plateQ = 0;
    float plateMassFs = 0;       // acoustic inertance times sample rate, Pa per (m^3/s)
    float plateAcFlow = 0;       // previous fluctuating flow through the opening, m^3/s
    float plateBoreArea = 0;         // explicit throttle bore area (m^2); 0 uses the downstream pipes
    // Steps: a head/manifold joint, a plain change of section between two pipes: the gas runs straight through it.
    bool step = false;
    bool generated = false;
    float bendK = 0;                 // extra velocity-pressure loss at an equal-bore step
    float qSrcAhead = 0;             // plates: a source on the side ahead this sample (the blower's inlet), m^3/s; qSrc
                                     // feeds the side behind
    float openShare = 1;             // this plate's share of the total throttle area
    ac::LowPass meanBehind, meanAhead;
    // Open ends: where they point (unit vector in the vehicle frame; hasAxis false = no beaming).
    bool hasAxis = false;
    float ax = -1, ay = 0, az = 0;
};

class Network {
public:
    // Parses the lines of one [network.*] section. cylinders: how many port nodes there must be.
    bool Parse(const std::vector<std::string>& lines, int cylinders, std::string& err,
               float bendLoss = 0, float fs = 48000, const Drawing* drawing = nullptr, float drawnBendLoss = -1);
    // Where the pipes run, for a network parsed without its drawing: DrawnPipes() then has them; the sound stays as it is.
    void Place(const Drawing& drawing);
    // Allocates the delay lines for sound speeds down to cMin and sets the wall loss (x viscothermal).
    void Build(float fs, float cMin, float wallLoss);
    // Gas in every pipe: temperature tFar far from the ports, tPort at them, relaxing over coolLen metres
    // (tPort = tFar: one temperature); mean pressure pMean sets the density. Retunes the delays.
    void SetGas(float tPort, float tFar, float coolLen, float pMean, float gamma)
    {
        const float p[3] = {pMean, pMean, pMean};
        SetGas(tPort, tFar, coolLen, p, gamma);
    }
    // The same with each pipe's mean pressure by its side (pMean[Pipe::side]).
    void SetGas(float tPort, float tFar, float coolLen, const float pMean[3], float gamma);
    // Intake: sorts the pipes by the mean pressure of their gas. Behind the throttle (side 0) is what the ports
    // reach without crossing the throttle node; with no throttle node (throttle bodies in the runners), the port
    // pipes alone. Ambient (side 2) is what the open ends reach without crossing the throttle or the compressor
    // node. Anything left lies between the compressor and the throttle (side 1).
    // Throttle plates (plate directives) are boundaries too.
    void SplitIntake();
    // Exhaust: up to the turbine node (side 0, at the turbine inlet's pressure) and after it (side 2). No turbine:
    // all side 0.
    void SplitExhaust();
    // Mean pressure of the gas at a node (Pa): its first pipe's, the reference of its flows (Pipe::Y(pRef)).
    float NodePressure(int node) const { return pipes_[nodes_[node].pipes[0]].pm; }
    // Mean of the waves' DC (Pa over base) in the pipes of side s that meet at node; 0 if none.
    float NodeDC(int node, int s) const;
    // The same one pipe further: in the pipes meeting the far ends of those (an open end holds 0). For the turbine,
    // the pressure past its throat.
    float NodeDCBeyond(int node, int s) const;

    // Once per block: closes the mean mass flow at every junction and volume. The waves keep the volume across a
    // temperature step (right for the sound), so the mean flow's mass grows wherever the gas cools; each node's
    // qBal integrates the mean mass imbalance away over tau seconds (the sources' mean volume counts as gas of
    // the node's first pipe).
    void BalanceMeans(float dtb, float tau = 0.3f);

    // Per sample: Arrive(), then the caller sets the wave leaving each port (PortPipe / SetPortOut), then Scatter().
    void Arrive();
    float PortIncoming(int cyl) const;            // wave arriving at cylinder cyl's port
    const Pipe& PortPipe(int cyl) const { return pipes_[portPipe_[cyl]]; }
    float PortPipeVolume(int cyl) const { return portVolume_[cyl]; }
    int PortPipeIndex(int cyl) const { return portPipe_[cyl]; }   // the pipe's index in Pipes()
    void SetPortOut(int cyl, float wave);
    void Scatter();

    std::vector<Node>& Nodes() { return nodes_; }
    const std::vector<Node>& Nodes() const { return nodes_; }
    struct DrawnPipe { int a, b, first, count; PipeShape shape; };
    const std::vector<DrawnPipe>& DrawnPipes() const { return drawnPipes_; }
    const std::vector<Pipe>& Pipes() const { return pipes_; }
    bool Empty() const { return pipes_.empty(); }
    int Throttle() const { return throttle_; }    // node of the throttle plate, -1 = none
    int Compressor() const { return compressor_; }   // a blower node is the compressor node too
    int Blower() const { return blower_; }           // -1 = none
    int Turbine() const { return turbine_; }         // the first one; -1 = none
    const std::vector<int>& Turbines() const { return turbines_; }
    const std::vector<int>& Compressors() const { return compressors_; }
    bool IsTurbine(int node) const { return std::find(turbines_.begin(), turbines_.end(), node) != turbines_.end(); }
    int BangNode() const { return bang_ >= 0 ? bang_ : turbine_; }   // -1 = none
    const std::vector<int>& Plates() const { return plates_; }   // plate nodes (the throttle node too when it is one)
    const std::vector<int>& Steps() const { return steps_; }     // step nodes (the head/manifold joints)
    // Builds the plates' behind / ahead pipe lists from the sides (after SplitIntake / SplitExhaust); false with err when a
    // plate has no pipe on one side. on: the throttle node is a plate too (throttleAcoustic > 0). A blower node is a plate
    // between its delivery (behind) and the pipes up to the open ends (ahead); its resistance is the caller's to set.
    bool SetupPlates(bool throttleIsPlate, std::string& err);
    // Mean flow convection: the waves travel at c +- scale x u (meanFlow; 0 = still gas, the delays L / c).
    void SetConvection(float scale) { convection_ = scale; }
    void SetNonlinearity(float scale) { nlScale_ = scale; }
    static constexpr float kMachCap = 0.5f;   // the delays' Mach number is held within this (a numerical bound)
    float NodeAdmittance(int node) const;         // sum of the admittances of the pipes meeting there (Y(pRef), the
                                                  // first pipe's mean pressure)

private:
    struct PipeChain { int a, b, first, count; };
    std::vector<PipeChain> chains_;
    std::vector<DrawnPipe> drawnPipes_;
    std::vector<int> pipeChain_;
    std::vector<float> portVolume_;
    int NodeId(const std::string& name);
    void Out(Pipe& p, int node, float wave) { (p.a == node ? p.outA : p.outB) = wave; }
    // Junctions and volumes touch no pipe end but their own, so they are solved four at a time. A side is the pipe ends
    // that share one pressure: a node's, or those behind or ahead of its plate.
    struct EndLane {                 // the next end of each of the four, and what never changes of it
        int pipe[4] = {};
        bool atB[4] = {}, real[4] = {};   // the pipe's end b is the one here; not a spare (a pipe of no area)
        float area[4] = {}, diam[4] = {};
        float exit[4] = {}, out[4] = {}, back[4] = {};   // K_exit; the k of EndFlow for the flow into the node and out of it
    };
    struct EndNow { __m128 in, z, w, lossOut, lossIn, half; };   // this sample: the wave arriving, rho c, Y(pRef) rho c, EndFlow's k 1/2 rho, rho / 2
    struct Sides {
        int node[4] = {-1, -1, -1, -1};   // -1: a spare
        std::vector<EndLane> ends;
        std::vector<EndNow> now;
        float sy[4], syi[4];         // sums of Y(pRef) and of Y(pRef) in
        // Asked of the solver: the flow into the side besides the pipes', a first guess, the pressure Dump works against,
        // and alpha and the pressure before, for a volume.
        float q[4] = {}, p[4] = {}, dry[4] = {}, alpha[4] = {}, before[4] = {};
    };
    std::vector<Sides> sides_;
    struct Slot { int at = -1, lane = 0; };
    struct NodePlaces { Slot all, ahead; };   // of a junction, a volume or a plate's side behind; of its side ahead
    std::vector<NodePlaces> places_;
    void Layout();                   // after the nodes' pipes or their plates' sides have changed
    void Gather(Sides& s) const;
    // Pressures of the four with every end's flow loss in, so that the flows balance exactly:
    // alpha (p - before) = sum(W rho c u(p)) + q, W the pipes' Y(pRef) (junction: alpha 0; volume: V / (rho c^2 dt)).
    // Newton from the lossless pressure: the right side falls monotonically with p. Then each pipe gets the wave its
    // end throws back, in - rho c u, and each node what dumps into it: the flow out of the pipes against the pressure
    // without the node's own noise source (the turbulence doesn't drive the flow that makes it; with the source in, the
    // two fed back and ran away).
    void Solve(Sides& s);
    void ScatterPlate(Node& n, int i);
    // The steps (head/manifold joints, bends): the flow runs straight through the change of section.
    void ScatterSteps();
    // Wave an open end sends back into pipe p: its fluctuating part loses (1 - M) / (1 + M) to the vortices the
    // mean flow sheds at the pipe end (Munt; Peters et al. 1993); its mean passes. Passive, and 1 with still gas.
    void OutLossy(Pipe& p, int node, float wave)
    {
        float m = (p.a == node ? p.meanA : p.meanB).Run(wave);
        // The shedding jet leaves the mouth only during outflow.
        const float outward = (p.a == node ? -p.machSigned : p.machSigned) > 0 ? p.mach : 0.0f;
        float k = (1.0f - outward) / (1.0f + outward);
        Out(p, node, m + k * (wave - m));
    }
    float In(const Pipe& p, int node) const { return p.a == node ? p.inA : p.inB; }
    // Marks every unmarked pipe reachable from the queued nodes with side s, not going on through a stop node.
    void Flood(std::deque<int> todo, std::vector<bool>& seen, int s, std::vector<int> stops);

    // The wall losses of two pipes, both directions of each, run together (Pipe::lf has the design).
    struct Walls { float b0[4][4], b1[4][4], a1[4][4], z[4][4]; };
    std::vector<Walls> walls_;
    // Four steps: their pipes, 1 / area, and StepK per unit density from the first pipe to the second (on) and back.
    struct StepRun { int count = 0, node[4] = {}, pipe1[4] = {}, pipe2[4] = {}; float per1[4] = {1, 1, 1, 1}, per2[4] = {1, 1, 1, 1}, on[4] = {}, back[4] = {}; };
    std::vector<StepRun> stepRuns_;

    std::vector<Node> nodes_;
    std::vector<Pipe> pipes_;
    std::vector<int> portNode_, portPipe_;
    float fs_ = 48000, glide = 0, glide2 = 0;
    int throttle_ = -1, compressor_ = -1, turbine_ = -1, bang_ = -1, blower_ = -1;
    std::vector<int> turbines_, compressors_;
    std::vector<int> plates_;
    std::vector<int> steps_;
    float convection_ = 1.0f, nlScale_ = 1.0f;
    bool tuned_ = false;             // the first SetGas after Build snaps the delays instead of gliding
};

}
