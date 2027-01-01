// The engine: cylinders (Cylinder.h) drive the exhaust and intake pipe networks (Network.h) described in the
// preset, and every open pipe end radiates to the listener as a monopole, p = rho / (4 pi r) dq/dt, in pascals.
// One constant per listener (fullScaleDb) turns pascals into the output level: the balance between the sources
// comes out of the physics, not out of gains.
//
// Thread-safe: setPreset, setInput and the setters may come
// from any thread, render from the audio thread. setPreset builds the new engine on the caller's thread and
// render swaps it in at its next block.
#pragma once
#include "../core/EngineTypes.h"
#include "WaveCapture.h"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

namespace syn {

// Diagnostic stems of one render (Engine::render's third argument): caller-owned buffers, each n samples (sources, mono)
// or 2n (receivers, stereo interleaved); a null pointer is not captured. Capturing changes nothing in the output: the
// engine advances exactly as without. All are before the master volume, loudness compensation and the limiter.
//   Sources, at their generation point, in full-scale-normalised Pa m (x paPerFs = fullScaleDb's pascals at 0 dBFS gives
//   pressure x distance, Pa m): exhaust open ends and pipe walls, and intake open ends (the turbo whistle is injected
//   into the intake network, so
//   it is in the intake stem), the block (valve seating, combustion), the turbo housing (shaft model: whistle,
//   bypass valve, surge), the gearbox's airborne casing radiation, the ancillaries, the brakes (both axles' airborne sound).
//   Receivers, in the receiver's full scale (exterior: fullScaleDb, cabin: cabinFullScaleDb): the exterior receiver's
//   direct sound (with a car-mounted camera's wind and body vibration), its ground return and its late (outdoor field)
//   return, before the High cut; the active cabin receiver's airborne part (entries, direct and early reflections,
//   pressure chamber), its structure-borne part (mounts, tunnel) and its late diffuse return. The exterior three add up
//   to the exterior receiver's output (before the High cut), the cabin three to the cabin receiver's; the output weights
//   them by the active role.
struct Stems {
    enum Source { kExhaust, kIntake, kBlock, kTurbo, kGearbox, kAncillary, kBrakes, kSources };
    enum Receiver { kDirect, kGround, kExteriorLate, kCabinAirborne, kCabinStructure, kCabinLate, kReceivers };
    float* source[kSources] = {};
    float* receiver[kReceivers] = {};
    float* tyres = nullptr;   // optional preview channels, before propagation
    float* wind = nullptr;
    static const char* SourceName(int i)
    {
        static const char* n[kSources] = {"exhaust", "intake_incl_turbo_tone", "block", "turbo_housing", "gearbox", "ancillary", "brakes"};
        return n[i];
    }
    static const char* ReceiverName(int i)
    {
        static const char* n[kReceivers] = {"direct_exterior", "ground_return", "exterior_late", "cabin_airborne", "cabin_structure", "cabin_late"};
        return n[i];
    }
};

class Engine {
public:
    explicit Engine(int sampleRate = 48000);
    ~Engine();

    bool setPreset(const es::Preset& p);         // false (see error()) when the preset or its network is bad: refused, the
                                                 // last good one keeps playing
    // The preset's stereoWidth, cabinReflections and outsideReverbM, changed while the engine runs on: the cabin and
    // outdoor fields are built here and swapped in at the next render. False with no engine playing.
    bool setSpatial(float stereoWidth, float cabinReflections, float outsideReverbM);
    void setInput(const es::EngineInput& in);
    void setVolume(float v) { es::StoreFinite(volume_, v); }
    void setLoudness(float db) { es::StoreFinite(loudness_, db); }   // dB SPL that full scale plays at, volume 1; <= 0 off (es::ac::Loudness)
    void setInteriorMix(float mix) { es::StoreFinite(mix_, mix); }   // 0 = outside listener, 1 = driver's head, < 0 = the preset's interiorMix
    void setAlsEnabled(bool on) { als_.store(on); }
    void setMixTrim(const es::MixTrim& t);       // exhaust, intake, turbo (whistle), mechanical, gearbox, ancillaries, road and wind
    void render(float* out, int n) { render(out, n, nullptr); }   // n stereo frames, interleaved L R
    void render(float* out, int n, Stems* stems);  // the same, capturing the diagnostic stems
    // Writes the inside of the running engine from the next render on, until the preset changes (its ended flag) or
    // another recording takes over.
    void captureWaves(std::shared_ptr<WaveCapture> to);
    es::EngineStatus status() const;
    std::string error() const;
    int sampleRate() const { return fs_; }
    double clock() const { return clockNow_.load(); }   // seconds of sound made since the first preset, as of the last render

    struct State;
    struct Room;

private:
    int fs_;
    std::unique_ptr<State> s_;                    // the audio thread's
    std::shared_ptr<WaveCapture> waves_;          // the audio thread's: the recording under way
    std::atomic<float> volume_{1.0f}, mix_{-1.0f}, loudness_{0.0f};
    std::atomic<bool> als_{true};
    std::atomic<double> clockNow_{0};
    mutable std::mutex lock_;                     // guards everything below it
    std::unique_ptr<State> pending_, retired_;    // built by setPreset / swapped out by render, freed by the next setPreset
    std::shared_ptr<WaveCapture> pendingWaves_, oldWaves_;   // oldWaves_: freed by the next captureWaves, never by render
    std::unique_ptr<Room> pendingRoom_, retiredRoom_;   // the same for setSpatial
    bool pendingSeek_ = false;                    // pending_ is a seek's fresh engine (not a new preset): the clock goes on
    bool seekFaded_ = false;                      // the old engine has had its fade-out call: the next render swaps
    // Camera frames between setInput and render: a bounded queue, so none is lost between two renders.
    static constexpr int kFrameQueue = 64;
    es::CameraFrame frames_[kFrameQueue];
    int frameCount_ = 0;
    double clockAtLock_ = 0;                      // the audio clock (s) at the last render's start
    double bridge_ = 0, lastCapture_ = -1;        // capture clock -> audio clock offset of this playback segment
    bool bridged_ = false;
    // Timestamped control readings (EngineInput::captureTime) between setInput and render: render places them on the
    // audio clock and interpolates rpm and throttle between them.
    struct CtlPoint { double c; float rpm, thr; };
    static constexpr int kCtlQueue = 64;
    CtlPoint ctlQ_[kCtlQueue] = {};
    int ctlCount_ = 0;
    double ctlLastCapture_ = -1;
    bool ctlReset_ = false;                       // the capture clock started again: the placed readings are dropped
    unsigned gen_ = 0;                            // presets taken: a room built for an earlier one is dropped
    es::EngineInput input_;
    es::MixTrim trim_;
    std::string err_;
    mutable std::mutex statusLock_;
    es::EngineStatus status_;
};

}
