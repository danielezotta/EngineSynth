// The inside of the running engine as it runs, for the app's scene: the pressure waves in every pipe, what every part
// sends out, the gas in the cylinders and where the shafts stand.
//
// The caller allocates it and hands it to Engine::captureWaves; the audio thread describes what it holds and then writes
// a frame every other sample, round and round, until the engine is replaced or another one is handed over. Recording
// changes nothing in the sound and allocates nothing.
#pragma once

#include "../core/Camera.h"

#include <algorithm>
#include <atomic>
#include <vector>

namespace syn {

struct WaveCapture {
    enum Kind { kExhaustEnd, kIntakeEnd, kWall, kBlock, kTurbo, kGearbox, kFan, kDiffFan, kPump, kFrontBrakes, kRearBrakes, kFrontTyres, kRearTyres };
    // The pressure along one pipe of a network: `points` values from its end a to its end b.
    struct Line { bool exhaust; int pipe, points, offset; };
    // Something that radiates: its pressure x distance (Pa m), averaged over the frame. out: its way to the open air
    // (Radiation::Place); gain: its level outside the car, 0 when the car has none.
    struct Source { Kind kind; es::Vec3 at; int offset; es::Vec3 out; float gain; };
    // Where things stand: the crank in degrees (0..720), the rest in turns (fans: from one blade to the next).
    enum Motion { kCrank, kGearShaft, kFanBlade, kDiffFanBlade, kTurboShaft, kBlowerRotor, kWheels, kMotions };

    static constexpr int kEvery = 2;            // samples per frame
    static constexpr float kPointM = 0.05f;     // distance between two points in a pipe
    static constexpr int kMaxLines = 512, kMaxSources = 32;

    std::vector<Line> lines;
    std::vector<Source> sources;
    int cylinders = 0, cylinderOffset = 0;      // absolute pressures, Pa
    int motionOffset = 0;                       // kMotions values
    int stride = 0;                             // floats per frame
    long long room = 0;                         // frames held: older ones are overwritten
    float rate = 0;                             // frames per second
    double start = 0;                           // the engine's clock (s) at its beginning
    std::vector<float> data;
    std::atomic<bool> described{false}, ended{false};   // set by the audio thread, in this order
    std::atomic<long long> frames{0};           // written since the start

    explicit WaveCapture(int sampleRate, size_t floats = 6000000) : rate((float)sampleRate / kEvery), data(floats)
    {
        lines.reserve(kMaxLines);
        sources.reserve(kMaxSources);
    }
    const float* Frame(long long i) const { return data.data() + (size_t)(i % room) * stride; }
    float* Frame(long long i) { return data.data() + (size_t)(i % room) * stride; }
    // The oldest frame that is safe to read while the engine goes on writing.
    long long Oldest() const { return std::max(0LL, frames.load(std::memory_order_acquire) - room + room / 16); }
};

} // namespace syn
