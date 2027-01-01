// Low-latency audio output on its own thread via XAudio2 (ships with Windows 10/11, x86 and x64).
#pragma once
#include <atomic>
#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

namespace es {

class AudioOut {
public:
    // Fault injection for AudioTest: the next failOpens device opens fail, and each open waits openDelayMs first.
    static std::atomic<int> testFailOpens, testOpenDelayMs;

    using RenderFn = std::function<void(float* stereo, int frames)>;   // interleaved L R

    ~AudioOut();
    // Waits until the device is open (true), failed or 5 s passed (false, see error()). blockFrames=240 at 48 kHz is
    // 5 ms per buffer. The worker runs until stop() either way: a device missing or slow at the start is opened when
    // it can be, as is one lost later.
    bool start(RenderFn fn, int sampleRate = 48000, int blockFrames = 240, bool diagnostics = false);
    struct Timing {
        std::array<double, 1024> renderMs{};
        unsigned deviceGlitches = 0;
        double endWallS = 0;
    };
    bool takeTiming(Timing& timing);
    void stop();
    std::string error() const;   // why start() returned false
    // False while there is no device (none yet, a voice error, a failed submit, the device unplugged or switched);
    // the worker tries to open it once a second. status(): "ok" or what went wrong.
    bool healthy() const;
    std::string status() const;

private:
    struct Impl;
    std::mutex lifecycle_;
    mutable std::mutex state_;
    std::shared_ptr<Impl> impl_;
    void stopWorker();
    std::string error_;
};

}
