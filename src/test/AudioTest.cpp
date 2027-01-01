// AudioOut start-up: no device at launch must be retried, and a device that is slow to open must not
// hold start() past its timeout. Needs a working output device (plays silence); without one it skips.
// Built and run by build.ps1; exits 1 if a check fails.
#include "../core/AudioOut.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

using namespace es;
using Clock = std::chrono::steady_clock;

namespace {

int g_fail = 0;

void Check(bool ok, const char* what, const char* fmt, double got, double want)
{
    std::printf("%s  %s: ", ok ? "PASS" : "FAIL", what);
    std::printf(fmt, got, want);
    std::printf("\n");
    if (!ok) ++g_fail;
}

void Silence(float* out, int n) { std::memset(out, 0, sizeof(float) * 2 * n); }

double Seconds(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// Waits up to s seconds for the device to come up; returns when it did, or -1.
double WaitHealthy(const AudioOut& a, double s)
{
    auto t0 = Clock::now();
    while (Seconds(t0) < s) {
        if (a.healthy()) return Seconds(t0);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return -1;
}

}

int main()
{
    {
        AudioOut probe;
        if (!probe.start(Silence, 48000, 240, true)) {
            std::printf("SKIP  AudioTest: no audio output device (%s)\n", probe.error().c_str());
            return 0;
        }
        AudioOut::Timing timing;
        const auto start = Clock::now();
        while (!probe.takeTiming(timing) && Seconds(start) < 10)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        Check(timing.endWallS > 0 && timing.renderMs.front() >= 0, "audio worker publishes a timing window",
              "clock %.3f (want > %.0f)", timing.endWallS, 0);
    }

    // No device at launch: the first two opens fail. start() reports it, and the worker keeps trying.
    {
        AudioOut a;
        AudioOut::testFailOpens = 2;
        const bool ok = a.start(Silence);
        const double up = WaitHealthy(a, 4.0);
        Check(!ok && up >= 0, "no device at launch: start() says so, then the device is opened once it is there",
              "up after %.2f s (want within %.0f s)", up, 4);
        AudioOut::testFailOpens = 0;
    }

    // A device that takes 7 s to open: start() gives up at its 5 s timeout instead of waiting for it, and the device
    // still comes up.
    {
        AudioOut a;
        AudioOut::testOpenDelayMs = 7000;
        auto t0 = Clock::now();
        const bool ok = a.start(Silence);
        const double took = Seconds(t0);
        AudioOut::testOpenDelayMs = 0;
        const double up = WaitHealthy(a, 6.0);
        Check(!ok && took < 5.5 && up >= 0, "slow device: start() returns at its timeout", "start took %.2f s (want < %.1f s)",
              took, 5.5);
    }

    std::printf(g_fail ? "%d AUDIO TEST(S) FAILED\n" : "all audio tests passed\n", g_fail);
    return g_fail ? 1 : 0;
}
