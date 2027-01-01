// Live telemetry and playback for the original Assetto Corsa on Windows.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include "../../core/AudioOut.h"
#include "../../synth/Engine.h"
#include "CspTelemetry.h"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace {

// Prefixes of the documented acpmf_physics and acpmf_graphics pages.
// The game may append fields. The companion only maps the fields it reads.
struct PhysicsPage {
    std::int32_t packetId;
    float gas;
    float brake;
    float fuel;
    std::int32_t gear;
    std::int32_t rpm;
    float steering;
    float speedKph;
};

struct GraphicsPage {
    std::int32_t packetId;
    std::int32_t status;
};

// Prefix of acpmf_static, up to the engine's limiter (0: the car has none).
struct StaticPage {
    wchar_t versions[2][15];
    std::int32_t sessions, cars;
    wchar_t carModel[33];   // cut to 32 characters
    wchar_t names[4][33];
    std::int32_t sectors;
    float maxTorque, maxPower;
    std::int32_t maxRpm;
};

static_assert(offsetof(StaticPage, carModel) == 68 && offsetof(StaticPage, maxRpm) == 412);
static_assert(sizeof(PhysicsPage) == 32 && offsetof(PhysicsPage, rpm) == 20);
static_assert(sizeof(GraphicsPage) == 8);
constexpr int liveStatus = 2;
// The in-game app plays 5 dB over the RBR plugin's 100%: at the same level it was heard as very low next to the
// game's other sounds. The synth's limiter holds the peaks.
constexpr float appVolume = 1.8f, appExhaust = 1.4f;   // the equalizer's defaults in csp/EngineSynthBridge.lua, for when it isn't running

template <typename Page>
class SharedPage {
public:
    ~SharedPage() { close(); }

    const volatile Page* open(const wchar_t* name)
    {
        if (page_) return page_;
        const HANDLE mapping = OpenFileMappingW(FILE_MAP_READ, FALSE, name);
        if (mapping) {
            page_ = static_cast<const volatile Page*>(MapViewOfFile(mapping, FILE_MAP_READ, 0, 0, sizeof(Page)));
            CloseHandle(mapping);
        }
        return page_;
    }

    void close()
    {
        if (page_) UnmapViewOfFile(const_cast<const Page*>(page_));
        page_ = nullptr;
    }

private:
    const volatile Page* page_ = nullptr;
};

std::atomic<bool> running{true};

// The limiter of the car being driven, once the game has written its page; 0 if it has none or does not say in time.
int GameLimiter(const wchar_t* car, HANDLE parent)
{
    SharedPage<StaticPage> page;
    for (int i = 0; i < 200 && running.load() && WaitForSingleObject(parent, 0) == WAIT_TIMEOUT; ++i) {
        if (const auto* p = page.open(L"Local\\acpmf_static")) {
            wchar_t model[33] = {};
            for (int k = 0; k < 32; ++k) model[k] = p->carModel[k];
            // A page left over from the last session still names the other car.
            if (_wcsnicmp(model, car, 32) == 0 && p->maxRpm > 0) return p->maxRpm;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return 0;
}

BOOL WINAPI StopOnCtrl(DWORD event)
{
    if (event != CTRL_C_EVENT && event != CTRL_BREAK_EVENT) return FALSE;
    running.store(false);
    return TRUE;
}

void Usage()
{
    std::puts("Usage: EngineSynthAC.exe <preset.ini> [--out]\n"
              "Uses the cabin mix by default. --out selects the preset's exterior mix.\n"
              "Start a live driving session in the original Assetto Corsa. Press Ctrl+C to exit.");
}

} // namespace

int wmain(int argc, wchar_t** argv)
{
    if (argc == 2 && std::wcscmp(argv[1], L"--help") == 0) {
        Usage();
        return 0;
    }
    if (argc < 2) {
        Usage();
        return 2;
    }
    bool outside = false, cspEnabled = false, appMix = false;
    const wchar_t* car = nullptr;
    std::unique_ptr<void, decltype(&CloseHandle)> parent(nullptr, CloseHandle);
    for (int i = 2; i < argc; ++i) {
        if (std::wcscmp(argv[i], L"--out") == 0 && !outside) {
            outside = true;
        } else if (std::wcscmp(argv[i], L"--csp") == 0 && !cspEnabled) {
            cspEnabled = true;
        } else if (std::wcscmp(argv[i], L"--app-mix") == 0 && !appMix) {
            appMix = true;
        } else if (std::wcscmp(argv[i], L"--car") == 0 && !car && i + 1 < argc) {
            car = argv[++i];
        } else if (std::wcscmp(argv[i], L"--parent") == 0 && !parent && i + 1 < argc) {
            const wchar_t* text = argv[++i];
            wchar_t* end = nullptr;
            errno = 0;
            const unsigned long pid = std::wcstoul(text, &end, 10);
            if (*text < L'0' || *text > L'9' || *end != L'\0' || !pid || errno == ERANGE) {
                std::fputs("Invalid parent process ID.\n", stderr);
                return 2;
            }
            parent.reset(OpenProcess(SYNCHRONIZE, FALSE, pid));
            if (!parent || WaitForSingleObject(parent.get(), 0) != WAIT_TIMEOUT) {
                std::fputs("The Assetto Corsa app process is unavailable.\n", stderr);
                return 1;
            }
        } else {
            Usage();
            return 2;
        }
    }

    es::Preset preset;
    std::string error;
    if (!es::LoadPreset(argv[1], preset, error)) {
        std::fprintf(stderr, "Preset error: %s\n", error.c_str());
        return 1;
    }
    // Above its limiter the synth cuts most firings: a mod that revs higher than the preset's car would stutter there.
    if (car && parent) {
        const int limiter = GameLimiter(car, parent.get());
        if (limiter > preset.idleRpm + 2000 && limiter < 20000) preset.limiterRpm = static_cast<float>(limiter);
        std::printf("Limiter %.0f rpm (%s).\n", preset.limiterRpm, limiter ? "game" : "preset");
    }
    syn::Engine synth;
    if (!synth.setPreset(preset)) {
        std::fprintf(stderr, "Preset refused: %s\n", synth.error().c_str());
        return 1;
    }
    synth.setInteriorMix(outside ? 0.0f : 1.0f);
    synth.setVolume(appMix ? appVolume : 0.5f);
    es::MixTrim mix;
    if (appMix) {
        synth.setLoudness(95.0f);
        mix.exhaust = appExhaust;
        mix.cameraAgc = 1.0f;
        mix.hifi = 1.0f;   // as the RBR plugin's HiFi=1
        synth.setMixTrim(mix);
    }
    es::EngineInput input;
    input.active = false;
    input.clutchConf = 0;
    input.handbrakeConf = 0;
    input.surface = 0;
    synth.setInput(input);

    SetConsoleCtrlHandler(StopOnCtrl, TRUE);
    const auto meter = std::make_unique<acs::MixMeter>();
    es::AudioOut audio;
    if (!audio.start([&synth, &meter](float* out, int frames) { meter->Render(synth, out, frames); }, synth.sampleRate()))
        std::fprintf(stderr, "Audio will retry: %s\n", audio.error().c_str());

    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    constexpr auto staleAfter = 1s;
    const auto start = Clock::now();
    auto lastAdvance = start;
    SharedPage<PhysicsPage> physics;
    SharedPage<GraphicsPage> graphics;
    std::optional<std::int32_t> lastPacket;
    bool fresh = false;
    unsigned session = 0;
    auto csp = cspEnabled ? std::make_unique<acs::CspTelemetry>(preset) : nullptr;
    bool usingCsp = false;
    std::printf("Waiting for live Assetto Corsa telemetry (%s).\n", preset.name.c_str());
    std::fflush(stdout);

    while (running.load() && (!parent || WaitForSingleObject(parent.get(), 0) == WAIT_TIMEOUT)) {
        const auto now = Clock::now();
        const double seconds = std::chrono::duration<double>(now - start).count();
        if (csp && csp->Poll(seconds)) {
            if (!usingCsp) {
                csp->Reset();
                usingCsp = true;
                std::puts("CSP camera and replay telemetry connected.");
                std::fflush(stdout);
            }
            if (csp->Apply(seconds, input, session)) synth.setInput(input);
            float volume;
            if (appMix && csp->Mix(volume, mix)) {
                synth.setVolume(volume);
                synth.setMixTrim(mix);
            }
            csp->Meters(*meter);
            csp->Acknowledge(input.active && audio.healthy());
            std::this_thread::sleep_for(5ms);
            continue;
        }
        if (usingCsp) {
            csp->Acknowledge(false);
            usingCsp = false;
            input = {};
            input.active = false;
            input.clutchConf = input.handbrakeConf = 0;
            input.surface = 0;
            input.seekId = ++session;
            synth.setInput(input);
            lastPacket.reset();
            fresh = false;
        }
        const auto* p = physics.open(L"Local\\acpmf_physics");
        const auto* g = graphics.open(L"Local\\acpmf_graphics");
        if (p && g) {
            const auto packet = p->packetId;
            if (!lastPacket || packet != *lastPacket) {
                es::EngineInput next = input;
                next.rpm = static_cast<float>(p->rpm);
                next.throttle = p->gas;
                next.brake = p->brake;
                next.gear = p->gear;
                next.speedKph = p->speedKph;
                if (packet == p->packetId) {
                    if (!lastPacket) lastAdvance = now;
                    else fresh = true;
                    if (fresh) {
                        lastAdvance = now;
                        input = next;
                        input.captureTime = seconds;
                    }
                    lastPacket = packet;
                }
            }
        }
        const bool active = g && g->status == liveStatus && fresh && now - lastAdvance < staleAfter;
        if (active != input.active) {
            if (active) ++session;
            std::puts(active ? "Live telemetry connected." : "Live telemetry paused or unavailable.");
            std::fflush(stdout);
        }
        input.active = active;
        input.seekId = session;
        synth.setInput(input);

        if (now - lastAdvance >= staleAfter) {
            // Release old views so a restarted game can create its own pages.
            physics.close();
            graphics.close();
            lastPacket.reset();
            fresh = false;
            lastAdvance = now;
        }
        std::this_thread::sleep_for((p && g) ? 10ms : 100ms);
    }
    if (csp) csp->Acknowledge(false);
    audio.stop();
    SetConsoleCtrlHandler(StopOnCtrl, FALSE);
    return 0;
}
