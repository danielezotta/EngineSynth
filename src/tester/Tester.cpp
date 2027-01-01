// Engine Synth's app: hear, see and tune a preset without starting a game (App.h), and its offline commands (Offline.h).
//
//   EngineSoundTester.exe [--presets <folder>] [--follow] [--port n] [--volume 0..1] [--loudness dB] [--mix hifi=1]
//       the window. --presets: instead of the presets beside the program. --follow: when another preset in the folder is
//       saved, switch to it. --port: the game's UDP telemetry (default 6777).
//   --render <preset.ini> <out.wav>   a scripted drive.
//   --trace <preset.ini> <trace.csv> <out.wav>   a recorded drive. Takes --camera-track <track.csv> (role and world poses
//       over time, see src\core\Camera.h), --stems <dir> (32-bit float WAVs with stems.json), --mix, --nearer, --poll hz.
//   --dyno <preset.ini> [peakNm]   full-throttle torque and power from the cylinder model.
//   --flyby <preset.ini> <out.wav> [kph] [distanceM]   a pass-by heard from the roadside.
//   --sweep <preset.ini> <out.wav> [throttle]   2000 rpm to the limiter in 4th.
//   --hold <preset.ini> <out.wav> <rpm> <throttle>   4 s steady state.
//   --sound-view <preset.ini> <out.bmp> <rpm> <throttle> [seconds] [speed,speed...] [source] [strobe]
//       the window's scene as pictures, 30 a second, and its sound as <out>.wav. Speeds of time (1, 0.05...) follow one
//       another. No seconds: one picture. source: all, exhaust, intake, walls, block, turbo, gearbox, fans, brakes, tyres.
//   With any of them: --in or --out (only the in-car or the outside listener), --set key=value (repeatable, over the
//   preset's keys), --volume 0..1.5, --loudness dB (playback SPL of full scale at volume 1, default off), --rate hz,
//   --surface tarmac|gravel. Every render also writes <out.wav>.telemetry.csv, the engine's state per 5 ms.

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include "App.h"
#include "Offline.h"

using namespace offline;

namespace {

// Takes an option and its value out of the arguments, wherever they stand. False when there is none (left).
bool Take(std::vector<std::wstring>& args, const wchar_t* name, std::wstring& value)
{
    for (size_t i = 1; i + 1 < args.size(); ++i) {
        if (args[i] != name) continue;
        value = args[i + 1];
        args.erase(args.begin() + i, args.begin() + i + 2);
        return true;
    }
    return false;
}
bool Flag(std::vector<std::wstring>& args, const wchar_t* name)
{
    for (size_t i = 1; i < args.size(); ++i) {
        if (args[i] != name) continue;
        args.erase(args.begin() + i);
        return true;
    }
    return false;
}

int Command(const std::vector<std::wstring>& a)
{
    const auto number = [&](size_t i, float otherwise) { return a.size() > i ? (float)_wtof(a[i].c_str()) : otherwise; };
    const std::wstring& what = a[1];
    if (what == L"--render" && a.size() >= 4) return RunRender(a[2], a[3]);
    if (what == L"--sweep" && a.size() >= 4) return RunSweep(a[2], a[3], number(4, 1));
    if (what == L"--dyno" && a.size() >= 3) return RunDyno(a[2], number(3, 0));
    if (what == L"--trace" && a.size() >= 5) return RunTrace(a[2], a[3], a[4]);
    if (what == L"--flyby" && a.size() >= 4) return RunFlyby(a[2], a[3], number(4, 120), number(5, 8));
    if (what == L"--hold" && a.size() >= 6) return RunHold(a[2], a[3], number(4, 0), number(5, 0));
    if (what == L"--sound-view" && a.size() >= 6) {
        static const wchar_t* shows[scene::kShowCount] = {L"all", L"exhaust", L"intake", L"walls", L"block", L"turbo", L"gearbox", L"fans", L"brakes", L"tyres"};
        int show = 0;
        for (int i = 0; i < scene::kShowCount; ++i) if (a.size() >= 9 && a[8] == shows[i]) show = i;
        std::vector<double> speeds;
        std::wstringstream list(a.size() >= 8 ? a[7] : L"0.005");
        for (std::wstring one; std::getline(list, one, L',');) speeds.push_back(std::clamp(_wtof(one.c_str()), 0.0001, 1.0));
        if (speeds.empty()) speeds.push_back(0.005);
        return RunSoundView(a[2], a[3], number(4, 0), number(5, 0), std::max(0.0f, number(6, 0)), speeds, show, a.size() >= 10 && a[9] == L"strobe", a.back() == L"engine");
    }
    Out("unknown or incomplete command: %s\n", Narrow(what).c_str());
    return 1;
}

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int show)
{
    int count = 0;
    wchar_t** given = CommandLineToArgvW(GetCommandLineW(), &count);
    std::vector<std::wstring> args(given, given + count);
    LocalFree(given);
    std::wstring v;
    while (Take(args, L"--set", v)) g_cliSets.push_back(Narrow(v));
    while (Take(args, L"--volume", v)) g_cliVolume = (float)_wtof(v.c_str());
    while (Take(args, L"--loudness", v)) g_cliLoudness = (float)_wtof(v.c_str());
    while (Take(args, L"--rate", v)) kRate = std::min(std::max(_wtoi(v.c_str()), 8000), 192000);
    while (Take(args, L"--poll", v)) { g_cliPollHz = std::min(std::max(_wtof(v.c_str()), 0.0), 2000.0); g_cliPollStamped = true; }
    while (Take(args, L"--poll-step", v)) { g_cliPollHz = std::min(std::max(_wtof(v.c_str()), 0.0), 2000.0); g_cliPollStamped = false; }
    while (Take(args, L"--nearer", v)) g_cliNearer = (float)_wtof(v.c_str());
    while (Take(args, L"--surface", v)) g_cliSurface = v == L"gravel" ? 1 : v == L"tarmac" ? 0 : -1;
    while (Take(args, L"--mix", v)) g_cliMix = Narrow(v);
    while (Take(args, L"--camera-track", v)) g_cameraTrack = v;
    while (Take(args, L"--stems", v)) g_stemsDir = v;
    while (Flag(args, L"--in")) g_cliInterior = 1;
    while (Flag(args, L"--out")) g_cliInterior = 0;

    app::Options o;
    wchar_t self[MAX_PATH];
    GetModuleFileNameW(nullptr, self, MAX_PATH);
    o.folder = std::filesystem::path(self).parent_path().wstring();
    o.presets = o.folder + L"\\presets";
    while (Take(args, L"--presets", v)) o.presets = std::filesystem::absolute(v).wstring();
    while (Take(args, L"--port", v)) o.port = _wtoi(v.c_str());
    while (Flag(args, L"--follow")) o.follow = true;
    if (args.size() > 1) {
        if (!AttachConsole(ATTACH_PARENT_PROCESS)) AllocConsole();
        return Command(args);
    }
    o.rate = kRate;
    o.volume = g_cliVolume;
    if (g_cliLoudness >= 0) o.loudness = g_cliLoudness;
    if (!g_cliMix.empty()) {   // the window takes --mix's hifi and agc; the other items are for --trace
        MixTrim m;
        std::string err;
        if (ParseMixTrim(g_cliMix, m, err)) {
            if (m.hifi >= 0) o.hifi = m.hifi > 0 ? 1.0f : 0.0f;
            o.cameraAgc = m.cameraAgc;
        }
    }
    return app::Run(instance, show, o);
}
