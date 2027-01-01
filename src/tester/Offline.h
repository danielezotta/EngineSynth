// The app's offline commands: a preset rendered to a WAV or measured without opening the window.
#pragma once
#include "../core/Preset.h"
#include "../core/WavWriter.h"
#include "../synth/Engine.h"
#include "Player.h"
#include "Scene.h"
#include "TraceRender.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace offline {

using namespace es;

// Options that may stand anywhere on the command line.
int kRate = 48000;                        // --rate: the commands render (and write their wav) at this rate
float g_cliInterior = -1;                 // --in / --out, < 0 = preset or trace value
float g_cliVolume = 1;                    // --volume
float g_cliLoudness = -1;                 // --loudness dB; < 0 = not given: off for the commands, 95 in the window
std::wstring g_cameraTrack, g_stemsDir;   // --camera-track, --stems (--trace)
std::string g_cliMix;                     // --mix exhaust=1.5,highcut=0.75 (--trace)
float g_cliNearer = 1;                    // --nearer 0.5 (--trace)
double g_cliPollHz = 0;                   // --poll hz / --poll-step hz (--trace): TraceOptions::pollS
bool g_cliPollStamped = true;
int g_cliSurface = -1;                    // --surface tarmac|gravel (--trace, --flyby): the tyres outside; -1 = the preset's

void Out(const char* fmt, ...)
{
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    DWORD w;
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), buf, (DWORD)strlen(buf), &w, nullptr);
}

// The engine, printing why it didn't take a preset: the offline commands then fail (exit 1) without writing their output.
struct AnySynth : syn::Engine {
    explicit AnySynth(int rate) : syn::Engine(rate) {}
    bool setPreset(const Preset& p)
    {
        const bool taken = syn::Engine::setPreset(p);
        if (!taken) Out("preset refused: %s\n", error().c_str());
        return taken;
    }
};

const wchar_t* GearName(int g)
{
    static const wchar_t* names[] = {L"R", L"N", L"1", L"2", L"3", L"4", L"5", L"6", L"7", L"8", L"9", L"10", L"11", L"12", L"13", L"14", L"15", L"16"};
    return g >= 0 && g <= 17 ? names[g] : L"?";
}

// Road speed in 4th (RBR gear 5) at rpm, from the preset's own ratio (its top gear if it has fewer).
float FourthGearKph(const Preset& p, float rpm)
{
    const float ratio = p.simGearRatios.empty() ? 1.3f : p.simGearRatios[std::min<size_t>(3, p.simGearRatios.size() - 1)];
    return rpm / 60.0f / ratio / p.finalDriveRatio * 6.2832f * p.wheelRadius * 3.6f;
}

std::vector<std::string> g_cliSets;   // --set key=value: applied on top of the preset file (A/B runs, fitting)

float Mean(const std::vector<float>& v)
{
    double s = 0;
    for (float x : v) s += x;
    return v.empty() ? 0.0f : (float)(s / v.size());
}

// Coefficient of variation in %: cycle-to-cycle scatter of the IMEP (real engines ~1-3% at full load, more at idle).
float CovPct(const std::vector<float>& v)
{
    if (v.size() < 2) return 0;
    double m = Mean(v), s = 0;
    for (float x : v) s += (x - m) * (x - m);
    return m != 0 ? (float)(100.0 * std::sqrt(s / (v.size() - 1)) / std::fabs(m)) : 0.0f;
}

bool LoadCli(const std::wstring& presetPath, Preset& p)
{
    std::string err;
    if (!LoadPreset(presetPath, p, err, g_cliSets)) { Out("preset error: %s\n", err.c_str()); return false; }
    if (!err.empty()) Out("warnings:\n%s", err.c_str());
    return true;
}

// The synth's state per rendered block, next to the wav as <out>.telemetry.csv: lines a render up with its
// drive (same t, rpm, throttle, gear columns as a --trace file).
struct TelemetryLog {
    FILE* f = nullptr;
    explicit TelemetryLog(const std::wstring& wavPath)
    {
        if (_wfopen_s(&f, (wavPath + L".telemetry.csv").c_str(), L"w") != 0) f = nullptr;
        if (f) fputs("# t,rpm,throttle,gear,speedKph,boost,map_bar,pexh_bar,cexh_ms,imep_bar,pmax_bar,texit_k,mach_runner,mach_out,mach_tail\n", f);
    }
    ~TelemetryLog() { if (f) fclose(f); }
    void Row(float t, const EngineInput& in, const EngineStatus& s)
    {
        if (!f) return;
        fprintf(f, "%.4f,%.1f,%.3f,%d,%.1f,%.3f,%.3f,%.3f,%.1f,%.2f,%.1f,%.0f,%.4f,%.4f,%.4f\n", t, s.rpm, in.throttle, in.gear,
                in.speedKph, s.boost, s.map * 1e-5f, s.pExh * 1e-5f, s.cExh, s.imep * 1e-5f, s.pmax * 1e-5f, s.tExit, s.machRunner,
                s.machOut, s.machTail);
    }
};

int RunRender(const std::wstring& presetPath, const std::wstring& outPath)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;

    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    synth.setInteriorMix(g_cliInterior);
    synth.setVolume(g_cliVolume);
    synth.setLoudness(std::max(g_cliLoudness, 0.0f));
    DriveSim sim;
    sim.reset(p);

    const int block = 240;                  // 5 ms
    const float dt = block / (float)kRate;
    std::vector<float> all, buf(2 * block);   // stereo, interleaved
    TelemetryLog tlog(outPath);
    const float slow = p.limiterRpm < 4000 ? p.limiterRpm / 7800 : 1;   // a truck's engine shifts at its own speeds
    enum Phase { IDLE, BLIPS, LAUNCH, PULL, BRAKE, LIMITER, COAST } phase = IDLE;
    float t = 0, phaseT = 0, shiftWait = 0;
    double sumSq = 0, peak = 0;
    int nanCount = 0;
    auto t0 = std::chrono::steady_clock::now();

    Out(" time  phase    rpm  gear   km/h  boost  als  rms    peak\n");
    while (t < 36.0f) {
        // Scripted driver.
        switch (phase) {
        case IDLE:
            sim.throttle = 0;
            if (phaseT > 2.5f) { phase = BLIPS; phaseT = 0; }
            break;
        case BLIPS:
            sim.throttle = (phaseT < 0.3f || (phaseT > 1.5f && phaseT < 1.75f)) ? 1.0f : 0.0f;
            if (phaseT > 3.0f) { phase = LAUNCH; phaseT = 0; sim.clutchPedal = 1; sim.shiftUp(); }
            break;
        case LAUNCH:
            sim.throttle = phaseT > 0.2f ? 1.0f : 0.0f;
            sim.clutchPedal = std::max(0.0f, 1.0f - std::max(0.0f, phaseT - 0.3f) / 0.5f);
            if (phaseT > 0.8f) { phase = PULL; phaseT = 0; }
            break;
        case PULL:
            sim.throttle = 1;
            if (sim.rpm() > 7200 * slow && sim.gear() < 6 && shiftWait <= 0) { sim.shiftUp(); shiftWait = 0.3f; }
            if ((sim.gear() == 6 && phaseT > 2.0f && sim.rpm() > 6500 * slow) || phaseT > 14.0f) { phase = BRAKE; phaseT = 0; }
            break;
        case BRAKE:
            sim.throttle = 0;
            sim.brake = 0.6f;
            if (sim.rpm() < 5200 * slow && sim.gear() > 3 && shiftWait <= 0) { sim.shiftDown(); shiftWait = 0.5f; }
            if (sim.gear() == 3 && phaseT > 2.0f) { phase = LIMITER; phaseT = 0; sim.brake = 0; }
            break;
        case LIMITER:
            sim.throttle = 1;
            if (phaseT > 4.0f) { phase = COAST; phaseT = 0; }
            break;
        case COAST:
            sim.throttle = 0;
            sim.brake = 0.5f;
            if (sim.speedKph() < 25 && sim.gear() > 1 && shiftWait <= 0) { sim.clutchPedal = 1; sim.shiftDown(); shiftWait = 0.15f; }
            break;
        }
        shiftWait -= dt;
        for (int i = 0; i < 10; ++i) sim.step(dt / 10);

        EngineInput in;
        in.rpm = sim.rpm(); in.throttle = sim.throttle; in.gear = sim.gear();
        in.speedKph = sim.speedKph(); in.clutch = sim.clutchPedal; in.brake = sim.brake;
        synth.setInput(in);
        synth.render(buf.data(), block);
        tlog.Row(t, in, synth.status());
        for (float s : buf) {
            if (!std::isfinite(s)) ++nanCount;
            sumSq += (double)s * s;
            peak = std::max(peak, (double)std::fabs(s));
        }
        all.insert(all.end(), buf.begin(), buf.end());

        t += dt; phaseT += dt;
        if ((int)(t / 0.5f) != (int)((t - dt) / 0.5f)) {
            static const char* names[] = {"idle", "blips", "launch", "pull", "brake", "limiter", "coast"};
            EngineStatus st = synth.status();
            int n = (int)(kRate * 0.5f) * 2;   // samples in 0.5 s, both channels
            Out("%5.1f  %-7s %5.0f   %s  %5.0f   %3.0f%%  %s  %.3f  %.3f\n", t, names[phase], sim.rpm(), Narrow(GearName(sim.gear())).c_str(),
                sim.speedKph(), st.boost * 100, st.als ? "ALS" : "   ", std::sqrt(sumSq / n), peak);
            sumSq = 0; peak = 0;
        }
    }
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    Out("rendered %.1f s of audio in %.2f s (%.0fx realtime), non-finite samples: %d\n", t, secs, t / secs, nanCount);
    if (!WriteWav16(outPath, all, kRate)) { Out("cannot write wav\n"); return 1; }
    Out("wrote %s\n", Narrow(outPath).c_str());
    return nanCount ? 2 : 0;
}

// Full-throttle sweep 2000 rpm (a slow engine: 0.4 x its limiter) -> limiter in 4th, gearbox and turbo held steady: exposes exhaust resonances.
int RunSweep(const std::wstring& presetPath, const std::wstring& outPath, float throttle)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    synth.setInteriorMix(g_cliInterior);
    synth.setVolume(g_cliVolume);
    synth.setLoudness(std::max(g_cliLoudness, 0.0f));
    const int block = 240;
    const float seconds = 12.0f, first = std::min(2000.0f, 0.4f * p.limiterRpm);
    std::vector<float> all, buf(2 * block);   // stereo, interleaved
    TelemetryLog tlog(outPath);
    for (float t = 0; t < seconds; t += block / (float)kRate) {
        EngineInput in;
        in.rpm = first + (p.limiterRpm - 150.0f - first) * std::min(1.0f, t / (seconds - 1.0f));
        in.throttle = throttle;
        in.gear = 5;
        in.speedKph = FourthGearKph(p, in.rpm);
        synth.setInput(in);
        synth.render(buf.data(), block);
        tlog.Row(t, in, synth.status());
        all.insert(all.end(), buf.begin(), buf.end());
    }
    if (!WriteWav16(outPath, all, kRate)) return 1;
    Out("wrote %s (rpm %.0f -> %.0f over %.0f s)\n", Narrow(outPath).c_str(), first, p.limiterRpm - 150.0f, seconds - 1.0f);
    return 0;
}

// Steady state: fixed rpm and throttle for 4 s in 4th gear (for spectra without sweep smearing).
int RunHold(const std::wstring& presetPath, const std::wstring& outPath, float rpm, float throttle)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    synth.setInteriorMix(g_cliInterior);
    synth.setVolume(g_cliVolume);
    synth.setLoudness(std::max(g_cliLoudness, 0.0f));
    const int block = 240;
    std::vector<float> all, buf(2 * block);   // stereo, interleaved
    TelemetryLog tlog(outPath);
    std::vector<float> cov;   // first cylinder's IMEP per cycle after 1 s
    int lastCycle = -1;
    for (int i = 0; i < kRate * 4 / block; ++i) {
        EngineInput in;
        in.rpm = rpm;
        in.throttle = throttle;
        in.gear = 5;
        in.speedKph = FourthGearKph(p, rpm);
        synth.setInput(in);
        synth.render(buf.data(), block);
        EngineStatus s = synth.status();
        tlog.Row(i * block / (float)kRate, in, s);
        if (i * block >= kRate && s.cycles0 != lastCycle) { cov.push_back(s.imep0); lastCycle = s.cycles0; }
        all.insert(all.end(), buf.begin(), buf.end());
    }
    EngineStatus st = synth.status();
    Out("IMEP cylinder 1: %.2f bar, COV %.2f%% over %d cycles; exhaust back pressure %.3f bar, gas sound speed %.0f m/s, cylinder exit gas %.0f K\n",
        Mean(cov) * 1e-5f, CovPct(cov), (int)cov.size(), st.pExh * 1e-5f, st.cExh, st.tExit);
    Out("mean exhaust flow, Mach: runner %.3f  collector outlet %.3f  tailpipe %.3f\n", st.machRunner, st.machOut, st.machTail);
    Out("manifold %.3f bar, residual gas %.2f (worst cylinder %.2f), state clamps %d, outflow limits %d%s\n", st.map * 1e-5f,
            st.residual, st.residualMax, st.clamps, st.outflowLimits, st.restrictorFloor ? ", restrictor cap under its floor" : "");
    return WriteWav16(outPath, all, kRate) ? 0 : 1;
}

// The scene and its sound without the window, 30 pictures a second: a fixed rpm and throttle at one or more speeds of time,
// each for its share of the seconds. One picture when seconds is 0. Beside the pictures the sound as <out>.wav.
int RunSoundView(const std::wstring& presetPath, const std::wstring& outPath, float rpm, float throttle, float seconds, const std::vector<double>& speeds,
                 int show, bool strobe, bool atEngine)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    auto tape = std::make_shared<syn::WaveCapture>(kRate);
    synth.captureWaves(tape);
    synth.setInteriorMix(0);
    synth.setLoudness(g_cliLoudness < 0 ? 95 : g_cliLoudness);
    synth.setVolume(g_cliVolume);
    EngineInput in;
    in.active = true; in.rpm = rpm; in.throttle = throttle; in.gear = 5; in.speedKph = FourthGearKph(p, rpm);
    constexpr int width = 1280, height = 800, fps = 30;
    std::vector<float> sound, block((size_t)2 * kRate / fps);
    HWND hidden = CreateWindowExW(0, L"STATIC", L"", WS_POPUP, 0, 0, 16, 16, nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);
    int result = 1;
    {
        gl::Context context(hidden);
        if (context.Begin()) {
            gl::Offscreen target(width, height);
            if (!target.Ok()) Out("this graphics driver cannot draw offscreen\n");
            gl::Fonts fonts;
            fonts.Make(1.25f);
            scene::Scene view;
            view.show = show; view.strobe = strobe;
            view.SetModel(std::make_shared<scene::Model>(p, (float)kRate));
            if (atEngine) view.View(0.9, 0.45, 2.0, true);
            view.SetTape(tape);
            auto player = std::make_unique<app::Player>(synth, kRate);
            for (int i = 0; i < 2 * fps; ++i) { synth.setInput(in); player->Render(block.data(), kRate / fps); }   // settled first
            const int frames = std::max(1, (int)(seconds * fps));
            for (int i = 0; i < frames && target.Ok(); ++i) {
                player->SetSpeed(speeds[std::min<size_t>(speeds.size() - 1, i * speeds.size() / frames)]);
                synth.setInput(in);
                player->Render(block.data(), kRate / fps);
                sound.insert(sound.end(), block.begin(), block.end());
                const auto now = player->Made();
                view.Compute(now.time, now.rate, i ? 1.0 / fps : 1.0);
                target.Begin();
                view.Draw({0, 0, (float)width, (float)height}, width, height, fonts);
                std::wstring path = outPath;
                if (frames > 1) {
                    wchar_t number[16];
                    swprintf_s(number, L"_%04d", i);
                    path.insert(path.find_last_of(L'.'), number);
                }
                if (!gl::WriteBmp(path, width, height, target.Read())) { Out("cannot write the picture\n"); break; }
                if (i + 1 == frames) result = 0;
            }
        }
    }
    DestroyWindow(hidden);
    if (!result && seconds > 0 && !WriteWav16(outPath.substr(0, outPath.find_last_of(L'.')) + L".wav", sound, kRate)) { Out("cannot write the sound\n"); return 1; }
    return result;
}

// Pass-by: the car runs flat out at a constant speed past a listener standing distance m from its line, 1.5 m
// up, facing the road, from 150 m before to 150 m after (outside listener only). The gear is the one that puts
// the engine nearest 75% of the limiter. Exercises the propagation paths: the engine hears it as a world-space
// camera (true flight time, Doppler from the moving delay, spreading, air absorption, the tailpipe's beaming).
int RunFlyby(const std::wstring& presetPath, const std::wstring& outPath, float kph, float distance)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    kph = std::max(10.0f, kph);
    distance = std::max(1.0f, distance);
    const float wheelRpm = kph / 3.6f / (6.2832f * p.wheelRadius) * 60.0f;
    int gear = 0;
    for (int g = 0; g < (int)p.simGearRatios.size(); ++g) {
        float rpm = wheelRpm * p.simGearRatios[g] * p.finalDriveRatio;
        float best = wheelRpm * p.simGearRatios[gear] * p.finalDriveRatio;
        if (std::fabs(rpm - 0.75f * p.limiterRpm) < std::fabs(best - 0.75f * p.limiterRpm)) gear = g;
    }
    const float rpm = std::min(wheelRpm * p.simGearRatios[gear] * p.finalDriveRatio, p.limiterRpm - 200.0f);
    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    if (!g_cliMix.empty()) {
        MixTrim m;
        std::string err;
        if (!ParseMixTrim(g_cliMix, m, err)) { Out("%s\n", err.c_str()); return 1; }
        synth.setMixTrim(m);
    }
    synth.setInteriorMix(0.0f);
    synth.setVolume(g_cliVolume);
    synth.setLoudness(std::max(g_cliLoudness, 0.0f));
    const int block = 48;   // 1 ms position updates
    const float v = kph / 3.6f, L = 150.0f;
    std::vector<float> all, buf(2 * block);
    TelemetryLog tlog(outPath);
    int nanCount = 0;
    const int blocks = (int)std::ceil(2.0f * L / v * kRate / block);
    for (int bi = 0; bi < blocks; ++bi) {
        const float t = (float)((double)bi * block / kRate);   // on the synth's audio clock: sample 0 = 0
        float x = -L + v * t;   // car position along the road; the listener stands at 0
        EngineInput in;
        in.rpm = rpm; in.throttle = 1; in.gear = gear + 2; in.speedKph = kph;
        in.surface = g_cliSurface;
        in.listenerNearer = g_cliNearer;
        in.camera.valid = in.camera.groundValid = true;
        in.camera.groundZ = 0;
        in.camera.audioTime = in.camera.captureTime = t;
        in.camera.role = ListenerRole::Exterior;
        in.camera.car.p = Vec3(x, 0, 0);                       // heading +x along the road
        in.camera.mic.p = Vec3(0, -distance, 1.5);             // on the car's right, facing the road (+y)
        in.camera.mic.q = Quat::Yaw(3.14159265 / 2);
        synth.setInput(in);
        synth.render(buf.data(), block);
        tlog.Row(t, in, synth.status());
        for (float s : buf) if (!std::isfinite(s)) ++nanCount;
        all.insert(all.end(), buf.begin(), buf.end());
    }
    if (!WriteWav16(outPath, all, kRate)) { Out("cannot write wav\n"); return 1; }
    Out("wrote %s: %.0f km/h in gear %d at %.0f rpm, passing %.1f m away at t = %.1f s, non-finite samples: %d\n",
        Narrow(outPath).c_str(), kph, gear + 1, rpm, distance, L / v, nanCount);
    return nanCount ? 2 : 0;
}

// Engine dyno for excitation = physical: full throttle held at each rpm until boost and gas temperature
// settle, then the cylinder model's net indicated mean pressure is turned into brake torque with a
// Chen-Flynn friction estimate, FMEP = frictionMep + 0.005 pmax + 0.09 Sp + 0.0009 Sp^2 (bar, Sp = mean
// piston speed m/s). Prints a table; with peakNm > 0 it also lists peakNm x the preset torque curve.
int RunDyno(const std::wstring& presetPath, float refPeakNm)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    const float vd = 3.14159265f * 0.25f * p.bore * p.bore * p.stroke * p.cylinders();
    Out("%s: %.0f cc\n  rpm   MAP bar  pmax bar  IMEP bar  FMEP bar  BMEP bar  torque Nm  power hp  COV %%%s\n", p.name.c_str(), vd * 1e6f,
        refPeakNm > 0 ? "   preset curve Nm" : "");
    std::vector<float> buf(2 * 240);
    for (float rpm = std::min(1500.0f, 0.3f * p.limiterRpm); rpm <= p.limiterRpm - 100.0f; rpm += 250) {
        AnySynth synth(kRate);
        if (!synth.setPreset(p)) return 1;
        EngineInput in;
        in.rpm = rpm; in.throttle = 1; in.gear = 5; in.speedKph = 100;
        synth.setInput(in);
        double imep = 0, pmax = 0, map = 0, ve = 0, res = 0, spark = 0, retard = 0, scPower = 0, scPr = 0;
        int n = 0, lastCycle = -1;
        std::vector<float> cyc;
        for (int b = 0; b < kRate * 3 / 240; ++b) {   // 2 s to settle, then average 1 s
            synth.render(buf.data(), 240);
            if (b >= kRate * 2 / 240) {
                EngineStatus st = synth.status();
                imep += st.imep; pmax += st.pmax; map += st.map; ve += st.ve; res += st.residual;
                spark += st.spark; retard += st.knockRetard; scPower += st.superchargerPower; scPr += st.compressorPr; ++n;
                if (st.cycles0 != lastCycle) { cyc.push_back(st.imep0); lastCycle = st.cycles0; }
            }
        }
        imep /= n * 1e5; pmax /= n * 1e5; map /= n * 1e5;
        float sp = 2.0f * p.stroke * rpm / 60.0f;
        float fmep = p.frictionMep + 0.005f * (float)pmax + 0.09f * sp + 0.0009f * sp * sp;
        // A Roots supercharger's belt takes its drive power off the crank: as a mean pressure over the swept volume.
        float scMep = (float)(scPower / n) / (vd * rpm / 120.0f) / 1e5f;
        fmep += scMep;
        float bmep = (float)imep - fmep;
        float torque = bmep * 1e5f * vd / (4.0f * 3.14159265f);
        float hp = torque * rpm * 2.0f * 3.14159265f / 60.0f / 745.7f;
        float cov = CovPct(cyc);   // IMEP scatter of cylinder 1 over the averaged second
        if (refPeakNm > 0)
            Out("%5.0f  %7.2f  %8.1f  %8.1f  %8.2f  %8.1f  %9.0f  %8.0f  %5.1f  %16.0f\n", rpm, map, pmax, imep, fmep, bmep, torque, hp, cov, refPeakNm * p.torqueAt(rpm));
        else
            Out("%5.0f  %7.2f  %8.1f  %8.1f  %8.2f  %8.1f  %9.0f  %8.0f  %5.1f\n", rpm, map, pmax, imep, fmep, bmep, torque, hp, cov);
        Out("       VE %.2f, residual %.0f%%, spark %.1f deg BTDC (knock retard %.1f)\n", ve / n, 100.0 * res / n, spark / n, retard / n);
        if (p.supercharger)
            Out("       supercharger: delivery %.2f bar abs, drive %.1f kW (%.2f bar of the FMEP)\n", scPr / n * 1.01325, scPower / n / 1000.0, scMep);
    }
    return 0;
}

// Replays a recorded or estimated drive: CSV rows "t,rpm,throttle,gear,speedKph,clutch[,interior[,handbrake,coolantC]]" (gear in
// RBR convention, lines starting with a letter or '#' are skipped). Used to render the same drive as a
// reference recording. With --camera-track the camera follows the track (events split the
// blocks); with --stems the engine's stems go to that folder. Both are checked before anything is written.
int RunTrace(const std::wstring& presetPath, const std::wstring& tracePath, const std::wstring& outPath)
{
    Preset p;
    if (!LoadCli(presetPath, p)) return 1;
    FILE* f = nullptr;
    if (_wfopen_s(&f, tracePath.c_str(), L"rb") != 0 || !f) { Out("cannot open trace\n"); return 1; }
    std::string text;
    char chunk[4096];
    for (size_t got; (got = fread(chunk, 1, sizeof chunk, f)) > 0;) text.append(chunk, got);
    fclose(f);
    std::vector<TraceRow> rows = ParseTrace(text);
    if (rows.size() < 2) { Out("trace needs at least 2 rows\n"); return 1; }
    CameraTrack camera;
    if (!g_cameraTrack.empty()) {
        std::string err;
        if (!camera.Load(g_cameraTrack, err)) { Out("%s\n", err.c_str()); return 1; }
    }

    AnySynth synth(kRate);
    if (!synth.setPreset(p)) return 1;
    if (!g_cliMix.empty()) {
        MixTrim m;
        std::string err;
        if (!ParseMixTrim(g_cliMix, m, err)) { Out("%s\n", err.c_str()); return 1; }
        synth.setMixTrim(m);
    }
    TraceOptions o;
    o.interior = g_cliInterior;
    o.volume = g_cliVolume;
    o.loudness = std::max(g_cliLoudness, 0.0f);
    o.nearer = g_cliNearer;
    o.surface = g_cliSurface;
    o.pollS = g_cliPollHz > 0 ? 1.0 / g_cliPollHz : 0.0;
    o.pollStamped = g_cliPollStamped;
    o.camera = g_cameraTrack.empty() ? nullptr : &camera;
    o.stems = !g_stemsDir.empty();
    TraceResult res;
    TelemetryLog tlog(outPath);
    auto t0 = std::chrono::steady_clock::now();
    // The output limiter over the render: share of the time it holds the level more than 0.5 dB down, its mean
    // reduction while it does (per block's lowest gain), and its deepest.
    double limShare = 0, limDb = 0, limDeep = 0;
    int limBlocks = 0, limHeld = 0;
    if (!RenderTrace(synth, rows, o, res, [&](float t, const EngineInput& in, const EngineStatus& s) {
            tlog.Row(t, in, s);
            const double db = -20.0 * std::log10(std::max(s.limiterMinGain, 1e-6f));
            ++limBlocks; limShare += s.limiterShare; limDeep = std::max(limDeep, db);
            if (s.limiterShare > 0) { ++limHeld; limDb += db; }
        })) {
        Out("%s\n", res.err.c_str());
        return 1;
    }
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double len = res.audio.size() / (2.0 * kRate);
    Out("rendered %.1f s of audio in %.2f s (%.0fx realtime), non-finite samples: %d%s\n", len, secs, len / secs, res.nonFinite,
        o.camera ? (", camera events: " + std::to_string(res.events)).c_str() : "");
    if (!WriteWav16(outPath, res.audio, kRate)) { Out("cannot write wav\n"); return 1; }
    Out("limiter: holding more than 0.5 dB for %.1f%% of the time, %.1f dB mean while it does, %.1f dB deepest\n",
            100.0 * limShare / std::max(limBlocks, 1), limHeld ? limDb / limHeld : 0.0, limDeep);
    Out("wrote %s\n", Narrow(outPath).c_str());
    if (o.stems) {
        std::error_code ec;
        std::filesystem::create_directories(std::filesystem::path(g_stemsDir), ec);
        auto Widen = [](const char* a) { return std::wstring(a, a + strlen(a)); };
        bool ok = true;
        for (int i = 0; i < syn::Stems::kSources; ++i)
            ok = ok && WriteWavFloat(g_stemsDir + L"\\source_" + Widen(syn::Stems::SourceName(i)) + L".wav", res.source[i], kRate, 1);
        for (int i = 0; i < syn::Stems::kReceivers; ++i)
            ok = ok && WriteWavFloat(g_stemsDir + L"\\receiver_" + Widen(syn::Stems::ReceiverName(i)) + L".wav", res.receiver[i], kRate, 2);
        FILE* m = nullptr;
        if (ok && _wfopen_s(&m, (g_stemsDir + L"\\stems.json").c_str(), L"w") == 0 && m) {
            std::string meta = StemsMetadata(p, o, kRate);
            fputs(meta.c_str(), m);
            fclose(m);
        } else ok = false;
        if (!ok) { Out("cannot write the stems\n"); return 1; }
        Out("wrote the stems to %s\n", Narrow(g_stemsDir).c_str());
    }
    return res.nonFinite ? 2 : 0;
}

} // namespace offline
