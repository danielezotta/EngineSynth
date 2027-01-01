// RBR plugin: replaces the engine sound of cars that have a preset, using NGP UDP telemetry.
//
// Layout in the RBR folder:
//   Plugins\EngineSynth.dll
//   Plugins\EngineSynth\EngineSynth.ini      settings (also editable from the in-game Plugins menu and the
//                                            control window, Ctrl+F10)
//   Plugins\EngineSynth\presets\*.ini        car presets, matched by RSF car id
//   Plugins\EngineSynth\EngineSynth.log

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <commctrl.h>
#include <shellapi.h>

#include <algorithm>
#include <array>
#include <climits>
#include <cmath>
#include <atomic>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#define __SUPPORT_PLUGIN__ 1
#include "IPlugin.h"
#include "IRBRGame.h"

#include "../../core/AudioOut.h"
#include "../../core/CarLibrary.h"
#include "../../core/EngineTypes.h"
#include "../../core/ReplayRecorder.h"
#include "NgpTelemetry.h"
#include "../../synth/Engine.h"
#include "LiveParameters.h"
#include "PresetEditor.h"

using namespace es;

// Themed common controls for the control window (the manifest is embedded as resource 2, see UiThread).
#pragma comment(linker, "/manifestdependency:\"type='win32' name='Microsoft.Windows.Common-Controls' version='6.0.0.0' processorArchitecture='x86' publicKeyToken='6595b64144ccf1df' language='*'\"")

static HMODULE g_module = nullptr;
static IPlugin* g_plugin = nullptr;   // the game owns it and deletes it

namespace {

std::wstring ModuleDir()
{
    wchar_t buf[MAX_PATH];
    GetModuleFileNameW(g_module, buf, MAX_PATH);
    std::wstring s(buf);
    return s.substr(0, s.find_last_of(L"\\/"));
}

FILETIME Stamp(const std::wstring& path)
{
    WIN32_FILE_ATTRIBUTE_DATA a = {};
    GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &a);
    return a.ftLastWriteTime;
}

bool InRbr()
{
    static const bool inRbr = [] {
        char exe[MAX_PATH] = {};
        GetModuleFileNameA(nullptr, exe, MAX_PATH);
        _strlwr_s(exe);
        return strstr(exe, "richardburnsrally") != nullptr;
    }();
    return inRbr;
}

// Read-only peek at RBR's own memory. ReadProcessMemory fails cleanly on a bad pointer instead of crashing.
bool SafeRead(uintptr_t addr, void* out, size_t n)
{
    SIZE_T got = 0;
    return addr && ReadProcessMemory(GetCurrentProcess(), reinterpret_cast<LPCVOID>(addr), out, n, &got) && got == n;
}

// Current camera type (layout documented by NGPCarMenu's RBRAPI.h): car info at *0x0165FC68,
// +0x758 -> camera holder, +0x10 -> camera info, +0x00 = type. -1 when not in RBR / not on stage.
int ReadCameraType()
{
    if (!InRbr()) return -1;
    uint32_t car = 0, holder = 0, cam = 0;
    int32_t type = -1;
    if (!SafeRead(0x0165FC68, &car, 4) || !SafeRead(car + 0x758, &holder, 4) ||
        !SafeRead(holder + 0x10, &cam, 4) || !SafeRead(cam, &type, 4))
        return -1;
    return type;
}

// RBR's world is Z-up and right-handed (checked in a replay: steering left turns the car counter-clockwise seen
// from above). Car (car movement at *0x008EF660) and camera (camera info) each keep a 3x3 rotation, rows of three
// floats, then a position: the car's rows are left, backwards, up; the camera's row 1 is its look direction.
// NGPCarMenu's RBRAPI.h calls both 4x4 matrices, which they are not.
struct Axis { int row; float sign; };
constexpr Axis kCarFwd = {1, -1}, kCarLeft = {0, 1}, kCarUp = {2, 1}, kCamLook = {1, 1};
constexpr uint32_t kCarRot = 0x110, kCarPos = 0x140, kCamRot = 0xCC, kCamPos = 0xF0;
constexpr float kCarOriginZ = 0.45f;   // height of the car's position above the ground (about the centre of mass)

// Car and camera in RBR's world, as the synth's camera frame (src\core\Camera.h). The car's pose has its origin moved
// from RBR's (about the centre of mass, kCarOriginZ up) to the synth's vehicle frame (on the road under it): the offset
// is applied here and only here. The car's rows are validated as a rotation (unit, orthogonal, right-handed). The
// camera's look row is the verified one; its up and left rows are not yet (a left-facing and a banked shot in a real
// game are pending, docs/sims/rbr.md, "Not yet verified in the game"), so its orientation is rebuilt from the look axis and world up outside (car up on mounted views), and
// its roll is marked unavailable. False when RBR has no car or camera or the numbers do not look like poses; why says
// what was read or what failed (for the log).
bool ReadCameraPoses(Pose& car, Pose& cam, int& type, float (&cr)[9], char* why, size_t whyN)
{
    if (!InRbr()) return false;
    uint32_t mov = 0, gcar = 0, holder = 0, ci = 0;
    float kr[9], kp[3], cp[3];
    if (!SafeRead(0x008EF660, &mov, 4) || !SafeRead(mov + kCarRot, kr, sizeof(kr)) || !SafeRead(mov + kCarPos, kp, sizeof(kp))) {
        sprintf_s(why, whyN, "car pose unreadable (*0x008EF660 = 0x%X)", mov);
        return false;
    }
    if (!SafeRead(0x0165FC68, &gcar, 4) || !SafeRead(gcar + 0x758, &holder, 4) || !SafeRead(holder + 0x10, &ci, 4) ||
        !SafeRead(ci, &type, sizeof(type)) || !SafeRead(ci + kCamRot, cr, sizeof(cr)) || !SafeRead(ci + kCamPos, cp, sizeof(cp))) {
        sprintf_s(why, whyN, "camera pose unreadable (camera info 0x%X)", ci);
        return false;
    }
    std::string bad;
    if (!PoseFromRows(kr, RowAxis{kCarFwd.row, kCarFwd.sign}, RowAxis{kCarLeft.row, kCarLeft.sign}, RowAxis{kCarUp.row, kCarUp.sign}, car.q, &bad)) {
        sprintf_s(why, whyN, "car rotation rejected (%s): rows (%.2f %.2f %.2f) (%.2f %.2f %.2f) (%.2f %.2f %.2f)", bad.c_str(),
                  kr[0], kr[1], kr[2], kr[3], kr[4], kr[5], kr[6], kr[7], kr[8]);
        return false;
    }
    const Vec3 up = car.q.Up();
    car.p = Vec3(kp[0], kp[1], kp[2]) - up * kCarOriginZ;
    const float* lr = cr + 3 * kCamLook.row;
    const Vec3 look(kCamLook.sign * lr[0], kCamLook.sign * lr[1], kCamLook.sign * lr[2]);
    if (!CameraOrientationFromLook(RoleForCameraType(type), look, up, cam.q)) {
        sprintf_s(why, whyN, "camera look row rejected (%.2f %.2f %.2f)", look.x, look.y, look.z);
        return false;
    }
    cam.p = Vec3(cp[0], cp[1], cp[2]);
    const Vec3 d = cam.p - car.p;
    if (!car.p.Finite() || !cam.p.Finite() || d.Norm() > 1000.0) { sprintf_s(why, whyN, "poses out of range"); return false; }
    const Vec3 local = car.ToLocal(cam.p);
    sprintf_s(why, whyN, "car at (%.1f %.1f %.1f) heading (%.2f %.2f %.2f); camera at (%.1f %.1f %.1f) = (%.1f %.1f %.1f) in the car, looking (%.2f %.2f %.2f)",
              car.p.x, car.p.y, car.p.z, car.q.Forward().x, car.q.Forward().y, car.q.Forward().z, cam.p.x, cam.p.y, cam.p.z,
              local.x, local.y, local.z, look.x, look.y, look.z);
    return true;
}

// RBR's game mode (NGPCarMenu's RBRAPI.h): *0x007EAC48 + 0x728. 1 driving, 2 paused, 8 replay; -1 outside RBR.
constexpr int kModeReplay = kGameModeReplay;
// Replays, by ear: the outdoor field at this share of the Outside reverb setting's level, and the trackside cameras'
// direct sound as if their distance past 5 m were this share as long (EngineInput::listenerNearer).
constexpr float kReplayReverb = 0.5f;
constexpr float kReplayNearer = 0.15f;   // 40 m heard from 10 m, as 0.25 did under the old rule (0.5 there was still too far)

int ReadGameMode()
{
    uint32_t game = 0;
    int32_t mode = -1;
    if (!InRbr() || !SafeRead(0x007EAC48, &game, 4) || !SafeRead(game + 0x728, &mode, 4)) return -1;
    return mode;
}

// Car slot of the running race or replay (game mode ext at *0x00893634, +0x18), -1 when it does not look like one.
int ReadCarSlot()
{
    uint32_t ext = 0;
    int32_t slot = -1;
    if (!SafeRead(0x00893634, &ext, 4) || !SafeRead(ext + 0x18, &slot, 4) || slot < 0 || slot > 7) return -1;
    return slot;
}

// Engine state from RBR's own car info (RBRAPI.h, *0x0165FC68): +0x0C speed km/h, +0x10 rpm, +0x14 water
// temperature, +0x140 race time, +0x170 gear (0 R, 1 N, 2.. = 1st..). The game keeps it updated in replays,
// where NGP sends no telemetry. The pedals (*0x007EAC48 + 0x798 throttle, +0x7A0 handbrake, +0x7A4 clutch) are
// used per channel once that channel has moved during the replay. This reads the raw numbers; the estimation (what is
// recorded, what is inferred from the motion, seeks and pauses on the replay clock) is es::ReplayEstimator, pure code
// checked by CameraTest.
class GameCarReader {
public:
    void reset() { est_.Reset(); }
    void setPreset(const Preset& p)
    {
        Drivetrain d;
        d.ratios = p.simGearRatios; d.finalDrive = p.finalDriveRatio; d.wheelRadius = p.wheelRadius;
        d.idleRpm = p.idleRpm; d.limiterRpm = p.limiterRpm;
        est_.SetDrivetrain(d);
    }
    bool pedals() const { return est_.Last().throttleConf >= 1.0f; }
    const ReplayEstimate& last() const { return est_.Last(); }
    const ReplayRaw& raw() const { return raw_; }

    bool read(int carSlot, TelemetrySnapshot& t, const Vec3* position)
    {
        uint32_t car = 0;
        float v[3] = {};   // speed, rpm, temperature
        ReplayRaw r;
        if (position) {
            r.carPosition = *position;
            r.haveCarPosition = true;
        }
        int32_t gear = 1;
        if (!SafeRead(0x0165FC68, &car, 4) || !SafeRead(car + 0x0C, v, sizeof(v)) || !SafeRead(car + 0x140, &r.simTime, 4) ||
            !SafeRead(car + 0x170, &gear, 4))
            return false;
        r.speedKph = std::fabs(v[0]); r.rpm = v[1]; r.coolantC = v[2]; r.gear = gear;
        if (!(r.rpm >= 0 && r.rpm < 20000) || !(r.speedKph < 600) || gear < 0 || gear > 8 || !std::isfinite(r.simTime)) return false;
        LARGE_INTEGER c, f;
        QueryPerformanceCounter(&c);
        QueryPerformanceFrequency(&f);
        r.wall = (double)c.QuadPart / f.QuadPart;
        uint32_t game = 0;
        float ped[4] = {};   // throttle, brake, handbrake, clutch
        r.pedalsRead = SafeRead(0x007EAC48, &game, 4) && SafeRead(game + 0x798, ped, sizeof(ped)) && ped[0] >= 0 && ped[0] <= 1 &&
                       ped[3] >= 0 && ped[3] <= 1 && ped[2] >= 0 && ped[2] <= 1;
        r.throttle = ped[0]; r.brake = ped[1]; r.handbrake = ped[2]; r.clutch = ped[3];
        r.carSlot = carSlot;
        raw_ = r;
        const ReplayEstimate& e = est_.Update(r);
        t.rpm = e.rpm;
        t.speedKph = e.speedKph;
        t.gear = e.gear;
        t.throttle = e.throttle;
        t.clutch = e.clutch;
        t.handbrake = e.handbrake;
        t.brake = e.brake;
        t.raceTime = std::isfinite(r.simTime) && r.simTime >= 0 ? r.simTime : -1.0f;   // the replay's clock
        t.coolantC = e.coolantC;
        t.fresh = e.fresh || e.paused;   // a paused replay is still the replay: the engine pauses instead of going silent
        return true;
    }

private:
    ReplayEstimator est_;
    ReplayRaw raw_;
};

// 5 internal, 6 backseat -> in-car; 3 bumper, 4 bonnet -> on the car near the engine; chase/replay -> outside.
float InteriorForCamera(int type)
{
    switch (type) {
    case 5: case 6: return 1.0f;
    case 3: case 4: return 0.45f;
    case -1: return 1.0f;
    default: return 0.0f;
    }
}

const char* CameraName(int type)
{
    switch (type) {
    case 1: case 2: case 11: return "chase";
    case 3: return "bumper";
    case 4: return "bonnet";
    case 5: return "cockpit";
    case 6: return "backseat";
    case 7: return "roadside";
    case 9: return "bird's eye";
    case 10: return "spin around";
    case -1: return "unknown";
    default: return "replay/other";
    }
}

std::wstring Widen(const std::string& s)
{
    if (s.empty()) return {};
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), nullptr, 0);
    std::wstring w(n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), &w[0], n);
    return w;
}

// Settings shared by the in-game page and the control window. Every item is one int.
enum Item {
    kEnabled, kVolume, kLoudness, kPerspective, kAntiLag, kPositioning,
    kTrim0, kWidth = kTrim0 + 8, kCabin, kOutside, kHighCut, kBright, kReplayDist, kSurface,
    kReset, kReload, kWindow, kItems
};
constexpr int kTrims = kWidth - kTrim0;
constexpr int kAudioRate = 48000, kAudioBlock = 240;

struct ItemDef {
    const char* name;
    const wchar_t* section;   // nullptr: an action, not stored
    const wchar_t* key;
    int lo, hi, step, def;
};

const ItemDef kDefs[kItems] = {
    {"Enabled", L"Settings", L"Enabled", 0, 1, 1, 1},
    {"Volume", L"Settings", L"Volume", 0, 150, 5, 80},
    {"Loudness", L"Settings", L"Loudness", 0, 120, 5, 95},       // dB SPL of full scale at Volume 100%, 0 = off
    {"Perspective", L"Settings", L"Perspective", 0, 2, 1, 0},   // 0 auto, 1 in-car, 2 outside
    {"Anti-lag", L"Settings", L"AntiLag", 0, 1, 1, 1},
    {"Positioning", L"Settings", L"Positioning", 0, 1, 1, 1},   // outside sound heard from the camera's real place
    {"Exhaust", L"Mix", L"Exhaust", 0, 200, 10, 100},           // levels: % of the preset
    {"Intake", L"Mix", L"Intake", 0, 200, 10, 100},
    {"Turbo", L"Mix", L"Turbo", 0, 200, 10, 100},
    {"Mechanical", L"Mix", L"Mechanical", 0, 200, 10, 100},
    {"Gearbox", L"Mix", L"Gearbox", 0, 200, 10, 100},
    {"Ancillaries", L"Mix", L"Ancillary", 0, 200, 10, 100},
    {"Brakes", L"Mix", L"Brakes", 0, 200, 10, 100},           // grind, squeal, groan, handbrake lever
    {"Road", L"Mix", L"Road", 0, 200, 10, 100},               // the tyres outside, the rolling noise in the cabin
    {"Stereo width", L"Mix", L"StereoWidth", -1, 100, 5, -1},   // x100, -1 = the preset's
    {"Cabin reverb", L"Mix", L"CabinReverb", 0, 200, 10, 100},  // % of the preset's cabinReflections
    {"Outside reverb", L"Mix", L"OutsideReverb", 0, 200, 10, 100},  // % of the preset's outdoor field level
    {"High cut", L"Mix", L"HighCut", 25, 200, 5, 100},          // % of the preset's outsideLowpassHz: lower = darker
    {"Outside brightness", L"Mix", L"OutsideBrightness", 0, 300, 10, 100},   // % of the preset's exhaust highs outside
    {"Replay distance", L"Settings", L"ReplayDistance", 25, 100, 5, 100},   // replays: distance past 5 m heard as this % of the real one
    {"Surface", L"Settings", L"Surface", 0, 1, 1, 1},           // the tyres outside: 0 tarmac, 1 gravel
    {"Reset levels to preset"},
    {"Reload presets"},
    {"Control window (Ctrl+F10)"},
};

// Enabled, perspective, anti-lag and positioning step round instead of stopping at the ends.
bool Cycles(int i) { return i == kEnabled || i == kPerspective || i == kAntiLag || i == kPositioning; }

bool IsCheckbox(int i) { return i == kEnabled || i == kAntiLag || i == kPositioning; }

const char* kPerspNames[] = {"Auto (follows camera)", "Always in-car", "Always outside"};

const char* GearName(int g, char* buf, size_t n)
{
    if (g == 0) return "R";
    if (g == 1) return "N";
    sprintf_s(buf, n, "%d", g - 1);
    return buf;
}

class EngineSynthPlugin : public IPlugin {
public:
    explicit EngineSynthPlugin(IRBRGame* game) : game_(game)
    {
        std::wstring plugins = ModuleDir();
        dir_ = plugins + L"\\EngineSynth";
        ini_ = dir_ + L"\\EngineSynth.ini";
        carsIni_ = plugins.substr(0, plugins.find_last_of(L"\\/")) + L"\\Cars\\Cars.ini";
        log_ = _wfopen(( dir_ + L"\\EngineSynth.log").c_str(), L"w");

        for (int i = 0; i < kItems; ++i) {
            const ItemDef& d = kDefs[i];
            if (d.section) vals_[i] = std::max(d.lo, std::min(d.hi, (int)GetPrivateProfileIntW(d.section, d.key, d.def, ini_.c_str())));
        }
        port_ = GetPrivateProfileIntW(L"Settings", L"UdpPort", 6777, ini_.c_str());
        // Replays: 1 = physical acoustics (true distances, the ordinary outdoor field); 0 (and an INI from before this key)
        // = the earlier replay profile (trackside cameras heard nearer, kReplayNearer, and the field at kReplayReverb).
        replayAcoustics_ = GetPrivateProfileIntW(L"Settings", L"ReplayAcoustics", 0, ini_.c_str()) != 0;
        cameraAgc_ = std::clamp((int)GetPrivateProfileIntW(L"Settings", L"CameraAgc", 100, ini_.c_str()), 0, 100);
        recordReplays_ = GetPrivateProfileIntW(L"Settings", L"RecordReplays", 0, ini_.c_str()) != 0;
        // High fidelity: -1 follows each preset, 0 or 1 override it. Read when RBR starts.
        hifi_ = static_cast<int>(GetPrivateProfileIntW(L"Settings", L"HiFi", -1, ini_.c_str()));

        lib_.setCarsIni(carsIni_);
        ReloadPresets();
        ApplySettings();

        const auto pedalUnits = GetPrivateProfileIntW(L"Settings", L"BrakePedalUnits", 0, ini_.c_str());
        const auto discUnits = GetPrivateProfileIntW(L"Settings", L"BrakeDiscUnits", 0, ini_.c_str());
        telemetryOk_ = telem_.start(port_, static_cast<TelemetryReceiver::BrakeUnits>(pedalUnits <= 2 ? pedalUnits : 0),
                                   static_cast<TelemetryReceiver::DiscUnits>(discUnits <= 2 ? discUnits : 0));
        Log("telemetry on UDP port %d: %s\n", port_, telemetryOk_ ? "listening" : "FAILED (port in use?)");
        // Without a device (or one that is slow to open) the worker keeps trying once a second; the status shows it.
        audioDiagnostics_ = GetPrivateProfileIntW(L"Settings", L"AudioDiagnostics", 0, ini_.c_str()) != 0;
        controlGlide_ = GetPrivateProfileIntW(L"Settings", L"ControlGlide", 1, ini_.c_str()) != 0;
        Log("control glide: %s\n", controlGlide_ ? "on" : "off (rpm and throttle step at the render blocks)");
        audioHealthy_ = audio_.start([this](float* out, int n) { RenderAudio(out, n); }, kAudioRate, kAudioBlock, audioDiagnostics_);
        Log("audio: %s\n", audioHealthy_ ? "ok" : (audio_.error() + " (retrying)").c_str());

        run_ = true;
        worker_ = std::thread([this] { Worker(); });
        if (GetPrivateProfileIntW(L"Window", L"Open", 0, ini_.c_str())) ToggleWindow();
    }

    // RBR deletes its plugins as it closes, on its main thread. Every thread here uses the members, so they end first:
    // a std::thread destroyed while it runs aborts the process.
    ~EngineSynthPlugin() override
    {
        run_ = false;
        if (worker_.joinable()) worker_.join();   // it opens the window, restarts the audio and closes the replay recording
        CloseWindowThread();
        audio_.stop();
        telem_.stop();
        Log("closed\n");
        g_plugin = nullptr;
    }

    const char* GetName() override { return "Engine Synth"; }

    void DrawFrontEndPage() override
    {
        game_->DrawBlackOut(420.0f, 0.0f, 420.0f, 480.0f);
        game_->SetMenuColor(IRBRGame::MENU_HEADING);
        game_->SetFont(IRBRGame::FONT_BIG);
        game_->WriteText(65.0f, 49.0f, "Engine Synth");

        game_->SetMenuColor(IRBRGame::MENU_SELECTION);
        game_->DrawSelection(0.0f, 84.0f + sel_ * 14.0f, 330.0f);
        game_->SetMenuColor(IRBRGame::MENU_TEXT);
        game_->SetFont(IRBRGame::FONT_SMALL);
        game_->WriteText(65.0f, 67.0f, "Ctrl+F10: controls   Ctrl+F11: live developer view");
        char line[1024], value[64];
        for (int i = 0; i < kItems; ++i) {
            if (!kDefs[i].section) strcpy_s(line, kDefs[i].name);
            else sprintf_s(line, "%s%s: %s", i >= kTrim0 && i < kWidth ? "Level " : "", kDefs[i].name, ValueText(i, value, sizeof(value)));
            if (i == kWindow) strcat_s(line, wnd_ && IsWindowVisible(wnd_) ? ": open" : ": closed");
            game_->WriteText(65.0f, 86.0f + i * 14.0f, line);
        }

        float y = 88.0f + kItems * 14.0f;
        StatusLines(line, sizeof(line), false);
        for (char* p = line; p && *p; y += 13) {
            char* nl = strchr(p, '\n');
            if (nl) *nl = 0;
            game_->WriteText(65.0f, y, p);
            p = nl ? nl + 1 : nullptr;
        }
    }

    void DrawResultsUI() override {}

    void HandleFrontEndEvents(char, bool up, bool down, bool left, bool right, bool select) override
    {
        if (up) sel_ = (sel_ + kItems - 1) % kItems;
        if (down) sel_ = (sel_ + 1) % kItems;
        int dir = right ? 1 : (left ? -1 : 0);
        if (sel_ == kReset) { if (select) ResetLevels(); }
        else if (sel_ == kReload) { if (select) reloadRequested_ = true; }
        else if (sel_ == kWindow) { if (select || dir) ToggleWindow(); }
        else if (Cycles(sel_)) {
            if (dir || select) {
                const ItemDef& d = kDefs[sel_];
                int n = d.hi - d.lo + 1;
                Set(sel_, d.lo + (vals_[sel_] - d.lo + (dir < 0 ? n - 1 : 1)) % n);
            }
        } else if (select) {
            Set(sel_, kDefs[sel_].def);
        } else if (dir) {
            int v = vals_[sel_];
            if (sel_ == kWidth && v < 0) v = (int)std::lround(presetWidth_ * 20.0f) * 5;   // start from the preset, on a 0.05 grid
            Set(sel_, std::max(0, v + dir * kDefs[sel_].step));
        }
    }

    void TickFrontEndPage(float) override {}
    void StageStarted(int, const char*, bool) override { recheckCar_ = true; }
    void HandleResults(float, float, float, const char*) override {}
    void CheckPoint(float, int, const char*) override {}

private:
    void Log(const char* fmt, ...)
    {
        if (!log_) return;
        std::lock_guard<std::mutex> g(logLock_);
        va_list ap;
        va_start(ap, fmt);
        vfprintf(log_, fmt, ap);
        va_end(ap);
        fflush(log_);
    }

    // Any thread (game, worker, window).
    void Set(int i, int v)
    {
        const ItemDef& d = kDefs[i];
        v = std::max(d.lo, std::min(d.hi, v));
        if (vals_[i].exchange(v) == v) return;
        if (i == kWidth || i == kCabin || i == kOutside) respaceAt_ = GetTickCount() + 250;   // these rebuild the reverbs: wait for the slider to settle
        ApplySettings();
        saveRequested_ = true;
    }

    void ResetLevels()
    {
        for (int i = kTrim0; i <= kBright; ++i) Set(i, kDefs[i].def);
    }

    const char* ValueText(int i, char* buf, size_t n) const
    {
        int v = vals_[i];
        switch (i) {
        case kEnabled: return v ? "ON" : "OFF (stock sound)";
        case kAntiLag: return v ? "ON" : "OFF";
        case kPositioning: return v ? "follows the camera" : "OFF (fixed chase camera)";
        case kPerspective: return kPerspNames[v];
        case kSurface: return v ? "gravel" : "tarmac";
        case kLoudness:
            if (v <= 0) return "OFF";
            sprintf_s(buf, n, "%d dB at 100%%", v);
            return buf;
        case kWidth:
            if (v < 0) sprintf_s(buf, n, "preset (%.2f)", presetWidth_.load());
            else sprintf_s(buf, n, "%.2f (preset %.2f)", v / 100.0f, presetWidth_.load());
            return buf;
        case kHighCut:
            if (presetCut_ <= 0) sprintf_s(buf, n, "%d%% (preset: off)", v);
            else sprintf_s(buf, n, "%d%% (%.1f kHz)", v, presetCut_.load() * v / 100000.0f);
            return buf;
        case kBright:
            if (!presetBright_) sprintf_s(buf, n, "%d%% (preset: none)", v);
            else sprintf_s(buf, n, "%d%%", v);
            return buf;
        default: sprintf_s(buf, n, "%d%%", v); return buf;
        }
    }

    // Telemetry, car, preset and camera; with engine, a line of live engine state first.
    void StatusLines(char* out, size_t n, bool engine)
    {
        char line[160];
        out[0] = 0;
        if (engine) {
            EngineStatus s = synth_.status();
            char g[8];
            sprintf_s(line, "RPM %.0f   gear %s   throttle %.0f%%   boost %.0f%%   level %.0f%%%s%s\n", s.rpm, GearName(s.gear, g, sizeof(g)),
                      s.throttle * 100, s.boost * 100, s.level * 100, s.als ? "   [ALS]" : "", s.limiter ? "   [LIMITER]" : "");
            strcat_s(out, n, line);
            sprintf_s(line, "Brakes: front wear %.0f%% (worn in at 100%%), front discs %.0f C\n", s.brakeWear * 100, s.brakeDiscC);
            strcat_s(out, n, line);
        }
        TelemetrySnapshot t = telem_.get();
        if (!telemetryOk_) sprintf_s(line, "Telemetry: cannot open UDP port %d\n", port_);
        else if (t.packetsPerSec < 1) sprintf_s(line, "Telemetry: no data on port %d - enable NGP UDP telemetry\n", port_);
        else sprintf_s(line, "Telemetry: %.0f packets/s on port %d\n", t.packetsPerSec, port_);
        if (fromGame_) strcpy_s(line, pedals_ ? "Replay: engine state and pedals from RBR\n" : "Replay: engine state from RBR, throttle estimated\n");
        if (fromGame_ && engine) {
            EngineStatus s2 = synth_.status();
            if (s2.paused) strcpy_s(line, "Replay: paused\n");
        }
        strcat_s(out, n, line);
        {
            std::lock_guard<std::mutex> g(carLock_);
            sprintf_s(line, "Car slot %d, RSF id %d: %s\n", slot_, rsfId_, carName_.c_str());
            strcat_s(out, n, line);
            sprintf_s(line, "Preset: %s %s\n", presetName_.empty() ? "none - stock sound" : presetName_.c_str(), reloadMsg_.c_str());
            strcat_s(out, n, line);
        }
        char pos[48] = "";
        if (listener_ >= 0) sprintf_s(pos, ", %.0f m away", listener_.load());
        char hear[64];
        if (role_) sprintf_s(hear, "heard as %s%s", RoleName((ListenerRole)role_.load()), mounted_ ? " (mount)" : "");
        else sprintf_s(hear, "%.0f%% in-car", currentInterior_ * 100.0f);
        sprintf_s(line, "Camera: %s (%d)%s, %s   Presets: %d   Audio: %s", CameraName(camera_), camera_.load(), pos, hear,
                  (int)presetCount_.load(), audio_.healthy() ? "ok" : "ERROR");
        strcat_s(out, n, line);
    }

    void ReloadPresets()
    {
        lib_.loadPresets(dir_ + L"\\presets");
        presetCount_ = lib_.presets().size();
        Log("loaded %d preset(s)\n%s", (int)presetCount_, lib_.log().c_str());
        for (const PresetEntry& e : lib_.presets()) Log("  %s\n", e.preset.name.c_str());
    }

    void ApplySettings()
    {
        synth_.setVolume(vals_[kVolume] / 100.0f);
        synth_.setLoudness((float)vals_[kLoudness]);
        synth_.setAlsEnabled(vals_[kAntiLag] != 0);
        MixTrim m;
        float* v[kTrims] = {&m.exhaust, &m.intake, &m.turbo, &m.mech, &m.gearbox, &m.ancillary, &m.brakes, &m.road};
        for (int i = 0; i < kTrims; ++i) *v[i] = vals_[kTrim0 + i] / 100.0f;
        m.highCut = vals_[kHighCut] / 100.0f;
        m.bright = vals_[kBright] / 100.0f;
        m.hifi = static_cast<float>(std::clamp(hifi_, -1, 1));
        m.cameraAgc = cameraAgc_ / 100.0f;
        synth_.setMixTrim(m);
        UpdatePerspective();
    }

    // Measure the existing source taps and final stereo mix from the same render.
    // Accumulate roughly 100 ms so the meter doesn't jump with individual pulses.
    void RenderAudio(float* out, int frames)
    {
        if (!metersRequested_) {
            synth_.render(out, frames);
            meterFrames_ = 0;
            return;
        }
        syn::Stems stems;
        constexpr int sourceOrder[] = {syn::Stems::kExhaust, syn::Stems::kIntake, syn::Stems::kTurbo,
                                       syn::Stems::kBlock, syn::Stems::kGearbox, syn::Stems::kAncillary, syn::Stems::kBrakes};
        const bool capture = frames <= kAudioBlock;
        if (capture) {
            // The engine can return early during a seek. Treat an unwritten tap as silence.
            for (auto& channel : meterSamples_) channel.fill(0.0f);
            for (int i = 0; i < kTrims - 1; ++i) stems.source[sourceOrder[i]] = meterSamples_[i].data();
            stems.tyres = meterSamples_.back().data();
        }
        const bool haveSources = capture;
        synth_.render(out, frames, capture ? &stems : nullptr);
        if (!meterFrames_ || haveSources != meterHasSources_) {
            meterFrames_ = 0;
            meterEnergy_.fill(0.0);
            meterHasSources_ = haveSources;
        }
        if (haveSources) {
            for (int i = 0; i < kTrims; ++i)
                for (int j = 0; j < frames; ++j) {
                    const double x = meterSamples_[i][j];
                    meterEnergy_[i] += x * x;
                }
        }
        for (int j = 0; j < 2 * frames; ++j) {
            const double x = out[j];
            meterEnergy_.back() += 0.5 * x * x;
        }
        meterFrames_ += frames;
        if (meterFrames_ < kAudioRate / 10) return;
        if (std::unique_lock<std::mutex> lock(meterLock_, std::try_to_lock); lock.owns_lock()) {
            for (int i = 0; i <= kTrims; ++i) meterPower_[i] = (float)(meterEnergy_[i] / meterFrames_);
            meterSourcesAvailable_ = haveSources;
        }
        meterFrames_ = 0;
    }

    void UpdatePerspective()
    {
        int p = vals_[kPerspective];
        float m = p == 2 ? 0.0f : p == 1 || helmetCamera_ ? 1.0f : InteriorForCamera(camera_);
        currentInterior_ = m;
        synth_.setInteriorMix(m);
    }

    void PutInt(const wchar_t* section, const wchar_t* key, int v)
    {
        wchar_t b[16];
        swprintf_s(b, L"%d", v);
        WritePrivateProfileStringW(section, key, b, ini_.c_str());
    }

    // Worker thread, at most once a second: a dragged slider changes the value many times.
    void SaveSettings()
    {
        for (int i = 0; i < kItems; ++i)
            if (kDefs[i].section) PutInt(kDefs[i].section, kDefs[i].key, vals_[i]);
    }

    // The space overrides on top of the current preset: stereo width, cabin reverb, outdoor field.
    void Respace(Preset& p)
    {
        int w = vals_[kWidth];
        if (w >= 0) p.stereoWidth = w / 100.0f;
        p.cabinReflections *= vals_[kCabin] / 100.0f;
        p.outsideReverbM = vals_[kOutside] > 0 ? p.outsideReverbM * 100.0f / vals_[kOutside] : 0.0f;   // louder field: nearer critical distance
        if (replayRoom_ && !replayAcoustics_) p.outsideReverbM *= 1.0f / kReplayReverb;
    }

    // Worker thread: a space slider moved. Only the listener's fields change; the engine plays on.
    void ApplySpatial()
    {
        Preset p = current_;
        Respace(p);
        if (!synth_.setSpatial(p.stereoWidth, p.cabinReflections, p.outsideReverbM)) ApplyPreset();
    }

    // Worker thread: hands the current preset to the synth with the space overrides.
    bool ApplyPreset(const Preset& base)
    {
        Preset p = base;
        Respace(p);
        if (!synth_.setPreset(p)) {
            Log("%s refused: %s\n", p.name.c_str(), synth_.error().c_str());
            return false;
        }
        presetWidth_ = base.stereoWidth;
        presetCut_ = base.outsideLowpassHz;
        presetBright_ = base.outsideExhaustBrightDb > 0 || base.outsideExhaustRasp > 0;
        gameCar_.setPreset(base);
        Log("%s: playing\n", p.name.c_str());
        return true;
    }

    void ApplyPreset() { ApplyPreset(current_); }

    editor::Reply EditPreset(editor::Request& request)
    {
        if (currentPath_.empty()) return {L"Load a car with an Engine Synth preset to start editing."};
        const bool reading = request.action == editor::Action::Open || request.action == editor::Action::Reload;
        if (!reading && request.saved.path != currentPath_)
            return {L"This draft belongs to another preset. Switch back to that car or reload the active preset."};
        editor::Document disk{currentPath_};
        if (!editor::Read(disk.path, disk.text)) return {L"Could not read the active preset file."};
        if (!disk.text.empty() &&
            !MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, disk.text.data(), (int)disk.text.size(), nullptr, 0))
            return {L"The preset must use UTF-8 text."};
        if (request.action == editor::Action::Open) return {L"Changes preview automatically. Save preset to keep them.", std::move(disk)};
        const bool save = request.action == editor::Action::Save;
        if (save && request.saved.text != disk.text)
            return {L"The preset changed on disk. Reload it before saving this draft."};

        const std::string& text = reading ? disk.text : request.draft;
        Preset candidate;
        std::string message;
        if (text.find_first_not_of(" \t\r\n") == std::string::npos)
            return {L"The preset is empty."};
        const bool parsed = LoadPresetText(text, candidate, message);
        const bool applied = parsed && ApplyPreset(candidate);
        if (!applied) {
            if (parsed && !synth_.error().empty()) message = synth_.error();
            if (message.empty()) message = "the synth rejected this preset";
            Log("preset editor refused %s: %s\n", Narrow(disk.path).c_str(), message.c_str());
            return {L"Cannot apply. " + Widen(message.substr(0, message.find('\n')))};
        }
        bool saved = false;
        if (save) {
            saved = editor::Save(disk, text);
            if (saved) {
                disk.text = text;
                presetStamp_ = Stamp(disk.path);
                // Refresh the library's mapping so the new values also load on the next car change.
                if (lib_.reloadPreset(disk.path, message)) recheckCar_ = true;
            }
        }
        current_ = std::move(candidate);
        previewActive_ = !reading && !saved;
        {
            std::lock_guard<std::mutex> g(carLock_);
            presetName_ = current_.name;
            reloadMsg_ = previewActive_ ? "(live draft)" : "";
        }
        if (!message.empty()) Log("preset editor: %s\n", message.c_str());
        if (save && !saved) return {L"Applied live. Save failed or the file changed on disk."};
        std::wstring status = reading ? L"Restored the saved preset." : saved ? L"Saved and applied to this car." : L"Applied live. Save to keep the draft.";
        if (!message.empty()) status += L" See the log for preset warnings.";
        return {std::move(status), reading || saved ? std::optional<editor::Document>(std::move(disk)) : std::nullopt};
    }

    void HandlePresetEdit()
    {
        std::optional<editor::Request> request;
        {
            std::lock_guard<std::mutex> lock(editorLock_);
            request.swap(editorRequest_);
        }
        if (!request) return;
        auto reply = EditPreset(*request);
        {
            std::lock_guard<std::mutex> lock(editorLock_);
            editorReply_ = std::move(reply);
        }
        if (HWND window = wnd_) PostMessageW(window, WM_PRESET_REPLY, 0, 0);
    }

    // Worker thread: reloads the current car's preset once its file has changed and then stayed the same for
    // one check, so an editor still writing it is not caught half way.
    void CheckPresetFile(FILETIME& seen)
    {
        if (currentPath_.empty()) return;
        FILETIME st = Stamp(currentPath_);
        if (CompareFileTime(&st, &presetStamp_) == 0) return;
        if (CompareFileTime(&st, &seen) != 0) {
            seen = st;
            return;
        }
        presetStamp_ = st;
        std::string err;
        const PresetEntry* e = lib_.reloadPreset(currentPath_, err);
        SYSTEMTIME now;
        GetLocalTime(&now);
        char msg[96];
        if (e) {
            current_ = e->preset;
            previewActive_ = false;
            ApplyPreset();
            sprintf_s(msg, "(reloaded %02d:%02d:%02d%s)", now.wHour, now.wMinute, now.wSecond, err.empty() ? "" : ", warnings in log");
        } else {
            sprintf_s(msg, "(reload FAILED %02d:%02d:%02d, see log)", now.wHour, now.wMinute, now.wSecond);
        }
        Log("preset file changed, %s: %s\n%s", e ? "reloaded" : "reload failed, keeping the old one", Narrow(currentPath_).c_str(), err.c_str());
        std::lock_guard<std::mutex> g(carLock_);
        if (e) presetName_ = e->preset.name;
        reloadMsg_ = msg;
    }

    // Poll on the worker so the shortcuts also work during a stage.
    bool HotkeyPressed(int key, bool& wasDown)
    {
        bool down = (GetAsyncKeyState(VK_CONTROL) & 0x8000) && (GetAsyncKeyState(key) & 0x8000);
        bool edge = down && !wasDown;
        wasDown = down;
        if (!edge) return false;
        DWORD pid = 0;
        GetWindowThreadProcessId(GetForegroundWindow(), &pid);
        return pid == GetCurrentProcessId();
    }

    // Feeds telemetry into the synth (~200 Hz) and resolves which preset the current car uses.
    void Worker()
    {
        FILETIME carsStamp = {}, presetSeen = {};
        FILE* inputTrace = nullptr;
        if (GetPrivateProfileIntW(L"Settings", L"InputDiagnostics", 0, ini_.c_str())) {
            inputTrace = _wfopen((dir_ + L"\\input_diagnostics.csv").c_str(), L"w");
            if (inputTrace) std::fputs("wall_s,poll,mode,source,sim_s,udp_count,udp_step,fresh,rpm,throttle,gear,speed,pose_valid,car_x,car_y,car_z,camera_type,cut,seek,paused\n", inputTrace);
            else Log("cannot open input_diagnostics.csv\n");
        }
        double lastFlush = 0;
        bool controlsDown = false, developerDown = false;
        int tick = 0;
        while (run_) {
            Sleep(5);
            if (HotkeyPressed(VK_F10, controlsDown)) ToggleWindow();
            if (HotkeyPressed(VK_F11, developerDown)) ShowDeveloper();
            if (++tick % 10 == 0) {
                int mode = ReadGameMode();
                if (mode != gameMode_) {
                    if (mode == kModeReplay || gameMode_ == kModeReplay) Log("game mode %d%s\n", mode, mode == kModeReplay ? " (replay)" : "");
                    if (mode == kModeReplay) gameCar_.reset(), pedalsLogged_ = false;
                    gameMode_ = mode;
                }
                // Replays get their own outdoor field (kReplayReverb). Pause (mode 2) keeps whichever it was in.
                bool replayRoom = mode == kModeReplay || (replayRoom_ && mode == 2);
                if (replayRoom != replayRoom_) {
                    replayRoom_ = replayRoom;
                    if (!currentPath_.empty()) ApplySpatial();
                }
                int cam = ReadCameraType();
                if (cam != camera_) {
                    camera_ = cam;
                    Log("camera type %d (%s)\n", cam, CameraName(cam));
                }
                UpdatePerspective();
            }
            if (tick % 100 == 0) {
                if (audioDiagnostics_) {
                    AudioOut::Timing timing;
                    if (audio_.takeTiming(timing)) {
                        auto& ms = timing.renderMs;
                        std::sort(ms.begin(), ms.end());
                        Log("audio timing wall_s=%.6f game_mode=%d blocks=1024 deadline_ms=5 p99_ms=%.3f p99.9_ms=%.3f max_ms=%.3f device_glitches=%u\n",
                            timing.endWallS, (int)gameMode_, ms[1013], ms[1022], ms.back(), timing.deviceGlitches);
                    }
                }
                if (audio_.healthy() != audioHealthy_) {   // the device was lost or came back
                    audioHealthy_ = !audioHealthy_;
                    Log("audio: %s\n", audio_.status().c_str());
                }
                CheckPresetFile(presetSeen);
                if (saveRequested_.exchange(false)) SaveSettings();
            }
            if (reloadRequested_.exchange(false)) {
                ReloadPresets();
                recheckCar_ = true;
            }
            DWORD at = respaceAt_;
            if (at && (int)(GetTickCount() - at) >= 0 && respaceAt_.compare_exchange_strong(at, 0) && !currentPath_.empty())
                ApplySpatial();
            TelemetrySnapshot t = telem_.get();
            const auto udp = t;
            const auto udpCount = t.packetCount;
            const auto udpStep = t.totalSteps;
            LARGE_INTEGER qc, qf;
            QueryPerformanceCounter(&qc);
            QueryPerformanceFrequency(&qf);
            const double now = (double)qc.QuadPart / qf.QuadPart;
            Pose carW, camW, camUse;
            int poseType = camera_;
            float cameraRows[9] = {};
            char why[400] = "positioning off";
            const bool posed = ReadCameraPoses(carW, camW, poseType, cameraRows, why, sizeof(why));

            // Replays: NGP does not simulate, so its telemetry stops. In confirmed replay mode the replay's own car state
            // is used at once (a last live NGP packet can still look fresh and must not supply the previous drive's rpm or
            // pedals), and the car RBR loaded (a replay started from the menu may be of another car than the last drive).
            // A replay paused from the game's own pause menu (mode 2) stays the replay: its clock stands still, so the
            // estimator reports a pause and the engine freezes, instead of a seek on resume.
            bool fromGame = false;
            if (ReplayInputWanted(gameMode_, fromGame_)) {
                TelemetrySnapshot g;   // replay has no live brake-disc temperatures
                g.carIndex = t.carIndex;
                const int slot = ReadCarSlot();
                if (gameCar_.read(slot, g, posed ? &carW.p : nullptr)) {
                    fromGame = true;
                    t = g;
                    if (slot >= 0) t.carIndex = slot;
                }
            }
            if (fromGame && gameCar_.pedals() && !pedalsLogged_) {
                pedalsLogged_ = true;
                Log("replay pedals move: using the recorded throttle (clutch and handbrake once each moves)\n");
            }
            pedals_ = fromGame && gameCar_.pedals();
            if (fromGame != fromGame_) {
                fromGame_ = fromGame;
                brakeLogged_ = false;
                ++seekGen_;   // live <-> replay: a discontinuity, the engine starts from the new state
                Log("engine input: %s\n", fromGame ? "RBR replay (game memory)" : "NGP telemetry");
            }
            if (fromGame) {
                const ReplayEstimate& e = gameCar_.last();
                if (e.seekId != lastReplaySeek_) {
                    lastReplaySeek_ = e.seekId;
                    ++seekGen_;
                    Log("replay discontinuity: %s (seek %u)\n", e.discontinuity, seekGen_);
                }
                char line[160];
                sprintf_s(line, "replay input: throttle %s (confidence %.1f), clutch %s, handbrake %s%s\n", e.branch, e.throttleConf,
                          e.clutchConf >= 1 ? "recorded" : "unknown", e.handbrakeConf >= 1 ? "recorded" : "unknown", e.paused ? ", paused" : "");
                if (lastReplayLog_ != line) { lastReplayLog_ = line; Log("%s", line); }
            }

            FILETIME st = Stamp(carsIni_);
            if (t.carIndex != slot_ || recheckCar_ || CompareFileTime(&st, &carsStamp) != 0) {
                carsStamp = st;
                recheckCar_ = false;
                int rsfId = -1;
                std::string carName;
                const PresetEntry* e = lib_.findForSlot(t.carIndex, &rsfId, &carName);
                if (e) {
                    if (!previewActive_ || currentPath_ != e->path) {
                        previewActive_ = false;
                        current_ = e->preset;
                        currentPath_ = e->path;
                        presetStamp_ = presetSeen = Stamp(e->path);
                        ApplyPreset();
                    }
                } else {
                    previewActive_ = false;
                    currentPath_.clear();
                }
                std::lock_guard<std::mutex> g(carLock_);
                slot_ = t.carIndex;
                rsfId_ = rsfId;
                carName_ = carName;
                presetName_ = e ? current_.name : "";
                reloadMsg_ = previewActive_ ? "(live draft)" : "";
                hasPreset_ = e != nullptr;
                Log("car slot %d -> RSF id %d (%s) -> preset: %s\n", slot_, rsfId_, carName_.c_str(), e ? presetName_.c_str() : "none");
            }

            HandlePresetEdit();
            EngineInput in;
            in.rpm = t.rpm;
            in.throttle = t.throttle;
            in.clutch = t.clutch;
            in.gear = t.gear;
            in.speedKph = t.speedKph;
            in.handbrake = t.handbrake;
            in.brake = t.brake;
            in.discC[0] = t.discC[0]; in.discC[1] = t.discC[1];
            in.raceTime = t.raceTime;
            in.surface = vals_[kSurface] ? 1 : 0;
            in.coolantC = t.coolantC;
            if (!brakeLogged_ && t.fresh && t.brake > 0.2f && t.speedKph > 20.0f) {
                brakeLogged_ = true;
                char disc[48] = "modelled";
                if (t.discC[0] > -100) sprintf_s(disc, "%.0f / %.0f C from telemetry", t.discC[0], t.discC[1]);
                Log("brakes: pedal %.2f at %.0f km/h (%s), discs %s, Brakes level %d%%\n", t.brake, t.speedKph,
                    fromGame ? "replay" : "NGP telemetry", disc, vals_[kTrim0 + 6].load());
            }
            in.active = vals_[kEnabled] && hasPreset_ && t.fresh;
            in.source = fromGame ? 1 : 0;
            in.seekId = seekGen_;
            // The reading's time on the camera frames' clock: the engine glides rpm and throttle in over the poll cadence
            // instead of stepping at its render blocks. ControlGlide=0 in [Settings] gives the old stepping (A/B, rollback).
            // In a replay the reading is stamped by the replay's clock: its frames come slower than the reads (ReplayFrameClock).
            double stamp = now;
            if (!fromGame || !controlGlide_) frameClock_.Reset();
            else {
                if (in.seekId != stampSeek_) { stampSeek_ = in.seekId; frameClock_.Reset(); }
                stamp = frameClock_.Stamp(now, gameCar_.raw().simTime);
            }
            in.captureTime = controlGlide_ ? stamp : -1.0;
            if (fromGame) {
                const ReplayEstimate& e = gameCar_.last();
                in.paused = e.paused;
                in.throttleConf = e.throttleConf; in.clutchConf = e.clutchConf; in.handbrakeConf = e.handbrakeConf;
                in.brakeConf = e.brakeConf;
            }
            // The camera as a world-space frame: role from the camera type and, for RSF's replay helmet camera, its pose.
            // The car's and the camera's poses, a cut generation (a camera type/role change or a jump of the camera's path; one
            // missing read holds the last pose up to 100 ms). Perspective: Always in-car = the driver; Always outside = the
            // live pose of an exterior or car-mounted view, the preset's chase mount when the game view is inside.
            // Positioning off: the preset's mounts.
            if (posed && camera_ != poseType) {
                camera_ = poseType;
                UpdatePerspective();
            }
            const int type = camera_;
            ListenerRole role = replayCameraRole_.Update(now, type, replayRoom_, carW, posed ? &camW : nullptr);
            const bool helmet = type == 1 && role == ListenerRole::Driver;
            if (helmetCamera_.exchange(helmet) != helmet) UpdatePerspective();
            if (posed && helmet)
                CameraOrientationFromLook(role, camW.q.Forward(), carW.q.Up(), camW.q);
            if (posed) lastCar_ = carW;
            const bool have = cuts_.Update(now, type, posed, camW, camUse, role);
            bool mount = !vals_[kPositioning];
            const int persp = vals_[kPerspective];
            if (persp == 1) { mount = mount || role != ListenerRole::Driver; role = ListenerRole::Driver; }
            else if (persp == 2 && (IsCabinRole(role) || role == ListenerRole::Unknown)) { role = ListenerRole::Exterior; mount = true; }
            const bool placed = have && role != ListenerRole::Unknown;
            if (placed) {
                CameraFrame& f = in.camera;
                f.valid = true;
                f.audioTime = -1;   // the engine bridges the capture clock to its audio clock
                f.captureTime = stamp;
                f.role = role;
                f.car = lastCar_;
                f.mic = camUse;
                f.micFromMount = mount;
                f.rollValid = false;
                f.groundValid = posed;
                f.groundZ = lastCar_.p.z;
                f.cutId = cuts_.Generation();
                // A cut jumps the listener instead of gliding.
                in.listenerJump = f.cutId != lastCut_;
                lastCut_ = f.cutId;
                // Replays: the direct sound past 5 m as if nearer, by the Replay distance slider (ReplayAcoustics = 0: as before).
                in.listenerNearer = ReplayNearer();
                const Vec3 rel = lastCar_.ToLocal(camUse.p);
                listener_ = mount ? -1.0f : (float)rel.Norm();
            } else {
                listener_ = -1;
            }
            role_ = placed ? (int)role : 0;
            mounted_ = placed && mount;
            // Log: on a camera, role or placing change, then once a second for a few seconds.
            char roleLine[96];
            sprintf_s(roleLine, "%s%s%s", placed ? RoleName(role) : "not placed", placed && mount ? " (preset mount)" : "",
                      placed && !posed ? " (held)" : "");
            if (camera_ != lisLogCamera_ || placed != lisLogPlaced_ || lastRoleLog_ != roleLine) {
                lisLogCamera_ = camera_;
                lisLogPlaced_ = placed;
                lastRoleLog_ = roleLine;
                lisLogLeft_ = 6;
                lisLogTick_ = tick;
                Log("camera %d: %s, cut %u (%s)\n", camera_.load(), roleLine, cuts_.Generation(), cuts_.LastReason());
            }
            if (lisLogLeft_ > 0 && tick >= lisLogTick_) {
                --lisLogLeft_;
                lisLogTick_ = tick + 200;
                Log("listener (camera %d, %s): %s\n", camera_.load(), roleLine, why);
            }
            RecordReplay(fromGame, now, in, placed, role, mount, camUse, posed ? cameraRows : nullptr);
            synth_.setInput(in);
            if (tick % 10 == 0 && liveRequested_) {
                std::unique_lock<std::mutex> lock(liveLock_, std::try_to_lock);
                if (lock.owns_lock())
                    liveInput_ = {in, udp, gameMode_, camera_.load(), t.carIndex, hasPreset_ ? current_.cylinders() : 0, t.fresh};
            }
            if (inputTrace) {
                std::fprintf(inputTrace, "%.8f,%d,%d,%s,%.5f,%llu,%u,%d,%.3f,%.5f,%d,%.3f,%d,%.4f,%.4f,%.4f,%d,%u,%u,%d\n",
                             now, tick, (int)gameMode_, fromGame ? "replay" : "udp", fromGame ? gameCar_.raw().simTime : t.raceTime,
                             (unsigned long long)udpCount, udpStep, t.fresh, t.rpm, t.throttle, t.gear, t.speedKph,
                             posed, carW.p.x, carW.p.y, carW.p.z, (int)camera_, cuts_.Generation(), in.seekId, in.paused);
                if (now - lastFlush >= 1) { std::fflush(inputTrace); lastFlush = now; }
            }
        }
        if (inputTrace) std::fclose(inputTrace);
        recorder_.Stop();
        if (saveRequested_.exchange(false)) SaveSettings();   // a change in the last poll
    }

    // The share of a path past 5 m that outside trackside/roadside cameras hear.
    float ReplayNearer() const
    {
        if (!replayRoom_ && camera_ != 7 && camera_ != 9 && camera_ != 10) return 1.0f;
        const float distance = replayAcoustics_ ? vals_[kReplayDist] / 100.0f : kReplayNearer;
        return std::max(0.1f, distance * current_.replayDistanceScale);
    }

    // The header of a recording: which preset and settings played it, and the tester arguments that render it the same.
    std::string RecordingHeader()
    {
        Preset p = current_;
        Respace(p);
        const std::string file = Narrow(currentPath_.substr(currentPath_.find_last_of(L"\\/") + 1));
        char line[1024];
        sprintf_s(line,
                  "# RBR replay recorded by EngineSynth. Preset: %s (%s)\n"
                  "# Plugin settings when it started: Perspective=%d AntiLag=%d Positioning=%d ReplayAcoustics=%d CameraAgc=%d\n"
                  "# Tester arguments for the sound as heard: --volume %g --loudness %d --nearer %g "
                  "--mix exhaust=%g,intake=%g,turbo=%g,mech=%g,gearbox=%g,ancillary=%g,brakes=%g,road=%g,highcut=%g,bright=%g,agc=%g "
                  "--surface %s --set outsideReverbM=%g --set cabinReflections=%g --set stereoWidth=%g\n",
                  p.name.c_str(), file.c_str(), vals_[kPerspective].load(), vals_[kAntiLag].load(), vals_[kPositioning].load(),
                  replayAcoustics_ ? 1 : 0, cameraAgc_,
                  vals_[kVolume] / 100.0, vals_[kLoudness].load(), ReplayNearer(), vals_[kTrim0] / 100.0, vals_[kTrim0 + 1] / 100.0, vals_[kTrim0 + 2] / 100.0,
                  vals_[kTrim0 + 3] / 100.0, vals_[kTrim0 + 4] / 100.0, vals_[kTrim0 + 5] / 100.0, vals_[kTrim0 + 6] / 100.0, vals_[kTrim0 + 7] / 100.0,
                  vals_[kHighCut] / 100.0, vals_[kBright] / 100.0, cameraAgc_ / 100.0,
                  vals_[kSurface] ? "gravel" : "tarmac", p.outsideReverbM,
                  p.cabinReflections, p.stereoWidth);
        return line;
    }

    // RecordReplays=1: each replay, from its first poll with a preset until it is left, to replays\replay_<date>_<time>_*.csv.
    void RecordReplay(bool fromGame, double now, const EngineInput& in, bool placed, ListenerRole role, bool mount, const Pose& mic, const float* cameraRows)
    {
        if (!recordReplays_) return;
        if (!fromGame || !hasPreset_) {
            if (recorder_.Active()) {
                recorder_.Stop();
                Log("replay recording closed: %.1f s, %d rows (%d with a camera)\n", recorder_.Duration(), recorder_.Rows(), recorder_.CameraRows());
            }
            recordFailed_ = false;
            return;
        }
        if (!recorder_.Active()) {
            if (recordFailed_) return;
            const std::wstring folder = dir_ + L"\\replays";
            CreateDirectoryW(folder.c_str(), nullptr);
            SYSTEMTIME st;
            GetLocalTime(&st);
            wchar_t name[64];
            swprintf_s(name, L"\\replay_%04d%02d%02d_%02d%02d%02d", st.wYear, st.wMonth, st.wDay, st.wHour, st.wMinute, st.wSecond);
            const std::wstring base = folder + name;
            recordFailed_ = !recorder_.Start(base, RecordingHeader());
            Log(recordFailed_ ? "replay recording: cannot write %s\n" : "replay recording to %s_trace.csv / _camera.csv\n", Narrow(base).c_str());
            if (recordFailed_) return;
        }
        const ReplayEstimate& e = gameCar_.last();
        const ReplayRaw& raw = gameCar_.raw();
        ReplayRecordFrame f;
        f.wall = now;
        f.simTime = raw.simTime;
        f.rpm = in.rpm; f.throttle = in.throttle; f.speedKph = in.speedKph; f.clutch = in.clutch;
        f.handbrake = in.handbrake; f.coolantC = in.coolantC; f.gear = in.gear; f.brake = in.brake;
        f.interior = currentInterior_;
        f.seek = in.seekId;
        f.placed = placed;
        f.micFromMount = mount;
        f.role = role;
        f.car = lastCar_;
        f.mic = mic;
        f.cut = cuts_.Generation();
        f.cameraType = camera_;
        f.rawCameraRows = cameraRows;
        f.rollValid = in.camera.rollValid;
        f.paused = e.paused;
        f.branch = e.branch;
        f.throttleConf = e.throttleConf; f.clutchConf = e.clutchConf; f.handbrakeConf = e.handbrakeConf;
        f.rawRpm = raw.rpm; f.rawKph = raw.speedKph; f.rawThrottle = raw.throttle; f.rawBrake = raw.brake;
        f.rawHandbrake = raw.handbrake; f.rawClutch = raw.clutch; f.carSlot = raw.carSlot;
        recorder_.Add(f);
    }

    // ---- Control window: a normal desktop window on its own thread, so the settings can be changed while
    // driving. Works with RBR windowed or borderless; in exclusive fullscreen, clicking it minimises the game.

    enum Page { kDriving, kMixing, kAcoustics, kDeveloper, kPresetEditor, kPages };
    enum { kIdItem = 100, kIdReset = 200, kIdResetLevels = 300, kIdReload, kIdFolder, kIdOnTop,
           kIdParameterGroup, kIdPage = 320, kIdMeterShare = 340,
           kIdEditPreset = 360, kIdEditorSection, kIdEditorSearch, kIdEditorScroll, kIdEditorPreview, kIdEditorSave,
           kIdEditorReload, kIdEditorStatus, kIdEditorSlider = 400, kIdEditorValue = 430, kIdEditorToggle = 460, kTimer = 1 };
    static constexpr UINT WM_TOGGLE = WM_APP + 1;
    static constexpr UINT WM_DEVELOPER = WM_APP + 2;
    static constexpr UINT WM_PRESET_REPLY = WM_APP + 3;

    void ToggleWindow() { RequestWindow(false); }
    void ShowDeveloper() { RequestWindow(true); }

    // Any thread. Both shortcuts preserve the foreground window.
    void RequestWindow(bool developer)
    {
        std::lock_guard<std::mutex> lock(windowRequestLock_);
        if (HWND w = wnd_) {
            PostMessageW(w, developer ? WM_DEVELOPER : WM_TOGGLE, 0, 0);
        } else {
            openDeveloper_ |= developer;
            if (!uiStarted_) {
                uiStarted_ = true;
                if (ui_.joinable()) ui_.join();   // the last one gave up creating the window
                ui_ = std::thread([this] { UiThread(); });
            }
        }
    }

    // The game's thread, with the worker ended. A message box or an open menu takes the quit message for itself, so it is
    // sent until the thread ends; messages the window sends to the game's windows meanwhile are answered.
    void CloseWindowThread()
    {
        if (!ui_.joinable()) return;
        HANDLE thread = ui_.native_handle();
        const DWORD id = GetThreadId(thread);
        const ULONGLONG giveUp = GetTickCount64() + 3000;
        for (;;) {
            PostThreadMessageW(id, WM_QUIT, 0, 0);
            const DWORD w = MsgWaitForMultipleObjects(1, &thread, FALSE, 50, QS_SENDMESSAGE);
            if (w == WAIT_OBJECT_0) { ui_.join(); return; }
            MSG m;
            PeekMessageW(&m, nullptr, 0, 0, PM_NOREMOVE | (QS_SENDMESSAGE << 16));
            if (GetTickCount64() > giveUp) break;
        }
        Log("control window: still open after 3 s\n");
        ui_.detach();
    }

    void UiThread()
    {
        // Common controls 6 (themed sliders and buttons) through the manifest linked into the DLL: RBR's
        // own exe does not ask for them.
        ACTCTXW ac = {sizeof(ac)};
        ac.dwFlags = ACTCTX_FLAG_HMODULE_VALID | ACTCTX_FLAG_RESOURCE_NAME_VALID;
        ac.hModule = g_module;
        ac.lpResourceName = MAKEINTRESOURCEW(2);
        HANDLE ctx = CreateActCtxW(&ac);
        ULONG_PTR cookie = 0;
        if (ctx != INVALID_HANDLE_VALUE) ActivateActCtx(ctx, &cookie);
        INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_BAR_CLASSES | ICC_STANDARD_CLASSES | ICC_LISTVIEW_CLASSES | ICC_PROGRESS_CLASS};
        InitCommonControlsEx(&icc);

        WNDCLASSW wc = {};
        wc.lpfnWndProc = WndProcThunk;
        wc.hInstance = g_module;
        wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
        HIGHCONTRASTW contrast = {sizeof(contrast)};
        const bool highContrast = SystemParametersInfoW(SPI_GETHIGHCONTRAST, sizeof(contrast), &contrast, 0) &&
                                  (contrast.dwFlags & HCF_HIGHCONTRASTON);
        wc.hbrBackground = windowBrush_ = highContrast ? GetSysColorBrush(COLOR_WINDOW) : CreateSolidBrush(RGB(245, 247, 250));
        wc.lpszClassName = L"EngineSynthControl";
        wc.hIcon = LoadIcon(nullptr, IDI_APPLICATION);
        RegisterClassW(&wc);

        const DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
        RECT r = {0, 0, kWinW, kWinH};
        AdjustWindowRect(&r, style, FALSE);
        int x = GetPrivateProfileIntW(L"Window", L"X", 80, ini_.c_str());
        int y = GetPrivateProfileIntW(L"Window", L"Y", 80, ini_.c_str());
        int height = r.bottom - r.top, width = r.right - r.left;
        MONITORINFO monitor = {sizeof(monitor)};
        if (GetMonitorInfoW(MonitorFromPoint({x, y}, MONITOR_DEFAULTTONEAREST), &monitor)) {
            const RECT& work = monitor.rcWork;
            const int workHeight = work.bottom - work.top;
            height = std::min(height, std::max(workHeight, height - (kWinH - kMinClientHeight)));
            x = std::clamp(x, (int)work.left, std::max((int)work.left, (int)work.right - width));
            y = std::clamp(y, (int)work.top, std::max((int)work.top, (int)work.bottom - height));
        }
        bool onTop = GetPrivateProfileIntW(L"Window", L"OnTop", 0, ini_.c_str()) != 0;
        HWND h = CreateWindowExW(onTop ? WS_EX_TOPMOST : 0, wc.lpszClassName, L"Engine Synth", style, x, y,
                                 width, height, nullptr, nullptr, g_module, this);
        if (!h) {
            Log("control window: CreateWindow failed (%lu)\n", GetLastError());
            std::lock_guard<std::mutex> lock(windowRequestLock_);
            uiStarted_ = false;
            return;
        }
        if (HMODULE dwm = LoadLibraryW(L"dwmapi.dll")) {
            using SetAttribute = HRESULT (WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
            auto set = reinterpret_cast<SetAttribute>(GetProcAddress(dwm, "DwmSetWindowAttribute"));
            if (set) {
                const DWORD rounded = 2;  // DWMWCP_ROUND (Windows 11; older versions ignore the attribute)
                set(h, 33, &rounded, sizeof(rounded));  // DWMWA_WINDOW_CORNER_PREFERENCE
            }
            FreeLibrary(dwm);
        }
        SendMessageW(onTopBox_, BM_SETCHECK, onTop ? BST_CHECKED : BST_UNCHECKED, 0);
        {
            std::lock_guard<std::mutex> lock(windowRequestLock_);
            if (openDeveloper_) SelectPage(kDeveloper);
            openDeveloper_ = false;
            wnd_ = h;
        }
        SetWindowVisible(h, true);
        Log("control window opened\n");

        MSG m;
        while (GetMessageW(&m, nullptr, 0, 0)) {
            if (!IsDialogMessageW(h, &m)) {
                TranslateMessage(&m);
                DispatchMessageW(&m);
            }
        }
        {
            std::lock_guard<std::mutex> lock(windowRequestLock_);
            wnd_ = nullptr;
        }
        DestroyWindow(h);
    }

    static LRESULT CALLBACK WndProcThunk(HWND h, UINT msg, WPARAM wp, LPARAM lp)
    {
        if (msg == WM_NCCREATE)
            SetWindowLongPtrW(h, GWLP_USERDATA, (LONG_PTR)reinterpret_cast<CREATESTRUCTW*>(lp)->lpCreateParams);
        auto* self = reinterpret_cast<EngineSynthPlugin*>(GetWindowLongPtrW(h, GWLP_USERDATA));
        return self ? self->WndProc(h, msg, wp, lp) : DefWindowProcW(h, msg, wp, lp);
    }

    static constexpr int kWinW = 620, kWinH = 710, kMinClientHeight = 575;

    void SetLiveSampling(bool visible)
    {
        liveRequested_ = visible && page_ == kDeveloper;
        metersRequested_ = visible && page_ == kMixing;
    }

    void SelectPage(Page page)
    {
        page_ = page;
        for (int i = 0; i < kPages; ++i) {
            if (pageButtons_[i])
                SendMessageW(pageButtons_[i], BM_SETCHECK, i == page || (page == kPresetEditor && i == kMixing) ? BST_CHECKED : BST_UNCHECKED, 0);
            for (HWND control : pages_[i]) ShowWindow(control, i == page ? SW_SHOWNA : SW_HIDE);
        }
        if (page == kDeveloper) RefreshParameters();
        if (page == kPresetEditor) ShowParameterRows();
    }

    static std::wstring ControlText(HWND control)
    {
        std::wstring result(GetWindowTextLengthW(control) + 1, L'\0');
        result.resize(GetWindowTextW(control, result.data(), (int)result.size()));
        return result;
    }

    void SetEditorBusy(bool busy)
    {
        editorBusy_ = busy;
        const bool editable = !busy && !editorSaved_.path.empty();
        EnableWindow(editorPreview_, editable);
        EnableWindow(editorSave_, editable);
        EnableWindow(editorReload_, !busy);
        for (const auto& controls : editorControls_) {
            EnableWindow(controls.slider, editable || editorOperation_ == editor::Action::Preview);
            EnableWindow(controls.toggle, editable || editorOperation_ == editor::Action::Preview);
            SendMessageW(controls.value, EM_SETREADONLY, !editable && editorOperation_ != editor::Action::Preview, 0);
        }
    }

    void QueuePresetEdit(editor::Action action)
    {
        if (editorBusy_) return;
        editor::Request request{action};
        if (action == editor::Action::Preview || action == editor::Action::Save) {
            if (editorSaved_.path.empty()) return;
            request.saved = editorSaved_;
            request.draft = editor::Draft(editorSaved_.text, editorParameters_);
        }
        editorPreviewAt_ = 0;
        editorOperation_ = action;
        SetEditorBusy(true);
        SetWindowTextW(editorStatus_, L"Working on preset...");
        std::lock_guard<std::mutex> lock(editorLock_);
        editorRequest_ = std::move(request);
    }

    void ReceivePresetReply()
    {
        std::optional<editor::Reply> reply;
        {
            std::lock_guard<std::mutex> lock(editorLock_);
            reply.swap(editorReply_);
        }
        if (!reply) return;
        if (reply->saved) {
            const bool sameFile = reply->saved->path == editorSaved_.path;
            const auto group = ControlText(editorSection_);
            editorSaved_ = std::move(*reply->saved);
            const auto filename = std::filesystem::path(editorSaved_.path).filename().wstring();
            SetWindowTextW(editorFile_, filename.c_str());
            editorParameters_ = editor::Parameters(editorSaved_.text);
            editorDirty_ = false;
            SendMessageW(editorSection_, CB_RESETCONTENT, 0, 0);
            SendMessageW(editorSection_, CB_ADDSTRING, 0, (LPARAM)L"All sections");
            for (const auto& parameter : editorParameters_) {
                const auto section = Widen(parameter.section);
                if (SendMessageW(editorSection_, CB_FINDSTRINGEXACT, -1, (LPARAM)section.c_str()) == CB_ERR)
                    SendMessageW(editorSection_, CB_ADDSTRING, 0, (LPARAM)section.c_str());
            }
            const auto selected = sameFile ? SendMessageW(editorSection_, CB_FINDSTRINGEXACT, -1, (LPARAM)group.c_str()) : CB_ERR;
            SendMessageW(editorSection_, CB_SETCURSEL, selected == CB_ERR ? 0 : selected, 0);
            if (!sameFile) editorOffset_ = 0;
            FilterParameters();
        }
        SetWindowTextW(editorStatus_, reply->message.c_str());
        SetEditorBusy(false);
    }

    void FilterParameters()
    {
        editorMatches_.clear();
        const auto search = editor::Lower(Narrow(ControlText(editorSearch_)));
        const bool all = SendMessageW(editorSection_, CB_GETCURSEL, 0, 0) <= 0;
        const auto section = Narrow(ControlText(editorSection_));
        for (size_t i = 0; i < editorParameters_.size(); ++i) {
            const auto& parameter = editorParameters_[i];
            if ((all || parameter.section == section) &&
                editor::Lower(parameter.key + " " + parameter.section).find(search) != std::string::npos)
                editorMatches_.push_back(i);
        }
        ScrollParameters(editorOffset_);
    }

    void ScrollParameters(int offset)
    {
        const int pageSize = (int)editorControls_.size();
        editorOffset_ = std::clamp(offset, 0, std::max(0, (int)editorMatches_.size() - pageSize));
        SCROLLINFO info{sizeof(info), SIF_RANGE | SIF_PAGE | SIF_POS | SIF_DISABLENOSCROLL};
        info.nMax = std::max(0, (int)editorMatches_.size() - 1);
        info.nPage = pageSize;
        info.nPos = editorOffset_;
        SetScrollInfo(editorScroll_, SB_CTL, &info, TRUE);
        ShowParameterRows();
    }

    void ShowParameterRows()
    {
        if (page_ != kPresetEditor) return;
        editorRebinding_ = true;
        for (size_t i = 0; i < editorControls_.size(); ++i) {
            const auto& controls = editorControls_[i];
            const size_t match = editorOffset_ + i;
            const bool visible = match < editorMatches_.size();
            ShowWindow(controls.label, visible ? SW_SHOWNA : SW_HIDE);
            ShowWindow(controls.value, visible ? SW_SHOWNA : SW_HIDE);
            bool slider = false, toggle = false;
            if (visible) {
                auto& row = editorParameters_[editorMatches_[match]];
                SetWindowTextW(controls.label, Widen(row.key).c_str());
                SetWindowTextW(controls.value, Widen(row.value).c_str());
                slider = row.kind == PresetField::Number && row.high > row.low;
                toggle = row.kind == PresetField::Toggle;
                if (slider) PositionParameterSlider(controls.slider, row);
                if (toggle) {
                    const auto value = editor::Lower(row.value);
                    SendMessageW(controls.toggle, BM_SETCHECK, value == "1" || value == "true" || value == "yes" || value == "on"
                                 ? BST_CHECKED : BST_UNCHECKED, 0);
                }
                MoveWindow(controls.value, slider || toggle ? 474 : 218, controls.y, slider || toggle ? 101 : 357, 25, FALSE);
            }
            ShowWindow(controls.slider, slider ? SW_SHOWNA : SW_HIDE);
            ShowWindow(controls.toggle, toggle ? SW_SHOWNA : SW_HIDE);
        }
        editorRebinding_ = false;
    }

    static void PositionParameterSlider(HWND slider, editor::Parameter& row)
    {
        if (const auto value = editor::Number(row.value)) {
            if (*value < row.low || *value > row.high) row.SetSliderRange(*value);
            if (row.high > row.low)
                SendMessageW(slider, TBM_SETPOS, TRUE, (int)std::lround(1000 * (double(*value) - row.low) / (double(row.high) - row.low)));
        } else {
            SendMessageW(slider, TBM_SETPOS, TRUE, 500);
        }
    }

    void UpdateParameter(size_t visible, std::string value, bool fromControl)
    {
        if (editorRebinding_ || (editorBusy_ && editorOperation_ != editor::Action::Preview) ||
            editorOffset_ + visible >= editorMatches_.size()) return;
        auto& row = editorParameters_[editorMatches_[editorOffset_ + visible]];
        if (value == row.value) return;
        row.value = std::move(value);
        editorDirty_ = true;
        editorPreviewAt_ = GetTickCount64() + 550;
        const auto& controls = editorControls_[visible];
        if (fromControl) {
            editorRebinding_ = true;
            SetWindowTextW(controls.value, Widen(row.value).c_str());
            editorRebinding_ = false;
        } else if (row.kind == PresetField::Number) {
            PositionParameterSlider(controls.slider, row);
        }
    }

    void SetWindowVisible(HWND h, bool show)
    {
        ShowWindow(h, show ? SW_SHOWNOACTIVATE : SW_HIDE);
        SetLiveSampling(show);
        if (show) RaiseWindow(h);
        PutInt(L"Window", L"Open", show ? 1 : 0);
    }

    void RefreshMixMeters()
    {
        std::array<float, kTrims + 1> power;
        bool haveSources;
        {
            std::lock_guard<std::mutex> lock(meterLock_);
            power = meterPower_;
            haveSources = meterSourcesAvailable_;
        }
        const auto text = [](HWND control, const wchar_t* value) {
            wchar_t old[96];
            GetWindowTextW(control, old, 96);
            if (wcscmp(old, value) != 0) SetWindowTextW(control, value);
        };
        wchar_t value[96];
        const bool audioReady = audio_.healthy();
        const bool audible = audioReady && power.back() > 1e-12f;
        if (audible) swprintf_s(value, L"%.1f dBFS RMS", 10.0f * std::log10(power.back()));
        else swprintf_s(value, L"%ls", audioReady ? L"Silent" : L"Waiting for audio device");
        text(masterMeter_, value);
        text(meterNote_, L"Share of measured source activity before camera and speaker processing.");
        float total = 0.0f;
        if (audible && haveSources) {
            for (int i = 0; i < kTrims; ++i) total += power[i];
        }
        float cumulative = 0.0f;
        int shown = 0;
        for (int i = 0; i < kTrims; ++i) {
            cumulative += power[i];
            const int rounded = total > 0.0f ? (int)std::lround(1000.0f * cumulative / total) : 0;
            const int tenths = rounded - shown;
            shown = rounded;
            if (haveSources && audioReady) swprintf_s(value, L"%.1f%%", tenths / 10.0f);
            else swprintf_s(value, L"\u2014");
            text(meterShares_[i], value);
            if (SendMessageW(meterBars_[i], PBM_GETPOS, 0, 0) != tenths)
                SendMessageW(meterBars_[i], PBM_SETPOS, tenths, 0);
        }
    }

    void RefreshParameters()
    {
        int index = 0;
        auto row = [&](const wchar_t* name, const wchar_t* format, auto... args) {
            wchar_t value[256];
            swprintf_s(value, format, args...);
            if (index == (int)parameterRows_.size()) {
                parameterRows_.emplace_back();
                LVITEMW item = {};
                item.iItem = index;
                SendMessageW(parameters_, LVM_INSERTITEMW, 0, (LPARAM)&item);
            }
            auto& cached = parameterRows_[index];
            auto cell = [&](std::wstring& previous, const wchar_t* text, int column) {
                if (previous == text) return;
                previous = text;
                LVITEMW item = {};
                item.iSubItem = column;
                item.pszText = previous.data();
                SendMessageW(parameters_, LVM_SETITEMTEXTW, index, (LPARAM)&item);
            };
            cell(cached.first, name, 0);
            cell(cached.second, value, 1);
            ++index;
        };
        std::optional<LiveInput> live;
        {
            std::lock_guard<std::mutex> lock(liveLock_);
            live = liveInput_;
        }
        if (parameterGroup_ == ParameterGroup::Settings) {
            row(L"Audio output", L"%ls", audio_.healthy() ? L"Ready" : L"Waiting for device");
            row(L"Audio sample rate", L"%d Hz", synth_.sampleRate());
            row(L"UDP port", L"%d", port_);
            row(L"Presets loaded", L"%zu", presetCount_.load());
            row(L"Interior mix", L"%.1f %%", currentInterior_.load() * 100);
            row(L"Physical replay acoustics", L"%ls", replayAcoustics_ ? L"On" : L"Off");
            row(L"Camera gain control", L"%d %%", cameraAgc_);
            row(L"High fidelity override", L"%ls", hifi_ < 0 ? L"Use preset" : hifi_ ? L"On" : L"Off");
            row(L"Control glide", L"%ls", controlGlide_ ? L"On" : L"Off");
            row(L"Replay recording", L"%ls", recordReplays_ ? L"On" : L"Off");
            for (int i = 0; i < kItems; ++i) {
                if (!kDefs[i].section) continue;
                char text[64];
                row(Widen(kDefs[i].name).c_str(), L"%ls", Widen(ValueText(i, text, sizeof(text))).c_str());
            }
        } else if (live) {
            switch (parameterGroup_) {
            case ParameterGroup::Input: InputParameters(*live, row); break;
            case ParameterGroup::Camera: CameraParameters(*live, synth_.status(), row); break;
            case ParameterGroup::Engine: EngineParameters(synth_.status(), row); break;
            case ParameterGroup::Motion: MotionParameters(synth_.status().motion, live->cylinders, row); break;
            default: break;
            }
        } else {
            row(L"Input", L"Waiting for live data");
        }
        while ((int)parameterRows_.size() > index) {
            parameterRows_.pop_back();
            ListView_DeleteItem(parameters_, parameterRows_.size());
        }
    }

    LRESULT WndProc(HWND h, UINT msg, WPARAM wp, LPARAM lp)
    {
        switch (msg) {
        case WM_CREATE: {
            RECT client = {};
            GetClientRect(h, &client);
            const int footer = client.bottom - 164;
            HFONT font = CreateFontW(-16, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                     0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
            HFONT heading = CreateFontW(-27, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                        0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
            HFONT summary = CreateFontW(-14, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET,
                                        0, 0, CLEARTYPE_QUALITY, 0, L"Segoe UI");
            auto mk = [&](const wchar_t* cls, const wchar_t* text, DWORD style, int x, int y, int w, int hh, int id, Page page = kPages) {
                if (page == kPages) style |= WS_VISIBLE;
                HWND c = CreateWindowExW(0, cls, text, WS_CHILD | style, x, y, w, hh, h, (HMENU)(INT_PTR)id, g_module, nullptr);
                SendMessageW(c, WM_SETFONT, (WPARAM)font, TRUE);
                if (page != kPages) pages_[page].push_back(c);
                return c;
            };
            HWND title = mk(L"STATIC", L"Engine Synth", 0, 20, 12, 365, 34, -1);
            SendMessageW(title, WM_SETFONT, (WPARAM)heading, TRUE);
            mk(L"STATIC", L"Ctrl+F10  Controls     Ctrl+F11  Developer", 0, 22, 50, 365, 22, -1);
            onTopBox_ = mk(L"BUTTON", L"Keep above game", BS_AUTOCHECKBOX | WS_TABSTOP, 438, 22, 162, 25, kIdOnTop);
            const wchar_t* names[] = {L"Driving", L"Live mix", L"Acoustics", L"Developer"};
            for (int i = 0; i < kPresetEditor; ++i)
                pageButtons_[i] = mk(L"BUTTON", names[i], BS_RADIOBUTTON | BS_PUSHLIKE | WS_TABSTOP,
                                     20 + i * 147, 80, 139, 34, kIdPage + i);

            ctl_[kEnabled] = mk(L"BUTTON", L"Engine Synth enabled", BS_AUTOCHECKBOX | WS_TABSTOP, 22, 131, 180, 26, kIdItem + kEnabled, kDriving);
            ctl_[kAntiLag] = mk(L"BUTTON", L"Anti-lag", BS_AUTOCHECKBOX | WS_TABSTOP, 216, 131, 133, 26, kIdItem + kAntiLag, kDriving);
            ctl_[kPositioning] = mk(L"BUTTON", L"Camera positioning", BS_AUTOCHECKBOX | WS_TABSTOP, 363, 131, 225, 26, kIdItem + kPositioning, kDriving);
            mk(L"STATIC", L"Perspective", 0, 22, 175, 140, 22, -1, kDriving);
            ctl_[kPerspective] = mk(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP, 169, 171, 260, 200, kIdItem + kPerspective, kDriving);
            for (const char* p : kPerspNames) SendMessageW(ctl_[kPerspective], CB_ADDSTRING, 0, (LPARAM)Widen(p).c_str());
            mk(L"STATIC", L"Master output", 0, 22, 123, 112, 22, -1, kMixing);
            masterMeter_ = mk(L"STATIC", L"", 0, 142, 123, 250, 22, -1, kMixing);
            mk(L"BUTTON", L"Tune preset", BS_PUSHBUTTON | WS_TABSTOP, 471, 120, 129, 25, kIdEditPreset, kMixing);
            meterNote_ = mk(L"STATIC", L"", 0, 22, 146, 578, 22, -1, kMixing);
            SendMessageW(meterNote_, WM_SETFONT, (WPARAM)summary, TRUE);
            mk(L"STATIC", L"Source", 0, 22, 172, 120, 22, -1, kMixing);
            mk(L"STATIC", L"Live share", 0, 143, 172, 154, 22, -1, kMixing);
            mk(L"STATIC", L"Gain (% of preset)", 0, 319, 172, 223, 22, -1, kMixing);
            const int mixStep = (footer - 197) / kTrims;
            int rowY[] = {207, 196, 129};
            for (int i = kVolume; i <= kSurface; ++i) {
                if (Cycles(i)) continue;
                Page page = i >= kTrim0 && i < kWidth ? kMixing : i >= kWidth && i <= kBright ? kAcoustics : kDriving;
                int& y = rowY[page];
                const bool mix = page == kMixing;
                const wchar_t* name = i == kWidth - 1 ? L"Road (tyres)" : nullptr;
                mk(L"STATIC", name ? name : Widen(kDefs[i].name).c_str(), 0, 22, y + 4, mix ? 121 : 147, 22, -1, page);
                if (mix) {
                    const int source = i - kTrim0;
                    meterBars_[source] = mk(PROGRESS_CLASSW, L"", PBS_SMOOTH, 143, y + 8, 102, 11, -1, page);
                    SendMessageW(meterBars_[source], PBM_SETRANGE32, 0, 1000);
                    meterShares_[source] = mk(L"STATIC", L"\u2014", SS_RIGHT, 250, y + 4, 58, 22, kIdMeterShare + source, page);
                }
                ctl_[i] = mk(TRACKBAR_CLASSW, L"", TBS_HORZ | TBS_NOTICKS | WS_TABSTOP,
                             mix ? 317 : 169, y, mix ? 170 : 228, mix ? 25 : 28, kIdItem + i, page);
                SendMessageW(ctl_[i], TBM_SETRANGE, TRUE, MAKELPARAM(std::max(0, kDefs[i].lo), kDefs[i].hi));
                SendMessageW(ctl_[i], TBM_SETLINESIZE, 0, kDefs[i].step);
                SendMessageW(ctl_[i], TBM_SETPAGESIZE, 0, kDefs[i].step * 2);
                valueLbl_[i] = mk(L"STATIC", L"", 0, mix ? 494 : 402, y + 4, mix ? 50 : 125, 22, -1, page);
                mk(L"BUTTON", i == kWidth ? L"Preset" : L"Reset", BS_PUSHBUTTON | WS_TABSTOP,
                   mix ? 547 : 532, y, mix ? 53 : 68, mix ? 25 : 27, kIdReset + i, page);
                y += mix ? mixStep : 31;
            }
            mk(L"STATIC", L"Show", 0, 22, 132, 76, 22, -1, kDeveloper);
            HWND groups = mk(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_TABSTOP, 98, 128, 237, 200, kIdParameterGroup, kDeveloper);
            for (const wchar_t* group : {L"Driving inputs", L"Camera and replay", L"Engine and audio", L"Engine motion", L"Plugin settings"})
                SendMessageW(groups, CB_ADDSTRING, 0, (LPARAM)group);
            SendMessageW(groups, CB_SETCURSEL, 0, 0);
            parameters_ = mk(WC_LISTVIEWW, L"", LVS_REPORT | LVS_SINGLESEL | LVS_NOSORTHEADER | WS_TABSTOP,
                             20, 165, 580, footer - 174, -1, kDeveloper);
            SendMessageW(parameters_, CCM_SETUNICODEFORMAT, TRUE, 0);
            ListView_SetExtendedListViewStyle(parameters_, LVS_EX_FULLROWSELECT | LVS_EX_DOUBLEBUFFER | LVS_EX_LABELTIP);
            LVCOLUMNW col = {LVCF_TEXT | LVCF_WIDTH, 0, 316, const_cast<wchar_t*>(L"Parameter")};
            SendMessageW(parameters_, LVM_INSERTCOLUMNW, 0, (LPARAM)&col);
            col.cx = 244;
            col.pszText = const_cast<wchar_t*>(L"Live value");
            SendMessageW(parameters_, LVM_INSERTCOLUMNW, 1, (LPARAM)&col);

            editorFile_ = mk(L"STATIC", L"Active preset", 0, 22, 128, 580, 22, -1, kPresetEditor);
            editorSection_ = mk(L"COMBOBOX", L"", CBS_DROPDOWNLIST | WS_VSCROLL | WS_TABSTOP,
                                22, 153, 222, 245, kIdEditorSection, kPresetEditor);
            editorSearch_ = mk(L"EDIT", L"", WS_BORDER | ES_AUTOHSCROLL | WS_TABSTOP,
                               254, 153, 346, 25, kIdEditorSearch, kPresetEditor);
            SendMessageW(editorSearch_, EM_SETCUEBANNER, FALSE, (LPARAM)L"Filter parameters");
            const int count = (footer - 72 - 190) / 31;
            editorScroll_ = mk(L"SCROLLBAR", L"", SBS_VERT | WS_TABSTOP,
                               583, 190, 17, count * 31, kIdEditorScroll, kPresetEditor);
            for (int i = 0; i < count; ++i) {
                const int y = 190 + i * 31;
                EditorControls row;
                row.y = y;
                row.label = mk(L"STATIC", L"", SS_NOPREFIX | SS_LEFTNOWORDWRAP,
                               22, y + 3, 191, 23, -1, kPresetEditor);
                row.slider = mk(TRACKBAR_CLASSW, L"", TBS_HORZ | TBS_NOTICKS | WS_TABSTOP,
                                213, y, 254, 25, kIdEditorSlider + i, kPresetEditor);
                SendMessageW(row.slider, TBM_SETRANGE, TRUE, MAKELPARAM(0, 1000));
                SendMessageW(row.slider, TBM_SETLINESIZE, 0, 5);
                SendMessageW(row.slider, TBM_SETPAGESIZE, 0, 50);
                row.toggle = mk(L"BUTTON", L"Enabled", BS_AUTOCHECKBOX | WS_TABSTOP,
                                218, y, 140, 25, kIdEditorToggle + i, kPresetEditor);
                row.value = mk(L"EDIT", L"", WS_BORDER | ES_AUTOHSCROLL | WS_TABSTOP,
                               474, y, 101, 25, kIdEditorValue + i, kPresetEditor);
                SendMessageW(row.value, EM_LIMITTEXT, 32767, 0);
                editorControls_.push_back(row);
            }
            editorPreview_ = mk(L"BUTTON", L"Apply now", BS_PUSHBUTTON | WS_TABSTOP,
                               20, footer - 68, 109, 28, kIdEditorPreview, kPresetEditor);
            editorSave_ = mk(L"BUTTON", L"Save preset", BS_PUSHBUTTON | WS_TABSTOP,
                             137, footer - 68, 116, 28, kIdEditorSave, kPresetEditor);
            editorReload_ = mk(L"BUTTON", L"Reload saved", BS_PUSHBUTTON | WS_TABSTOP,
                               261, footer - 68, 120, 28, kIdEditorReload, kPresetEditor);
            mk(L"BUTTON", L"Back to mix", BS_PUSHBUTTON | WS_TABSTOP, 484, footer - 68, 116, 28, kIdPage + kMixing, kPresetEditor);
            editorStatus_ = mk(L"STATIC", L"", 0, 22, footer - 35, 578, 35, kIdEditorStatus, kPresetEditor);
            SendMessageW(editorStatus_, WM_SETFONT, (WPARAM)summary, TRUE);
            SetEditorBusy(false);

            mk(L"BUTTON", L"Reset levels", BS_PUSHBUTTON | WS_TABSTOP, 20, footer, 115, 29, kIdResetLevels);
            mk(L"BUTTON", L"Reload presets", BS_PUSHBUTTON | WS_TABSTOP, 143, footer, 130, 29, kIdReload);
            mk(L"BUTTON", L"Presets folder", BS_PUSHBUTTON | WS_TABSTOP, 281, footer, 130, 29, kIdFolder);
            mk(L"STATIC", L"", SS_ETCHEDHORZ, 20, footer + 41, 580, 1, -1);
            status_ = mk(L"STATIC", L"", SS_LEFT, 22, footer + 49, 578, 111, -1);
            SendMessageW(status_, WM_SETFONT, (WPARAM)summary, TRUE);
            for (int& s : shown_) s = INT_MIN;
            SyncControls();
            SelectPage(kDriving);
            SetTimer(h, kTimer, 150, nullptr);
            return 0;
        }
        case WM_CTLCOLORSTATIC:
            SetBkMode((HDC)wp, TRANSPARENT);
            return (LRESULT)windowBrush_;
        case WM_HSCROLL:
            if (page_ == kPresetEditor) {
                const size_t i = GetDlgCtrlID((HWND)lp) - kIdEditorSlider;
                if (i < editorControls_.size() && editorOffset_ + i < editorMatches_.size()) {
                    const auto& row = editorParameters_[editorMatches_[editorOffset_ + i]];
                    const double scale = SendMessageW((HWND)lp, TBM_GETPOS, 0, 0) / 1000.0;
                    UpdateParameter(i, editor::NumberText((float)(row.low + scale * (double(row.high) - row.low))), true);
                }
                return 0;
            }
            for (int i = 0; i < kItems; ++i)
                if (ctl_[i] && (HWND)lp == ctl_[i]) {
                    int v = (int)SendMessageW(ctl_[i], TBM_GETPOS, 0, 0);
                    int step = kDefs[i].step;
                    v = (v + step / 2) / step * step;   // keep the menu's grid
                    shown_[i] = v;
                    Set(i, v);
                    UpdateValueLabel(i);
                }
            return 0;
        case WM_MOUSEWHEEL:
            if (page_ != kPresetEditor) break;
            ScrollParameters(editorOffset_ - 3 * GET_WHEEL_DELTA_WPARAM(wp) / WHEEL_DELTA);
            return 0;
        case WM_VSCROLL: {
            if ((HWND)lp != editorScroll_) break;
            int offset = editorOffset_;
            const int count = (int)editorControls_.size();
            switch (LOWORD(wp)) {
            case SB_LINEUP: --offset; break;
            case SB_LINEDOWN: ++offset; break;
            case SB_PAGEUP: offset -= count; break;
            case SB_PAGEDOWN: offset += count; break;
            case SB_TOP: offset = 0; break;
            case SB_BOTTOM: offset = (int)editorMatches_.size(); break;
            case SB_THUMBTRACK:
            case SB_THUMBPOSITION: offset = HIWORD(wp); break;
            default: return 0;
            }
            ScrollParameters(offset);
            return 0;
        }
        case WM_COMMAND: {
            int id = LOWORD(wp);
            if (id >= kIdItem && id < kIdItem + kItems) {
                int i = id - kIdItem;
                if (i == kPerspective && HIWORD(wp) == CBN_SELCHANGE) Set(i, (int)SendMessageW(ctl_[i], CB_GETCURSEL, 0, 0));
                if (IsCheckbox(i) && HIWORD(wp) == BN_CLICKED) Set(i, SendMessageW(ctl_[i], BM_GETCHECK, 0, 0) == BST_CHECKED);
            } else if (id >= kIdReset && id < kIdReset + kItems) {
                Set(id - kIdReset, kDefs[id - kIdReset].def);
            } else if (id == kIdResetLevels) {
                ResetLevels();
            } else if (id == kIdReload) {
                reloadRequested_ = true;
            } else if (id == kIdFolder) {
                ShellExecuteW(h, L"open", (dir_ + L"\\presets").c_str(), nullptr, nullptr, SW_SHOWNORMAL);
            } else if (id >= kIdPage && id < kIdPage + kPresetEditor && HIWORD(wp) == BN_CLICKED) {
                SelectPage(static_cast<Page>(id - kIdPage));
                SetLiveSampling(IsWindowVisible(h) && !IsIconic(h));
            } else if (id == kIdEditPreset) {
                SelectPage(kPresetEditor);
                SetLiveSampling(false);
                if (!editorDirty_) QueuePresetEdit(editor::Action::Open);
            } else if ((id == kIdEditorSearch && HIWORD(wp) == EN_CHANGE) ||
                       (id == kIdEditorSection && HIWORD(wp) == CBN_SELCHANGE)) {
                editorOffset_ = 0;
                FilterParameters();
            } else if (id >= kIdEditorValue && id < kIdEditorValue + (int)editorControls_.size() && HIWORD(wp) == EN_CHANGE) {
                if (!editorRebinding_) UpdateParameter(id - kIdEditorValue, Narrow(ControlText((HWND)lp)), false);
            } else if (id >= kIdEditorToggle && id < kIdEditorToggle + (int)editorControls_.size() && HIWORD(wp) == BN_CLICKED) {
                UpdateParameter(id - kIdEditorToggle, SendMessageW((HWND)lp, BM_GETCHECK, 0, 0) == BST_CHECKED ? "1" : "0", true);
            } else if (id == kIdEditorPreview) {
                QueuePresetEdit(editor::Action::Preview);
            } else if (id == kIdEditorSave) {
                QueuePresetEdit(editor::Action::Save);
            } else if (id == kIdEditorReload) {
                if (!editorDirty_ ||
                    MessageBoxW(h, L"Replace the draft with the active car's saved preset?", L"Reload saved preset",
                                MB_OKCANCEL | MB_ICONQUESTION) == IDOK)
                    QueuePresetEdit(editor::Action::Reload);
            } else if (id == kIdParameterGroup && HIWORD(wp) == CBN_SELCHANGE) {
                parameterGroup_ = static_cast<ParameterGroup>(SendMessageW((HWND)lp, CB_GETCURSEL, 0, 0));
                ListView_DeleteAllItems(parameters_);
                parameterRows_.clear();
                RefreshParameters();
            } else if (id == kIdOnTop) {
                bool on = SendMessageW(onTopBox_, BM_GETCHECK, 0, 0) == BST_CHECKED;
                SetWindowPos(h, on ? HWND_TOPMOST : HWND_NOTOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);
                PutInt(L"Window", L"OnTop", on ? 1 : 0);
            }
            SyncControls();
            return 0;
        }
        case WM_TIMER: {
            if (!IsWindowVisible(h) || IsIconic(h)) return 0;
            if (editorPreviewAt_ && GetTickCount64() >= editorPreviewAt_ && !editorBusy_ && !GetCapture())
                QueuePresetEdit(editor::Action::Preview);
            SyncControls();
            if (page_ == kDeveloper) RefreshParameters();
            if (page_ == kMixing) RefreshMixMeters();
            char buf[1024];
            StatusLines(buf, sizeof(buf), true);
            std::wstring w;
            for (wchar_t c : Widen(buf)) {   // a STATIC breaks lines on \r\n
                if (c == L'\n') w += L'\r';
                w += c;
            }
            wchar_t old[1024];
            GetWindowTextW(status_, old, 1024);
            if (w != old) SetWindowTextW(status_, w.c_str());
            return 0;
        }
        case WM_TOGGLE:
            SetWindowVisible(h, !IsWindowVisible(h) || IsIconic(h));
            return 0;
        case WM_DEVELOPER:
            SelectPage(kDeveloper);
            SetWindowVisible(h, true);
            return 0;
        case WM_PRESET_REPLY:
            ReceivePresetReply();
            return 0;
        case WM_SIZE:
            SetLiveSampling(wp != SIZE_MINIMIZED && IsWindowVisible(h));
            break;
        case WM_CLOSE:   // hide only: the thread and window stay for the next Ctrl+F10
            SetWindowVisible(h, false);
            return 0;
        case WM_EXITSIZEMOVE: {
            RECT r;
            GetWindowRect(h, &r);
            PutInt(L"Window", L"X", r.left);
            PutInt(L"Window", L"Y", r.top);
            return 0;
        }
        }
        return DefWindowProcW(h, msg, wp, lp);
    }

    // Above RBR's borderless window without taking the focus. A topmost game window still covers it unless
    // "Always on top" is ticked.
    static void RaiseWindow(HWND h)
    {
        SetWindowPos(h, HWND_TOP, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);
    }

    void UpdateValueLabel(int i)
    {
        if (!valueLbl_[i]) return;
        char v[64];
        const auto text = Widen(ValueText(i, v, sizeof(v)));
        wchar_t old[64];
        GetWindowTextW(valueLbl_[i], old, 64);
        if (text != old) SetWindowTextW(valueLbl_[i], text.c_str());
    }

    // Window thread: shows values changed elsewhere (the in-game page, a reset), except on a slider being dragged.
    void SyncControls()
    {
        for (int i = 0; i < kItems; ++i) {
            if (!ctl_[i]) continue;
            int v = vals_[i];
            UpdateValueLabel(i);
            if (v == shown_[i] || GetCapture() == ctl_[i]) continue;
            shown_[i] = v;
            if (IsCheckbox(i)) SendMessageW(ctl_[i], BM_SETCHECK, v ? BST_CHECKED : BST_UNCHECKED, 0);
            else if (i == kPerspective) SendMessageW(ctl_[i], CB_SETCURSEL, v, 0);
            else SendMessageW(ctl_[i], TBM_SETPOS, TRUE, i == kWidth && v < 0 ? (int)std::lround(presetWidth_ * 100.0f) : v);
        }
    }

    IRBRGame* game_;
    std::wstring dir_, ini_, carsIni_;
    FILE* log_ = nullptr;
    std::mutex logLock_;

    syn::Engine synth_;
    AudioOut audio_;
    bool audioDiagnostics_ = false;
    ReplayFrameClock frameClock_;         // the worker's own
    unsigned stampSeek_ = 0;
    bool controlGlide_ = true;            // set before the worker starts: timestamp the readings (EngineInput::captureTime)
    TelemetryReceiver telem_;
    CarLibrary lib_;
    bool telemetryOk_ = false;
    bool audioHealthy_ = true;   // the last view of audio_.healthy() (start, then the worker), for the log
    std::atomic<size_t> presetCount_{0};   // written by the worker's reloads, read by the status UI

    std::atomic<int> vals_[kItems] = {};
    int port_ = 6777, sel_ = 0;
    std::atomic<float> presetWidth_{0.25f};
    std::atomic<float> presetCut_{0.0f};   // the playing preset's outsideLowpassHz, for the High cut text
    std::atomic<bool> presetBright_{false};   // the playing preset has exhaust highs outside, for the Outside brightness text
    std::atomic<int> camera_{-1};
    std::atomic<bool> helmetCamera_{false};  // RSF replay type 1 resolved as the helmet view
    std::atomic<float> listener_{-1};   // camera distance from the car when positioning is used, else -1
    std::atomic<int> role_{0};          // ListenerRole the synth is given (0 unknown: the interior mix)
    std::atomic<bool> mounted_{false};  // the receiver is the preset's mount (Positioning off, or Always outside from inside)
    std::atomic<bool> fromGame_{false};   // engine input read from RBR (replay) instead of telemetry
    std::atomic<bool> pedals_{false};     // ... with the replay's own pedals
    std::atomic<float> currentInterior_{1.0f};

    std::atomic<bool> run_{false}, reloadRequested_{false}, recheckCar_{true}, saveRequested_{false};
    std::atomic<DWORD> respaceAt_{0};   // GetTickCount() to respace at, 0 = nothing pending
    std::thread worker_, ui_;

    // Worker thread only.
    Preset current_;
    std::wstring currentPath_;
    FILETIME presetStamp_ = {};
    bool previewActive_ = false;
    int gameMode_ = -1;
    bool replayRoom_ = false;             // worker thread: the replay's outdoor field is in use
    GameCarReader gameCar_;
    ReplayCameraRole replayCameraRole_;
    CutDetector cuts_;
    Pose lastCar_;
    bool lisLogPlaced_ = false;
    int lisLogCamera_ = -2, lisLogLeft_ = 0, lisLogTick_ = 0;
    uint32_t lastCut_ = 0;
    bool pedalsLogged_ = false;
    bool brakeLogged_ = false;            // worker thread: the first braking of this input source has been logged
    bool replayAcoustics_ = false;
    int cameraAgc_ = 100;
    int hifi_ = -1;
    bool recordReplays_ = false, recordFailed_ = false;
    ReplayRecorder recorder_;
    uint32_t seekGen_ = 0, lastReplaySeek_ = 0;
    std::string lastRoleLog_, lastReplayLog_;

    std::mutex carLock_;
    int slot_ = -2, rsfId_ = -1;
    std::string carName_, presetName_, reloadMsg_;
    std::atomic<bool> hasPreset_{false};

    // Control window (its own thread).
    std::mutex windowRequestLock_;
    bool uiStarted_ = false, openDeveloper_ = false;
    std::atomic<HWND> wnd_{nullptr};
    HBRUSH windowBrush_ = nullptr;
    Page page_ = kDriving;
    HWND pageButtons_[kPages] = {}, parameters_ = nullptr;
    std::vector<HWND> pages_[kPages];
    ParameterGroup parameterGroup_ = ParameterGroup::Input;
    std::vector<std::pair<std::wstring, std::wstring>> parameterRows_;
    HWND ctl_[kItems] = {}, valueLbl_[kItems] = {}, onTopBox_ = nullptr, status_ = nullptr;
    int shown_[kItems] = {};
    std::atomic<bool> liveRequested_{false};
    std::mutex liveLock_;
    std::optional<LiveInput> liveInput_;

    std::mutex editorLock_;
    std::optional<editor::Request> editorRequest_;
    std::optional<editor::Reply> editorReply_;
    editor::Document editorSaved_;
    struct EditorControls { HWND label, slider, toggle, value; int y; };
    std::vector<EditorControls> editorControls_;
    std::vector<editor::Parameter> editorParameters_;
    std::vector<size_t> editorMatches_;
    int editorOffset_ = 0;
    ULONGLONG editorPreviewAt_ = 0;
    editor::Action editorOperation_ = editor::Action::Open;
    bool editorBusy_ = false, editorDirty_ = false, editorRebinding_ = false;
    HWND editorSection_ = nullptr, editorScroll_ = nullptr, editorFile_ = nullptr, editorSearch_ = nullptr, editorStatus_ = nullptr;
    HWND editorPreview_ = nullptr, editorSave_ = nullptr, editorReload_ = nullptr;

    // Audio thread scratch and a short, non-blocking handoff to the mixer page.
    std::atomic<bool> metersRequested_{false};
    std::array<std::array<float, kAudioBlock>, kTrims> meterSamples_{};
    std::array<double, kTrims + 1> meterEnergy_{};
    int meterFrames_ = 0;
    bool meterHasSources_ = false;
    std::mutex meterLock_;
    std::array<float, kTrims + 1> meterPower_{};
    bool meterSourcesAvailable_ = false;
    HWND masterMeter_ = nullptr, meterNote_ = nullptr;
    HWND meterBars_[kTrims] = {}, meterShares_[kTrims] = {};
};

} // namespace

BOOL APIENTRY DllMain(HMODULE module, DWORD reason, LPVOID)
{
    if (reason == DLL_PROCESS_ATTACH) {
        g_module = module;
        DisableThreadLibraryCalls(module);
    }
    return TRUE;
}

extern "C" IPlugin* RBR_CreatePlugin(IRBRGame* game)
{
    if (!g_plugin) g_plugin = new EngineSynthPlugin(game);
    return g_plugin;
}
