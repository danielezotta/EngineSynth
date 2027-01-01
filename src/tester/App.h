// The app's window: the running engine heard and seen at once. In the middle the car with the sound travelling through
// its pipes and round its body (Scene.h), on the left what is driven, on the right what is heard and from where, below
// how fast time goes, for the sound and the picture alike (Player.h), and the pressure each source makes.
#pragma once
#include "../core/AudioOut.h"
#include "../core/CarLibrary.h"
#include "../core/WavWriter.h"
#include "../sims/rbr/NgpTelemetry.h"
#include "../synth/Engine.h"
#include "DriveSim.h"
#include "Player.h"
#include "Scene.h"
#include "Ui.h"

#include <shellapi.h>
#include <windowsx.h>
#include <xinput.h>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#pragma comment(lib, "shell32.lib")
#pragma comment(lib, "xinput.lib")

namespace app {

using namespace es;
using gl::Color;
using gl::Hex;
using gl::Rect;
using std::wstring;
namespace look = ui::look;

struct Options {
    int rate = 48000, port = 6777;
    bool follow = false;        // a preset saved by another program becomes the one playing
    float volume = 1, loudness = 95, hifi = -1, cameraAgc = 1;
    wstring presets, folder;    // the presets, and where the program is
};

enum Mode { kManual, kDrive, kLive };
enum Listener {
    kBlend, kCockpit, kBackseat, kBonnet, kBumper, kChase, kChaseFar, kChaseAlt, kRoadside, kBirdsEye, kSpin, kMic, kView, kListenerCount
};
// Game cameras use the plugin's own mapping; the blend, the microphone and the view are the app's.
constexpr struct { const wchar_t* name; int cameraType; } kListeners[kListenerCount] = {
    {L"Blend", -1}, {L"Cockpit", 5}, {L"Back seat", 6}, {L"Bonnet", 4}, {L"Bumper", 3}, {L"Chase, near", 1}, {L"Chase, far", 2},
    {L"Chase, side", 11}, {L"Roadside", 7}, {L"Bird's eye", 9}, {L"Spin around", 10}, {L"Microphone", -1}, {L"This view", -1}};

constexpr int kTyres = syn::Stems::kSources, kWind = kTyres + 1, kMeters = kWind + 1;
struct SourceStyle { const wchar_t* name; float MixTrim::*trim; unsigned color; };
constexpr SourceStyle kSources[kMeters] = {
    {L"Exhaust", &MixTrim::exhaust, 0xFF8F4A}, {L"Intake", &MixTrim::intake, 0x4FD6B8}, {L"Block", &MixTrim::mech, 0x6FA8FF},
    {L"Turbo", &MixTrim::turbo, 0xB795FF}, {L"Gearbox", &MixTrim::gearbox, 0xE07FB0}, {L"Ancillaries", &MixTrim::ancillary, 0xA9B7C6},
    {L"Brakes", &MixTrim::brakes, 0xF0665C}, {L"Tyres", &MixTrim::road, 0x9CC46A}, {L"Wind", &MixTrim::wind, 0x7FC7E8}};
constexpr struct { const wchar_t* name; unsigned color; } kTraces[scene::kTraces] = {   // the scope under the scene
    {L"Exhaust", 0xFF8F4A}, {L"Intake", 0x4FD6B8}, {L"Pipe walls", 0xE8C65A}, {L"Engine", 0x6FA8FF}, {L"Other parts", 0xE07FB0}, {L"Microphone", 0xE9EEF5}};
constexpr struct { const wchar_t* name; double speed; } kSpeeds[] = {
    {L"Real time", 1}, {L"1/2", 1.0 / 2}, {L"1/5", 1.0 / 5}, {L"1/20", 1.0 / 20}, {L"1/50", 1.0 / 50}, {L"1/200", 1.0 / 200}, {L"1/1000", 1.0 / 1000}};

inline FILETIME Stamp(const wstring& path)
{
    WIN32_FILE_ATTRIBUTE_DATA a = {};
    GetFileAttributesExW(path.c_str(), GetFileExInfoStandard, &a);
    return a.ftLastWriteTime;
}
inline wstring Wide(const std::string& s)
{
    wstring w(s.size(), 0);
    w.resize(MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), w.data(), (int)w.size()));
    return w;
}
template <class... A> wstring Format(const wchar_t* f, A... a)
{
    wchar_t buffer[256];
    _snwprintf_s(buffer, _TRUNCATE, f, a...);
    return buffer;
}

// First connected XInput pad. Triggers are analogue 0..1.
struct Pad {
    bool connected = false, a = false, b = false, x = false, y = false;
    float rt = 0, lt = 0;
    static Pad Read()
    {
        Pad p;
        static DWORD slot = 0, probe = 0;
        const DWORD now = GetTickCount();
        XINPUT_STATE s;
        if (XInputGetState(slot, &s) != ERROR_SUCCESS) {   // slow on an empty slot: the others are tried once a second
            if ((LONG)(now - probe) < 0) return p;
            probe = now + 1000;
            bool found = false;
            for (DWORD i = 0; i < XUSER_MAX_COUNT && !found; ++i) if (XInputGetState(i, &s) == ERROR_SUCCESS) { slot = i; found = true; }
            if (!found) return p;
        }
        const auto trigger = [](BYTE v) { return std::max(0.0f, (v - XINPUT_GAMEPAD_TRIGGER_THRESHOLD) / (255.0f - XINPUT_GAMEPAD_TRIGGER_THRESHOLD)); };
        const WORD b = s.Gamepad.wButtons;
        p.connected = true;
        p.rt = trigger(s.Gamepad.bRightTrigger); p.lt = trigger(s.Gamepad.bLeftTrigger);
        p.a = b & XINPUT_GAMEPAD_A; p.b = b & XINPUT_GAMEPAD_B; p.x = b & XINPUT_GAMEPAD_X; p.y = b & XINPUT_GAMEPAD_Y;
        return p;
    }
};

// What the panel changes in the loaded preset.
struct Tuning {
    bool shape = true;
    int metal = 0;              // 0 the car's own, then kMetals
    float wallMm = 1.5f, rasp = 0, fourth = 0, sixth = 0;
    bool operator==(const Tuning& o) const
    {
        return shape == o.shape && metal == o.metal && wallMm == o.wallMm && rasp == o.rasp && fourth == o.fourth && sixth == o.sixth;
    }
};
constexpr struct { const wchar_t* name; const char* key; } kMetals[] = {
    {L"Own", ""}, {L"Steel", "steel"}, {L"Stainless", "stainless"}, {L"Titanium", "titanium"}, {L"Inconel", "inconel"}, {L"Cast iron", "castiron"}, {L"Silent", ""}};
constexpr int kSilent = 6;

// Offsets on the 4th and 6th harmonic of the exhaust's high-load rows; which of them the preset has.
inline void TunePipeOrders(Preset& p, float fourth, float sixth, bool has[2])
{
    std::vector<float> orders;
    for (const auto& entry : p.network) {
        if (entry.first != "voicing.exhaust") continue;
        std::istringstream row(entry.second);
        std::string key;
        std::getline(row, key, '=');
        std::istringstream name(key);
        name >> key;
        if (_stricmp(key.c_str(), "orders") != 0) continue;
        for (float order; row >> order;) orders.push_back(order);
    }
    has[0] = has[1] = false;
    for (auto& entry : p.network) {
        if (entry.first != "voicing.exhaust") continue;
        const auto eq = entry.second.find('=');
        std::istringstream key(entry.second.substr(0, eq));
        std::string load;
        float rpm;
        if (!(key >> load >> rpm) || _stricmp(load.c_str(), "on") || rpm < 6000 || rpm > 8000) continue;
        std::istringstream values(entry.second.substr(eq + 1));
        std::ostringstream result;
        result << entry.second.substr(0, eq + 1);
        for (float order : orders) {
            std::string value;
            values >> value;
            has[0] |= order == 8; has[1] |= order == 12;
            const float delta = order == 8 ? fourth : order == 12 ? sixth : 0;
            result << ' ';
            if (delta == 0) result << value; else result << std::clamp(std::stof(value) + delta, -24.0f, 24.0f);
        }
        if (fourth != 0 || sixth != 0) entry.second = result.str();
    }
}

class App {
public:
    App(HWND window, const Options& options) : window_(window), o_(options), context_(window), synth_(options.rate), player_(synth_, options.rate)
    {
        trim_.cameraAgc = o_.cameraAgc;
        trim_.hifi = o_.hifi;
        loudness_ = o_.loudness;
        volume_ = std::clamp(o_.volume, 0.0f, 1.0f);
        level_.fill(-90); peak_.fill(-90);
        SetScale(1);
        RefreshPresets();
    }
    ~App()
    {
        if (opening_.valid()) opening_.wait();
        audio_.stop();
        telemetry_.stop();
        if (job_.valid()) job_.wait();
    }
    bool Start()
    {
        if (!context_.Begin()) return false;
        // The sound device can take a second to open: the window does not wait for it.
        opening_ = std::async(std::launch::async, [this] { return audio_.start([this](float* out, int n) { Render(out, n); }, o_.rate); });
        scene_.Start();
        return true;
    }
    void SetScale(float scale)
    {
        if (!context_.Begin()) return;
        ui_.scale = scale;
        ui_.fonts.Make(scale);
    }
    float Scale() const { return ui_.scale; }
    ui::Input& In() { return ui_.in; }

    void Key(int key, bool shift)
    {
        const bool driving = mode_ == kDrive;
        switch (key) {
        case VK_TAB: ui_.in.tab = shift ? -1 : 1; break;
        case VK_LEFT: case VK_DOWN: if (ui_.Focused()) --ui_.in.step; break;
        case VK_RIGHT: case VK_UP: if (ui_.Focused()) ++ui_.in.step; break;
        case VK_RETURN: ui_.in.enter = true; break;
        case VK_ESCAPE: ui_.ClearFocus(); break;
        case VK_F5: RefreshPresets(); break;
        case VK_F12: picture_ = true; break;
        case 'C': NextCamera(); break;
        case 'P': paused_ = !paused_; break;
        case VK_OEM_PERIOD: StepOn(); break;
        case VK_SPACE: if (!driving) paused_ = !paused_; break;
        case VK_OEM_COMMA: along_ = !along_; break;
        }
    }
    void PanWith(bool on) { panning_ = on; }

    void Frame()
    {
        RECT area;
        GetClientRect(window_, &area);
        const int width = area.right, height = area.bottom;
        const auto now = std::chrono::steady_clock::now();
        const float dt = std::min(0.1f, std::chrono::duration<float>(now - last_).count());
        last_ = now;
        const double seconds = std::chrono::duration<double>(now.time_since_epoch()).count();
        Loaded();
        if (seconds > nextPoll_) { nextPoll_ = seconds + 0.1; PollPresets(); }
        player_.SetSpeed(paused_ ? 0 : kSpeeds[speedAt_].speed);
        player_.Idle();
        heard_ = player_.Now();
        Drive(dt);
        Meters(dt);
        status_ = synth_.status();
        scene_.Advance(heard_.time, heard_.rate, dt);
        if (width < 1 || height < 1 || IsIconic(window_) || !context_.Begin()) { ui_.Begin(); ui_.End(); Sleep(10); return; }

        const float left = S(292), right = S(304), foot = S(width - left - right < S(720) ? 258 : 222);
        const Rect view{left, 0, std::max(1.0f, width - left - right), std::max(1.0f, height - foot)};
        scene_.Draw(view, width, height, ui_.fonts);
        ui_.Begin();
        LeftPanel({0, 0, left, (float)height});
        RightPanel({view.Right(), 0, right, (float)height});
        Foot({left, view.Bottom(), view.w, foot});
        Overlay(view, seconds);
        Mouse(view);
        ui_.End();
        if (picture_) SavePicture(width, height);
        context_.Present();
    }

private:
    struct Job { bool load = false, reset = false, quiet = false; int index = -1; wstring path; Preset base; Tuning tuning; float junction = 0; };
    struct Done { Job job; bool ok = false; std::string error; bool has[2] = {}; std::shared_ptr<const scene::Model> model; std::shared_ptr<syn::WaveCapture> tape; };

    HWND window_;
    Options o_;
    gl::Context context_;
    ui::Ui ui_;
    scene::Scene scene_;
    syn::Engine synth_;
    Player player_;
    Player::Moment heard_;
    AudioOut audio_;
    std::future<bool> opening_;
    TelemetryReceiver telemetry_;
    CarLibrary library_;
    DriveSim sim_;
    EngineStatus status_;
    MixTrim trim_;

    int preset_ = -1;
    std::vector<FILETIME> stamps_;
    std::optional<Job> wanted_;
    std::future<Done> job_;
    Preset base_;
    bool loaded_ = false, hasOrder_[2] = {}, drawnExhaust_ = false, drawn_ = false;
    Tuning tuning_, applied_;
    float junction_ = 0;

    Mode mode_ = kManual;
    float rpm_ = 3000, throttle_ = 0.3f, gear_ = 1, speed_ = 0, coolant_ = 85, pedal_ = 0;
    float volume_ = 1, loudness_ = 95, inside_ = 0;
    bool antiLag_ = true, wasUp_ = false, wasDown_ = false, wasNext_ = false, padSeen_ = false;
    Listener listener_ = kChase;
    Vec3 mic_{-3.6, 1.6, 1.0}, placed_{0, 0, 1};
    int speedAt_ = 0;
    bool paused_ = false, along_ = false;
    double posed_ = -1;
    unsigned cut_ = 0, lastCut_ = 0;
    double carX_ = 0, shotX_ = 0, shotStart_ = 0, passLead_ = 20;

    std::array<float, kMeters> level_, peak_;
    float output_ = -90;
    std::mutex recordLock_;
    std::vector<float> recorded_;
    bool recording_ = false, picture_ = false;

    std::chrono::steady_clock::time_point last_ = std::chrono::steady_clock::now();
    double nextPoll_ = 0;
    wstring notice_, problem_;
    double noticeUntil_ = 0;
    bool warning_ = false;
    float scroll_[2] = {}, length_[2] = {};
    enum Grab { kNothing, kOrbit, kPan, kMicMove } grab_ = kNothing;
    bool panning_ = false;
    float grabX_ = 0, grabY_ = 0;
    double micOff_[2] = {};

    float S(float v) const { return ui_.S(v); }
    void Say(const wstring& what, bool warning = false)
    {
        notice_ = what; warning_ = warning;
        noticeUntil_ = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count() + (warning ? 12 : 5);
    }

    // ---- presets: read, tuned and built off the window's thread, one at a time ----
    void RefreshPresets()
    {
        const wstring playing = preset_ >= 0 && preset_ < (int)library_.presets().size() ? library_.presets()[preset_].path : L"";
        library_.loadPresets(o_.presets);
        stamps_.clear();
        preset_ = library_.presets().empty() ? -1 : 0;
        for (size_t i = 0; i < library_.presets().size(); ++i) {
            stamps_.push_back(Stamp(library_.presets()[i].path));
            if (library_.presets()[i].path == playing) preset_ = (int)i;
        }
        if (preset_ < 0) problem_ = L"No presets in " + o_.presets;
        else Choose(preset_, false);
    }
    void Choose(int index, bool quiet)
    {
        preset_ = index;
        Job job;
        job.load = job.reset = true; job.quiet = quiet; job.index = index;
        job.path = library_.presets()[index].path;
        wanted_ = std::move(job);
    }
    // The selected preset when its file changes; with --follow any other one that is saved becomes the selected one.
    void PollPresets()
    {
        const auto& list = library_.presets();
        for (int i = 0; i < (int)list.size(); ++i) {
            if (i != preset_ && !o_.follow) continue;
            const FILETIME now = Stamp(list[i].path);
            if (CompareFileTime(&now, &stamps_[i]) == 0 || (!now.dwLowDateTime && !now.dwHighDateTime)) continue;   // gone: being replaced
            stamps_[i] = now;
            const bool other = i != preset_;
            Choose(i, true);
            wanted_->reset = other;
            return;
        }
    }
    static Preset Tuned(const Preset& base, const Tuning& t, bool has[2])
    {
        Preset p = base;
        p.shape = t.shape ? 1.0f : 0.0f;
        if (t.metal == kSilent) p.exhaustMaterial = p.manifoldMaterial = "";
        else if (t.metal) p.exhaustMaterial = kMetals[t.metal].key;
        p.exhaustWallMm = t.wallMm;
        p.outsideExhaustRasp = t.rasp;
        TunePipeOrders(p, t.fourth, t.sixth, has);
        return p;
    }
    static Tuning Own(const Preset& p) { Tuning t; t.shape = p.shape != 0; t.wallMm = p.exhaustWallMm; t.rasp = p.outsideExhaustRasp; return t; }
    Done Work(Job job, bool sameShape)
    {
        Done d;
        d.job = std::move(job);
        Job& j = d.job;
        if (j.load) {
            if (!LoadPreset(j.path, j.base, d.error)) return d;
            j.tuning = Own(j.base);
        }
        const Preset p = Tuned(j.base, j.tuning, d.has);
        d.ok = synth_.setPreset(p);
        if (!d.ok) { d.error = synth_.error(); return d; }
        d.tape = std::make_shared<syn::WaveCapture>(o_.rate);
        synth_.captureWaves(d.tape);
        if (player_.Speed() < 0.5) player_.Skip(0.5);   // it would take minutes to get going in slow motion
        if (j.load || !sameShape) d.model = std::make_shared<scene::Model>(p, (float)o_.rate);
        return d;
    }
    void Loaded()
    {
        if (job_.valid() && job_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
            Done d = job_.get();
            const Job& j = d.job;
            if (!d.ok) {
                problem_ = (j.load ? L"Preset not loaded: " : L"Not possible with this car: ") + Wide(d.error);
                if (!j.load) tuning_ = applied_;
            } else {
                problem_.clear();
                applied_ = j.tuning;
                hasOrder_[0] = d.has[0]; hasOrder_[1] = d.has[1];
                if (j.load) {
                    base_ = j.base; tuning_ = j.tuning; junction_ = base_.junctionNoise; loaded_ = true;
                    if (j.reset) { sim_.reset(base_); trim_.hifi = o_.hifi; rpm_ = std::min(rpm_, base_.limiterRpm); }
                    else sim_.setPreset(base_);
                    trim_.junctionNoise = -1;   // the preset's own until the slider moves
                    synth_.setMixTrim(trim_);
                }
                if (d.model) {
                    const auto& g = d.model->geometry;
                    const auto traced = [](const syn::Drawing& x) { return !x.initial && !x.Empty(); };
                    drawnExhaust_ = traced(g.exhaustDrawing);
                    drawn_ = drawnExhaust_ || traced(g.intakeDrawing) || (g.preset.turbo && g.turboPlaced);
                    scene_.SetModel(d.model);
                }
                scene_.SetTape(d.tape);
            }
        }
        if (job_.valid()) return;
        if (!wanted_ && loaded_ && !(tuning_ == applied_) && !ui_.in.down) {   // a slider rebuilds the engine when it is let go
            Job job;
            job.base = base_; job.tuning = tuning_;
            wanted_ = std::move(job);
        }
        if (!wanted_) return;
        const bool same = wanted_->tuning.shape == applied_.shape;
        job_ = std::async(std::launch::async, [this, job = std::move(*wanted_), same]() mutable { return Work(std::move(job), same); });
        wanted_.reset();
    }

    // ---- what goes into the engine ----
    void SetListener(Listener l)
    {
        listener_ = l;
        if (l != kBlend) inside_ = IsCabinRole(RoleForCameraType(kListeners[l].cameraType)) ? 1.0f : 0.0f;
        ++cut_;
    }
    void NextCamera() { SetListener(listener_ >= kCockpit && listener_ < kSpin ? (Listener)(listener_ + 1) : kCockpit); }
    static Vec3 Inside(Vec3 p) { return {std::clamp(p.x, -40.0, 40.0), std::clamp(p.y, -40.0, 40.0), std::clamp(p.z, 0.1, 20.0)}; }
    void SetMode(Mode m)
    {
        mode_ = m;
        ui_.ClearFocus();
        if (m == kDrive && loaded_) sim_.reset(base_);
        if (m != kLive) telemetry_.stop();
        else if (!telemetry_.start(o_.port)) Say(Format(L"Cannot listen on UDP port %d: is another program using it?", o_.port), true);
    }
    void StepOn() { paused_ = true; player_.Nudge(0.0001); }
    // Everything is driven on the engine's clock: in slow motion the car and the listener move slowly too.
    void Drive(float dt)
    {
        const float moved = (float)(dt * heard_.rate);
        EngineInput in;
        in.active = loaded_;
        const bool focused = GetForegroundWindow() == window_;
        const auto down = [&](int key) { return focused && (GetAsyncKeyState(key) & 0x8000) != 0; };
        const Pad pad = Pad::Read();   // heard whether the window has the focus or not: nothing else is typed on a pad
        padSeen_ = pad.connected;
        if (mode_ == kManual) {
            in.rpm = rpm_; in.throttle = throttle_; in.gear = (int)gear_; in.speedKph = speed_;
        } else if (mode_ == kDrive) {
            const float target = std::max(down('W') ? 1.0f : 0.0f, pad.rt);
            pedal_ += (target - pedal_) * std::min(1.0f, dt / 0.06f);
            sim_.throttle = pedal_;
            sim_.brake = in.brake = std::max(down('S') ? 1.0f : 0.0f, pad.lt);
            sim_.clutchPedal = down(VK_SPACE) || pad.a ? 1.0f : 0.0f;
            const bool up = down('E') || pad.y, lower = down('Q') || pad.b;
            if (up && !wasUp_) sim_.shiftUp();
            if (lower && !wasDown_) sim_.shiftDown();
            wasUp_ = up; wasDown_ = lower;
            const int steps = std::max(1, (int)(moved / 0.0005f));
            for (int i = 0; i < steps; ++i) sim_.step(moved / steps);
            in.rpm = rpm_ = sim_.rpm(); in.throttle = throttle_ = pedal_; in.speedKph = speed_ = sim_.speedKph();
            in.gear = sim_.gear(); gear_ = (float)in.gear; in.clutch = sim_.clutchPedal;
        } else {
            const TelemetrySnapshot t = telemetry_.get();
            in.active = loaded_ && t.fresh;
            in.rpm = rpm_ = t.rpm; in.throttle = throttle_ = t.throttle; in.gear = t.gear; gear_ = (float)t.gear; in.speedKph = speed_ = t.speedKph;
            in.clutch = t.clutch; in.handbrake = t.handbrake; coolant_ = t.coolantC; in.brake = t.brake;
            in.discC[0] = t.discC[0]; in.discC[1] = t.discC[1];
        }
        in.coolantC = coolant_;
        // At real time the engine glides from one frame's reading to the next; slowed down it takes them as they come.
        in.captureTime = player_.Speed() == 1 && heard_.rate == 1 ? heard_.time : -1;
        if (pad.x && !wasNext_) NextCamera();
        wasNext_ = pad.x;
        Place(in, moved);
        synth_.setInput(in);
        synth_.setVolume(volume_);
        synth_.setLoudness(loudness_);
        synth_.setInteriorMix(inside_);
        synth_.setAlsEnabled(antiLag_);
    }
    // Where the listener is, on a straight and level road; and the same point in the scene.
    void Place(EngineInput& in, float moved)
    {
        const double now = heard_.time;
        carX_ += in.speedKph / 3.6 * moved;
        // The roadside microphone the car has left behind is put up again ahead of it: one pass after the other.
        if (listener_ == kRoadside && carX_ > shotX_ + 2 * passLead_ + 20) ++cut_;
        in.listenerJump = cut_ != lastCut_;
        if (in.listenerJump) {
            shotX_ = carX_; shotStart_ = now;
            passLead_ = std::clamp(3 * in.speedKph / 3.6, 20.0, 120.0);   // three seconds to come, as many to go
        }
        scene_.mic.reset();
        scene_.micShown = false;
        if (listener_ == kBlend) { lastCut_ = cut_; return; }
        CameraFrame& frame = in.camera;
        frame.valid = frame.groundValid = true;
        frame.captureTime = now;
        frame.car.p.x = carX_;
        const bool own = listener_ == kMic || listener_ == kView;
        frame.role = own ? ListenerRole::Exterior : RoleForCameraType(kListeners[listener_].cameraType);
        if (IsCabinRole(frame.role)) { frame.micFromMount = true; Pose(in); return; }
        const Preset& p = base_;
        Vec3 at;
        switch (listener_) {
        case kBonnet: at = p.bonnetMic.size() == 3 ? Vec3{p.bonnetMic[0], p.bonnetMic[1], p.bonnetMic[2]} : Vec3{1.6, 0, 1.15}; break;
        case kBumper: at = p.bumperMic.size() == 3 ? Vec3{p.bumperMic[0], p.bumperMic[1], p.bumperMic[2]} : Vec3{2.4, 0, 0.45}; break;
        case kChase: at = {-p.cameraDistance, 0, p.cameraHeight}; break;
        case kChaseFar: at = {-1.7 * p.cameraDistance, 0, p.cameraHeight + 1.0}; break;
        case kChaseAlt: at = {-p.cameraDistance, -2.5, p.cameraHeight + 0.5}; break;
        case kRoadside: at = {shotX_ + passLead_ - carX_, -8.0, 1.6}; break;
        case kBirdsEye: at = {-5.0, 0, 16.0}; break;
        case kSpin: { const double a = (now - shotStart_) * (scene::kPi / 2); at = {-8.0 * std::cos(a), 8.0 * std::sin(a), 1.5}; break; }
        case kMic: at = mic_; break;
        case kView: at = scene_.camera.Eye(); break;
        default: return;
        }
        scene_.mic = at;
        scene_.micShown = listener_ != kView;
        if (own && heard_.rate < 0.5) {   // carried about in slow motion it would outrun the sound: it is heard where it is put down
            if (in.listenerJump) placed_ = at;
            else if ((at - placed_).Norm() > 0.01 && grab_ == kNothing) { placed_ = at; ++cut_; in.listenerJump = true; }
            at = placed_;
        } else placed_ = at;
        frame.mic.p = frame.car.ToWorld(at);
        if (frame.role == ListenerRole::Exterior) {
            if (listener_ >= kRoadside) in.listenerNearer = own ? 1.0f : std::clamp(p.replayDistanceScale, 0.1f, 1.0f);
            const Vec3 car = (listener_ == kView ? scene_.camera.target : Vec3{0, 0, 1}) - at;
            if (const double far_ = car.Norm(); far_ > 0) OrientationFromLook(car * (1.0 / far_), {0, 0, 1}, frame.mic.q);
        }
        Pose(in);
    }
    // Puts the camera's frame on the engine's clock, ahead of what is made, and not more often than it can matter.
    void Pose(EngineInput& in)
    {
        const double at = heard_.time + (Player::kLatency + 0.04) * heard_.rate + 0.0015;
        if (at < posed_ - 0.2) posed_ = -1;
        if (!in.listenerJump && at < posed_ + 0.002) { in.camera.valid = false; return; }
        in.camera.audioTime = posed_ = std::max(at, posed_ + 1e-4);
        in.camera.cutId = lastCut_ = cut_;
    }

    // ---- sound out ----
    void Render(float* out, int n)
    {
        player_.Render(out, n);
        std::lock_guard<std::mutex> g(recordLock_);
        if (recording_) recorded_.insert(recorded_.end(), out, out + 2 * n);
    }
    // Levels against the loudest source, falling slowly enough to be read.
    void Meters(float dt)
    {
        const auto db = [](float power) { return 10 * std::log10(std::max(power, 1e-9f)); };
        for (int i = 0; i < kMeters; ++i) {
            const float now = db(player_.Power(i));
            level_[i] = std::max(now, level_[i] - 40 * dt);
            peak_[i] = std::max(level_[i], peak_[i] - 12 * dt);
        }
        output_ = std::max(db(player_.OutputPower()), output_ - 40 * dt);
    }
    void Record()
    {
        std::vector<float> take;
        {
            std::lock_guard<std::mutex> g(recordLock_);
            recording_ = !recording_;
            if (recording_) { recorded_.clear(); return; }
            take.swap(recorded_);
        }
        const wstring path = File(L"rec", L"wav");
        if (WriteWav16(path, take, o_.rate)) Say(L"Saved " + path); else Say(L"Could not write " + path, true);
    }
    wstring File(const wchar_t* kind, const wchar_t* extension) const
    {
        CreateDirectoryW((o_.folder + L"\\recordings").c_str(), nullptr);
        SYSTEMTIME t;
        GetLocalTime(&t);
        return o_.folder + Format(L"\\recordings\\%ls_%04d%02d%02d_%02d%02d%02d.%ls", kind, t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, extension);
    }
    void SavePicture(int width, int height)
    {
        picture_ = false;
        const wstring path = File(L"view", L"bmp");
        if (gl::WriteBmp(path, width, height, gl::Offscreen::Pixels(width, height))) Say(L"Saved " + path); else Say(L"Could not write " + path, true);
    }

    // ---- panels ----
    // A panel whose rows scroll when the window is too low for them. Returns where its first row goes.
    float Open(int side, Rect r)
    {
        gl::Fill(r, look::panel);
        gl::Fill({side ? r.x : r.Right() - 1, r.y, 1, r.h}, look::line);
        ui_.Cover(r);
        const float most = std::max(0.0f, length_[side] - r.h);
        if (r.Has(ui_.in.x, ui_.in.y)) scroll_[side] -= ui_.in.wheel * S(60);
        scroll_[side] = std::clamp(scroll_[side], 0.0f, most);
        if (most > 0) {
            const float tall = r.h * r.h / length_[side];
            gl::Round({r.Right() - S(5), r.y + (r.h - tall) * scroll_[side] / most, S(3), tall}, S(2), look::hover);
        }
        return r.y + S(16) - scroll_[side];
    }
    void Close(int side, Rect r, float y) { length_[side] = y + scroll_[side] - r.y + S(12); }
    void Title(float x, float& y, const wchar_t* text) { ui_.Head(x, y, text); y += S(24); }

    void LeftPanel(Rect r)
    {
        float y = Open(0, r);
        const float x = r.x + S(16), w = r.w - S(32);
        ui_.Head(x, y, L"Engine Synth"); y += S(30);
        const auto& list = library_.presets();
        for (int i = 0; i < (int)list.size(); ++i) {
            const bool busy = i == preset_ && (job_.valid() || (wanted_ && wanted_->load));
            if (ui_.Row({x - S(6), y, w + S(12), S(30)}, Wide(list[i].preset.name), i == preset_, busy ? L"loading" : L"") && i != preset_) Choose(i, false);
            y += S(32);
        }
        y += S(10);
        const float half = (w - S(8)) / 2;
        if (ui_.Button({x, y, half, S(28)}, L"Reload (F5)")) RefreshPresets();
        if (ui_.Button({x + half + S(8), y, half, S(28)}, L"Open folder")) ShellExecuteW(window_, L"open", o_.presets.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
        y += S(46);

        Title(x, y, L"Drive");
        const int mode = ui_.Choice({x, y, w, S(30)}, {L"Sliders", L"Keys or pad", L"Game"}, mode_);
        if (mode != mode_) SetMode((Mode)mode);
        y += S(42);
        const bool hand = mode_ == kManual;
        const float limit = loaded_ ? std::ceil(base_.limiterRpm / 500) * 500 + 500 : 9000;
        ui_.Slider({x, y, w, S(40)}, L"Engine speed", Format(L"%.0f rpm", rpm_), rpm_, 0, std::max(limit, rpm_), 50, hand); y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Throttle", Format(L"%.0f %%", throttle_ * 100), throttle_, 0, 1, 0.05f, hand); y += S(48);
        if (ui_.Slider({x, y, w, S(40)}, L"Engine load", Format(L"%.0f %%", trim_.load * 100), trim_.load, 0, 1, 0.05f)) synth_.setMixTrim(trim_);
        y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Gear", GearName((int)gear_), gear_, 0, loaded_ ? 1.0f + base_.simGearRatios.size() : 7.0f, 1, hand); y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Road speed", Format(L"%.0f km/h", speed_), speed_, 0, 220, 5, hand); y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Coolant", Format(L"%.0f \u00B0C", coolant_), coolant_, 20, 120, 5, mode_ != kLive); y += S(50);
        ui_.Toggle({x, y, w, S(24)}, L"Anti-lag armed", antiLag_); y += S(34);
        const auto line = [&](const wstring& s) { ui_.Small(x, y, ui_.Fit(s, w, ui_.fonts.small)); y += S(18); };
        line(Format(L"Cylinders %.0f %% full, manifold %.2f bar", status_.load * 100, status_.map * 1e-5f));
        if (mode_ == kDrive) {
            line(L"W throttle, S brake, Space clutch");
            line(L"E / Q gear up / down, C next camera");
            line(padSeen_ ? L"Pad: triggers, Y / B gears, A clutch, X camera" : L"No controller found");
        } else if (mode_ == kLive) {
            const TelemetrySnapshot t = telemetry_.get();
            line(Format(L"UDP port %d: %ls", o_.port, t.fresh ? L"receiving" : L"waiting for the game"));
            line(Format(L"%.0f packets a second", t.packetsPerSec));
        }
        Close(0, r, y);
    }
    static const wchar_t* GearName(int g)
    {
        static const wchar_t* names[] = {L"Reverse", L"Neutral", L"1st", L"2nd", L"3rd", L"4th", L"5th", L"6th", L"7th",
                                         L"8th", L"9th", L"10th", L"11th", L"12th", L"13th", L"14th", L"15th", L"16th"};
        return g >= 0 && g <= 17 ? names[g] : L"?";
    }

    void RightPanel(Rect r)
    {
        float y = Open(1, r);
        const float x = r.x + S(16), w = r.w - S(32), third = (w - S(12)) / 3;
        Title(x, y, L"Listen from");
        for (int i = 0; i < kListenerCount; ++i) {
            const int l = (i + 1) % kListenerCount;   // the blend last
            if (ui_.Button({x + (i % 3) * (third + S(6)), y + (i / 3) * S(32), third, S(27)}, kListeners[l].name, l == listener_)) SetListener((Listener)l);
        }
        y += (kListenerCount + 2) / 3 * S(32) + S(6);
        if (ui_.Slider({x, y, w, S(40)}, L"Outside to in-car", Format(L"%.0f %%", inside_ * 100), inside_, 0, 1, 0.05f) && listener_ != kBlend) SetListener(kBlend);
        y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Volume", Format(L"%.0f %%", volume_ * 100), volume_, 0, 1, 0.05f); y += S(48);
        ui_.Slider({x, y, w, S(40)}, L"Loudness correction", loudness_ < 1 ? L"off" : Format(L"%.0f dB", loudness_), loudness_, 0, 120, 1); y += S(56);

        Title(x, y, L"Sources");
        const float most = *std::max_element(level_.begin(), level_.end());
        bool changed = false, muted = false;
        for (int i = 0; i < kMeters; ++i) {
            float& level = trim_.*kSources[i].trim;
            bool on = level > 0;
            // 60 dB from end to end, the loudest source at 9/10.
            const float to = most > -75 ? -6 - most : -60;
            if (ui_.Source({x, y, w, S(24)}, kSources[i].name, level_[i] + to, peak_[i] + to, on, Hex(kSources[i].color))) { level = on ? 1.0f : 0.0f; changed = true; }
            muted |= !on;
            y += S(25);
        }
        y += S(6);
        if (ui_.Button({x, y, w, S(27)}, L"All sources on", false, muted)) { for (const auto& s : kSources) trim_.*s.trim = 1; changed = true; }
        y += S(46);

        Title(x, y, L"Exhaust metal");
        for (int i = 0; i < 7; ++i)
            if (ui_.Button({x + (i % 3) * (third + S(6)), y + (i / 3) * S(32), third, S(27)}, kMetals[i].name, i == tuning_.metal, drawnExhaust_)) tuning_.metal = i;
        y += 3 * S(32) + S(4);
        const bool walls = drawnExhaust_ && tuning_.metal != kSilent && (tuning_.metal || !base_.exhaustMaterial.empty());
        ui_.Slider({x, y, w, S(40)}, L"Wall thickness", Format(L"%.1f mm", tuning_.wallMm), tuning_.wallMm, 0.5f, 5, 0.1f, walls); y += S(54);

        Title(x, y, L"Tuning");
        ui_.Toggle({x, y, w, S(24)}, L"Pipe shape drives the sound", tuning_.shape, drawn_); y += S(30);
        bool hifi = (trim_.hifi < 0 ? base_.hifi : trim_.hifi) > 0;
        if (ui_.Toggle({x, y, w, S(24)}, L"High fidelity", hifi)) { trim_.hifi = hifi ? 1.0f : 0.0f; changed = true; }
        y += S(34);
        ui_.Slider({x, y, w, S(40)}, L"Exhaust rasp", Format(L"%.2f", tuning_.rasp), tuning_.rasp, 0, 1, 0.05f); y += S(48);
        if (ui_.Slider({x, y, w, S(40)}, L"Junction noise", Format(L"%.3f", junction_), junction_, 0, 0.5f, 0.005f)) { trim_.junctionNoise = junction_; changed = true; }
        y += S(48);
        if (hasOrder_[0]) { ui_.Slider({x, y, w, S(40)}, L"Exhaust 4th harmonic", Format(L"%+.1f dB", tuning_.fourth), tuning_.fourth, -12, 12, 0.5f); y += S(48); }
        if (hasOrder_[1]) { ui_.Slider({x, y, w, S(40)}, L"Exhaust 6th harmonic", Format(L"%+.1f dB", tuning_.sixth), tuning_.sixth, -12, 12, 0.5f); y += S(48); }
        if (changed) synth_.setMixTrim(trim_);
        Close(1, r, y);
    }

    void Foot(Rect r)
    {
        gl::Fill(r, look::panel);
        gl::Fill({r.x, r.y, r.w, 1}, look::line);
        ui_.Cover(r);
        const float x = r.x + S(16), w = r.w - S(32);
        float y = r.y + S(12);
        if (ui_.Button({x, y, S(68), S(28)}, paused_ ? L"Play" : L"Pause")) paused_ = !paused_;
        if (ui_.Button({x + S(74), y, S(54), S(28)}, L"Step")) StepOn();
        std::vector<wstring> names;
        for (const auto& s : kSpeeds) names.push_back(s.name);
        const bool narrow = r.h > S(240);   // the row in two
        const float strobe = S(72), way = S(206), speeds = w - S(140) - (narrow ? 0 : strobe + way + S(24)), at = x + S(140);
        speedAt_ = ui_.Choice({at, y, speeds, S(28)}, names, speedAt_);
        if (narrow) y += S(36);
        if (ui_.Button({narrow ? x : at + speeds + S(12), y, strobe, S(28)}, L"Strobe", scene_.strobe && scene_.Fast(), scene_.Fast())) scene_.strobe = !scene_.strobe;
        along_ = ui_.Choice({r.Right() - S(16) - way, y, way, S(28)}, {L"By source", L"Along the pipes"}, along_) != 0;
        y += S(36);
        scene_.show = ui_.Choice({x, y, w, S(26)}, {scene::kShowName, scene::kShowName + scene::kShowCount}, scene_.show);
        y += S(34);
        const Rect graph{x, y, w, r.Bottom() - S(8) - y};
        if (along_) PipeGraph(graph); else Scope(graph);
    }
    // The pressure each source sends out, as the air of the scene gets it: over the last moments, or, when they fly past,
    // over one engine cycle by crank angle.
    void Scope(Rect r)
    {
        const float name = S(84), row = r.h / scene::kTraces, left = r.x + name, w = r.w - name;
        constexpr int length = scene::Waves::kTraceLength;
        const int shown = scene_.traceCycle ? scene::CycleMap::kSteps + 1 : 700;
        for (int t = 0; t < scene::kTraces; ++t) {
            const float middle = r.y + row * (t + 0.5f);
            const bool ears = t == scene::kMicTrace, none = ears && !scene_.micInside;
            ui_.fonts.small.Draw(r.x, middle - ui_.fonts.small.Height() / 2.0f, kTraces[t].name, none ? look::faint : look::dim);
            gl::Fill({left, std::round(middle), w, 1}, look::line);
            if ((int)scene_.trace[t].size() < shown) continue;
            if (none) {
                if (scene_.Playing()) ui_.Small(left + S(8), middle - ui_.fonts.small.Height() / 2.0f, scene_.mic ? L"Beyond the simulated air" : L"In the cabin", look::faint);
                continue;
            }
            float most = scene_.traceRef[t];
            if (scene_.traceCycle) { most = 1e-6f; for (float v : scene_.trace[t]) most = std::max(most, std::fabs(v)); }
            const float scale = row * 0.46f / most;
            gl::Set(Hex(kTraces[t].color));
            glLineWidth(std::max(1.0f, 1.3f * ui_.scale));
            glBegin(GL_LINE_STRIP);
            for (int i = 0; i < shown; ++i)
                glVertex2f(left + w * i / (shown - 1), middle - scale * scene_.trace[t][scene_.traceCycle ? i : (scene_.traceAt + length - shown + i) % length]);
            glEnd();
        }
        if (scene_.traceCycle && scene_.Playing()) gl::Fill({left + w * (float)(scene_.Crank() / 720), r.y, 1, r.h}, Hex(0xE9EEF5, 0.5f));
    }
    // The pressure along the way of the gas: from the intake's mouth through a cylinder to the tailpipe.
    void PipeGraph(Rect r)
    {
        const int cylinders = loaded_ ? base_.cylinders() : 0;
        const float name = S(84), left = r.x + name, w = r.w - name, middle = r.y + r.h * 0.5f, half = r.h * 0.40f;
        gl::Fill({left, std::round(middle), w, 1}, look::line);
        const int first = scene_.Exhausting();
        double lo = 0, hi = 0;
        std::vector<std::vector<scene::Scene::Reading>> ways;
        for (int c = 0; c < cylinders; ++c) {
            ways.push_back(scene_.Along(c));
            if (!ways.back().empty()) { lo = std::min<double>(lo, ways.back().front().metres); hi = std::max<double>(hi, ways.back().back().metres); }
        }
        if (hi - lo < 0.1) { ui_.Small(left + S(8), r.y, L"Waiting for the engine", look::faint); return; }
        // Half the width to each side: the short intake is as interesting as the long exhaust.
        const float valves = left + w * 0.38f;
        const auto across = [&](double m) { return m < 0 ? valves - (valves - left) * (float)(m / lo) : valves + (left + w - valves) * (float)(m / hi); };
        ui_.Small(r.x, r.y + S(2), L"Intake", Hex(0x4FD6B8));
        ui_.Small(r.x, r.y + S(20), L"Exhaust", Hex(0xFF8F4A));
        ui_.Small(r.x, r.y + S(38), Format(L"Cylinder %d", first + 1), look::ink);
        const bool levels = scene_.Levels();
        for (int k = 0; k < cylinders; ++k) {
            const int c = (first + 1 + k) % cylinders;   // the one at work last, on top
            const bool lead = c == first;
            for (int side = 0; side < 2; ++side) {
                gl::Set(Hex(side ? 0xFF8F4A : 0x4FD6B8, lead ? 1.0f : 0.25f));
                glLineWidth(std::max(1.0f, (lead ? 2.0f : 1.0f) * ui_.scale));
                for (int mirror = 0; mirror < (levels ? 2 : 1); ++mirror) {   // a level swings both ways
                    glBegin(GL_LINE_STRIP);
                    for (const auto& p : ways[c]) if ((p.metres > 0 || (p.metres == 0 && side)) == (side == 1)) glVertex2f(across(p.metres), middle - (mirror ? -1 : 1) * half * std::clamp(p.value * 0.8f, -1.2f, 1.2f));
                    glEnd();
                }
            }
            if (lead) for (const auto& p : ways[c]) if (p.joint) gl::Fill({across(p.metres), middle - S(4), 1, S(8)}, look::faint);
        }
        gl::Fill({valves, r.y, 1, r.h}, look::dim);
        const float foot = r.Bottom() - ui_.fonts.small.Height();
        const wstring mouth = Format(L"Mouth, %.1f m", -lo), tail = Format(L"Tailpipe, %.1f m", hi);
        ui_.Small(left + S(4), foot, mouth, look::faint);
        ui_.Small(valves + S(6), foot, L"Valves", look::faint);
        ui_.Small(left + w - ui_.fonts.small.Width(tail) - S(4), foot, tail, look::faint);
    }

    void Overlay(Rect v, double now)
    {
        float x = v.x + S(20), y = v.y + S(12);
        const Color shade = Hex(0x0C1118, 0.72f);   // behind the writing: the waves can be as bright as it is
        gl::Round({v.x + S(10), v.y + S(8), S(214), S(base_.turbo ? 122 : 103)}, S(6), shade);
        const wstring rpm = Format(L"%.0f", status_.rpm);
        ui_.fonts.big.Draw(x, y, rpm, look::ink);
        const float after = x + std::max(ui_.fonts.big.Width(rpm), ui_.fonts.big.Width(L"0000")) + S(10);
        ui_.Text(after, y + S(9), L"rpm", look::dim);
        ui_.Text(after, y + S(26), Format(L"%ls, %.0f km/h", GearName((int)gear_), speed_), look::dim);
        y += S(56);
        const auto bar = [&](const wchar_t* name, float share, Color c) {
            ui_.Small(x, y, name);
            gl::Round({x + S(56), y + S(6), S(120), S(5)}, S(2), look::raised);
            gl::Round({x + S(56), y + S(6), std::max(S(120) * std::clamp(share, 0.0f, 1.0f), 1.0f), S(5)}, S(2), c);
            y += S(19);
        };
        bar(L"Throttle", status_.throttle, look::accent);
        if (base_.turbo) bar(L"Boost", status_.boost, Hex(0xB795FF));
        bar(L"Output", (output_ + 50) / 50, output_ > -3 ? look::warn : Hex(0x4FD6B8));
        if (status_.limiter || status_.als) ui_.Small(x, y, status_.limiter ? L"Rev limiter" : L"Anti-lag", look::warn);

        // Views and layers.
        struct View { const wchar_t* name; double yaw, pitch, distance; };
        static constexpr View views[] = {{L"Corner", 2.35, 0.42, 7.4}, {L"Side", -scene::kPi / 2, 0.12, 7.6}, {L"Front", 0.0, 0.16, 6.6}, {L"Rear", scene::kPi, 0.18, 6.6}, {L"Above", scene::kPi / 2 + 1e-3, 1.54, 9.2}, {L"Engine", 0.9, 0.45, 2.0}};
        constexpr int across = 6;
        const float b = S(62), gap = S(6);
        float bx = v.Right() - S(16) - across * b - (across - 1) * gap;
        for (const View& view : views) {
            if (ui_.Button({bx, v.y + S(14), b, S(26)}, view.name)) scene_.View(view.yaw, view.pitch, view.distance, &view == &views[across - 1]);
            bx += b + gap;
        }
        bx = v.Right() - S(16) - 5 * b - 4 * gap;
        const std::pair<const wchar_t*, bool*> layers[] = {{L"Body", &scene_.body}, {L"Road", &scene_.ground}, {L"Slice", &scene_.slice}, {L"Parts", &scene_.engine}, {L"Names", &scene_.names}};
        for (const auto& [name, on] : layers) {
            if (ui_.Button({bx, v.y + S(46), b, S(26)}, name, *on)) *on = !*on;
            bx += b + gap;
        }
        bx = v.Right() - S(16) - 2 * (S(96) + gap) + gap;
        if (ui_.Button({bx, v.y + S(78), S(96), S(26)}, L"Picture (F12)")) picture_ = true;
        if (ui_.Button({bx + S(96) + gap, v.y + S(78), S(96), S(26)}, recording_ ? L"Stop, save" : L"Record", recording_)) Record();

        // What the colours mean, and how time goes.
        const float foot = v.Bottom() - S(28), gauge = S(120);
        const wstring scale = v.w > S(720) ? scene_.Levels() ? L"quiet to loud" : L"low to high pressure" : L"";
        gl::Round({v.x + S(10), foot - S(4), gauge + S(20) + (scale.empty() ? 0 : S(10) + ui_.fonts.small.Width(scale)), S(24)}, S(6), shade);
        glBegin(GL_QUAD_STRIP);
        for (int i = 0; i <= 24; ++i) {
            gl::Set(scene_.Levels() ? scene::LevelColor(i / 24.0) : scene::PressureColor(i / 12.0 - 1));
            glVertex2f(v.x + S(20) + gauge * i / 24, foot + S(4)); glVertex2f(v.x + S(20) + gauge * i / 24, foot + S(12));
        }
        glEnd();
        ui_.Small(v.x + S(20) + gauge + S(10), foot, scale);
        if (scene_.Playing()) {
            const wstring lower = heard_.rate > 0.97 || paused_ ? L"" : Format(L", sound %.1f octaves lower", -std::log2(std::max(heard_.rate, 1e-4)));
            const wstring s = (paused_ ? L"Paused" : heard_.rate > 0.97 ? L"Real time" : Format(L"%.3g times slower", 1 / std::max(heard_.rate, 1e-4))) + lower +
                              (scene_.Fast() && scene_.strobe ? L", strobe" : L"") + Format(L", crank %.0f\u00B0", scene_.Crank()) + (scene_.Behind() ? L", picture late" : L"");
            const float w = ui_.fonts.small.Width(s);
            gl::Round({v.Right() - S(30) - w, foot - S(4), w + S(20), S(24)}, S(6), shade);
            ui_.Small(v.Right() - S(20) - w, foot, s);
        } else {
            const wstring s = !loaded_ ? L"Loading the car" : scene_.Drawable() ? L"Starting the engine" : L"This car has no drawn pipes";
            ui_.Text(v.x + (v.w - ui_.fonts.body.Width(s)) / 2, v.y + v.h / 2, s, look::dim);
        }

        const bool sound = opening_.wait_for(std::chrono::seconds(0)) != std::future_status::ready || audio_.healthy();
        const wstring& text = !problem_.empty() ? problem_ : now < noticeUntil_ ? notice_ : L"";
        const wstring said = !text.empty() ? text : !sound ? L"No sound: " + Wide(audio_.status()) : L"";
        if (!said.empty()) {
            const wstring s = ui_.Fit(said, v.w - S(80), ui_.fonts.body);
            const float w = ui_.fonts.body.Width(s) + S(28);
            const Rect box{v.x + (v.w - w) / 2, foot - S(46), w, S(32)};
            gl::Round(box, S(8), Hex(0x1E2834, 0.96f));
            ui_.fonts.body.Draw(box.x + S(14), ui::Ui::Middle(box, ui_.fonts.body), s, !problem_.empty() || !sound || warning_ ? look::warn : look::ink);
        }
    }

    // The scene under the mouse: turn, move, zoom, and carry the microphone.
    void Mouse(Rect v)
    {
        const auto& in = ui_.in;
        scene::Camera& c = scene_.camera;
        const bool over = v.Has(in.x, in.y) && !ui_.busy;
        float mx = 0, my = 0;
        const bool near_ = scene_.micShown && scene_.mic && scene_.OnScreen(*scene_.mic, mx, my) && std::hypot(mx - in.x, my - in.y) < S(20);
        scene_.micHot = grab_ == kMicMove || (over && near_ && grab_ == kNothing);
        if (over && in.wheel != 0) c.distance = std::clamp(c.distance * std::pow(0.88, in.wheel), 1.2, 30.0);
        if (over && in.twice) c = {};
        if (over && in.pressed) {
            grab_ = panning_ ? kPan : near_ ? kMicMove : kOrbit;
            Vec3 at;
            if (grab_ == kMicMove) {
                if (listener_ != kMic) { mic_ = Inside(*scene_.mic); SetListener(kMic); }   // a camera's place taken over
                micOff_[0] = micOff_[1] = 0;
                if (scene_.OnPlane(in.x, in.y, mic_.z, at)) { micOff_[0] = mic_.x - at.x; micOff_[1] = mic_.y - at.y; }
            }
        }
        const double dx = in.x - grabX_, dy = in.y - grabY_;
        if (in.down && !in.pressed && (dx != 0 || dy != 0)) {
            if (grab_ == kOrbit) {
                c.yaw -= dx * 0.006;
                c.pitch = std::clamp(c.pitch + dy * 0.006, -0.02, 1.55);
            } else if (grab_ == kPan) {
                const double k = 2 * 0.3640 * c.distance / v.h;
                const Vec3 right{-std::sin(c.yaw), std::cos(c.yaw), 0}, up{-std::cos(c.yaw) * std::sin(c.pitch), -std::sin(c.yaw) * std::sin(c.pitch), std::cos(c.pitch)};
                c.target = c.target + right * (-dx * k) + up * (dy * k);
            } else if (grab_ == kMicMove) {
                Vec3 at;
                if (GetKeyState(VK_SHIFT) < 0) mic_ = Inside(mic_ + Vec3{0, 0, -dy * 2 * 0.3640 * (mic_ - c.Eye()).Norm() / v.h});
                else if (scene_.OnPlane(in.x, in.y, mic_.z, at)) mic_ = Inside({at.x + micOff_[0], at.y + micOff_[1], mic_.z});
            }
        }
        if (!in.down) grab_ = kNothing;
        grabX_ = in.x; grabY_ = in.y;
    }
};

inline App* g_app = nullptr;

inline LRESULT CALLBACK WindowProc(HWND h, UINT msg, WPARAM wp, LPARAM lp)
{
    if (!g_app) return DefWindowProcW(h, msg, wp, lp);
    ui::Input& in = g_app->In();
    switch (msg) {
    case WM_ERASEBKGND: return 1;
    case WM_PAINT: ValidateRect(h, nullptr); return 0;
    case WM_MOUSEMOVE: in.x = (float)GET_X_LPARAM(lp); in.y = (float)GET_Y_LPARAM(lp); return 0;
    case WM_LBUTTONDBLCLK: case WM_LBUTTONDOWN: case WM_RBUTTONDOWN: case WM_MBUTTONDOWN:
        in.x = (float)GET_X_LPARAM(lp); in.y = (float)GET_Y_LPARAM(lp);
        in.down = in.pressed = true; in.twice = msg == WM_LBUTTONDBLCLK;
        g_app->PanWith(msg == WM_RBUTTONDOWN || msg == WM_MBUTTONDOWN);
        SetCapture(h);
        return 0;
    case WM_LBUTTONUP: case WM_RBUTTONUP: case WM_MBUTTONUP:
        in.x = (float)GET_X_LPARAM(lp); in.y = (float)GET_Y_LPARAM(lp);
        in.down = false; in.released = true;
        ReleaseCapture();
        return 0;
    case WM_CAPTURECHANGED: if ((HWND)lp != h) in.down = false; return 0;
    case WM_MOUSEWHEEL: in.wheel += GET_WHEEL_DELTA_WPARAM(wp) / (float)WHEEL_DELTA; return 0;
    case WM_KEYDOWN: if (!(lp & (1L << 30)) || wp == VK_LEFT || wp == VK_RIGHT || wp == VK_UP || wp == VK_DOWN || wp == VK_OEM_PERIOD) g_app->Key((int)wp, GetKeyState(VK_SHIFT) < 0); return 0;
    case WM_DPICHANGED: {
        const RECT* r = (const RECT*)lp;
        SetWindowPos(h, nullptr, r->left, r->top, r->right - r->left, r->bottom - r->top, SWP_NOZORDER | SWP_NOACTIVATE);
        g_app->SetScale(HIWORD(wp) / 96.0f);
        return 0;
    }
    case WM_GETMINMAXINFO: {   // room for the three columns, on a screen that has it
        const float scale = g_app->Scale();
        ((MINMAXINFO*)lp)->ptMinTrackSize = {std::min((LONG)(1180 * scale), (LONG)GetSystemMetrics(SM_CXMAXIMIZED)), std::min((LONG)(660 * scale), (LONG)GetSystemMetrics(SM_CYMAXIMIZED))};
        return 0;
    }
    // Dragging the window's frame keeps its own message loop: a timer goes on drawing.
    case WM_ENTERSIZEMOVE: case WM_ENTERMENULOOP: SetTimer(h, 1, 15, nullptr); return 0;
    case WM_EXITSIZEMOVE: case WM_EXITMENULOOP: KillTimer(h, 1); return 0;
    case WM_TIMER: g_app->Frame(); return 0;
    case WM_DESTROY: PostQuitMessage(0); return 0;
    }
    return DefWindowProcW(h, msg, wp, lp);
}

inline int Run(HINSTANCE instance, int show, const Options& options)
{
    if (auto aware = (BOOL(WINAPI*)(HANDLE))GetProcAddress(GetModuleHandleW(L"user32.dll"), "SetProcessDpiAwarenessContext")) aware((HANDLE)-4);
    UINT dpi = 96;
    if (auto get = (UINT(WINAPI*)())GetProcAddress(GetModuleHandleW(L"user32.dll"), "GetDpiForSystem")) dpi = get();
    WNDCLASSEXW wc = { sizeof wc };
    wc.style = CS_OWNDC | CS_DBLCLKS;
    wc.lpfnWndProc = WindowProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    // Icon 1 of Tester.rc, each at the size Windows shows it: the taskbar and the title bar.
    wc.hIcon = (HICON)LoadImageW(instance, MAKEINTRESOURCEW(1), IMAGE_ICON, GetSystemMetrics(SM_CXICON), GetSystemMetrics(SM_CYICON), LR_DEFAULTCOLOR);
    wc.hIconSm = (HICON)LoadImageW(instance, MAKEINTRESOURCEW(1), IMAGE_ICON, GetSystemMetrics(SM_CXSMICON), GetSystemMetrics(SM_CYSMICON), LR_DEFAULTCOLOR);
    wc.lpszClassName = L"EngineSynth";
    RegisterClassExW(&wc);
    RECT work;
    SystemParametersInfoW(SPI_GETWORKAREA, 0, &work, 0);
    const int w = std::min<int>(1480 * dpi / 96, work.right - work.left), h = std::min<int>(940 * dpi / 96, work.bottom - work.top);
    HWND window = CreateWindowW(wc.lpszClassName, L"Engine Synth", WS_OVERLAPPEDWINDOW, work.left + (work.right - work.left - w) / 2,
                                work.top + (work.bottom - work.top - h) / 2, w, h, nullptr, nullptr, instance, nullptr);
    if (!window) return 1;
    int result = 0;
    {
        App app(window, options);
        app.SetScale(dpi / 96.0f);
        g_app = &app;
        if (!app.Start()) {
            MessageBoxW(window, L"Engine Synth needs OpenGL, which this graphics driver does not offer.", L"Engine Synth", MB_ICONERROR);
            result = 1;
        } else {
            ShowWindow(window, show);
            for (bool run = true; run;) {
                MSG m;
                while (PeekMessageW(&m, nullptr, 0, 0, PM_REMOVE)) {
                    if (m.message == WM_QUIT) { run = false; break; }
                    TranslateMessage(&m);
                    DispatchMessageW(&m);
                }
                if (run) app.Frame();
            }
        }
        g_app = nullptr;
    }
    return result;
}

} // namespace app
