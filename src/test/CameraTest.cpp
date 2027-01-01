// Checks the pure camera and replay code (src\core\Camera.h) on synthetic frames: what the plugin feeds it from RBR's
// memory and the tester from its camera fixtures. The memory offsets and RBR's real matrix conventions are not
// checked here (they need a running game: docs/sims/rbr.md, "Not yet verified in the game").
// Built and run by build.ps1; exits 1 if a check fails.
#include "../core/Camera.h"

#include <cmath>
#include <cstdio>
#include <string>

using namespace es;

namespace {
int g_fail = 0;
void Check(bool ok, const char* what, const char* fmt = "", double a = 0, double b = 0)
{
    std::printf("%s  %s", ok ? "PASS" : "FAIL", what);
    if (*fmt) { std::printf(": "); std::printf(fmt, a, b); }
    std::printf("\n");
    if (!ok) ++g_fail;
}

const char* kHeader = "audio_s,sim_s,role,car_x,car_y,car_z,car_qx,car_qy,car_qz,car_qw,mic_x,mic_y,mic_z,mic_qx,mic_qy,mic_qz,mic_qw,cut_id,seek_id\n";

void Rotations()
{
    // RBR's car rows: left, backwards, up. A car heading along world +y (yaw 90 deg left).
    const float rows[9] = {-1, 0, 0,   0, -1, 0,   0, 0, 1};   // left = -x, back = -y, up = +z
    Quat q;
    std::string why;
    bool ok = PoseFromRows(rows, {1, -1}, {0, 1}, {2, 1}, q, &why);
    Vec3 f = q.Forward(), l = q.Left();
    Check(ok && std::fabs(f.y - 1) < 1e-6 && std::fabs(l.x + 1) < 1e-6, "car rows: forward +y, left -x (yaw 90 deg)", "fwd.y %.3f left.x %.3f", f.y, l.x);
    const float mirrored[9] = {1, 0, 0,   0, -1, 0,   0, 0, 1};   // left = +x with forward +y: left-handed
    Check(!PoseFromRows(mirrored, {1, -1}, {0, 1}, {2, 1}, q, &why), "left-handed rows refused");
    const float skew[9] = {-1, 0.3f, 0,   0, -1, 0,   0, 0, 1};
    Check(!PoseFromRows(skew, {1, -1}, {0, 1}, {2, 1}, q, &why), "non-orthogonal / non-unit rows refused");
    const float nan[9] = {NAN, 0, 0,   0, -1, 0,   0, 0, 1};
    Check(!PoseFromRows(nan, {1, -1}, {0, 1}, {2, 1}, q, &why), "non-finite rows refused");
    // A camera looking left of the car (world -x for a car heading +y), roll unknown: its left must point backwards.
    Quat cam;
    ok = OrientationFromLook({-1, 0, 0}, {0, 0, 1}, cam);
    Vec3 cl = cam.Left();
    Check(ok && std::fabs(cl.y + 1) < 1e-6, "camera from its look axis: looking left of the car, its left is the car's back", "left.y %.3f", cl.y);
    Check(!OrientationFromLook({0, 0, 1}, {0, 0, 1}, cam), "looking straight up has no orientation without roll");
    const Vec3 bankedUp(0, -0.6, 0.8);
    Check(CameraOrientationFromLook(ListenerRole::Exterior, {1, 0, 0}, bankedUp, cam) &&
          (cam.Up() - Vec3(0, 0, 1)).Norm() < 1e-6, "fixed trackside receiver stays upright while the car banks");
    Check(CameraOrientationFromLook(ListenerRole::Bonnet, {1, 0, 0}, bankedUp, cam) &&
          (cam.Up() - bankedUp).Norm() < 1e-6, "bonnet receiver banks with the car");
    // Car-local transform round trip.
    Pose car; car.p = {100, 50, 2}; car.q = Quat::Yaw(0.7);
    Vec3 w = car.ToWorld({-2.1, 0.3, 0.3}), back = car.ToLocal(w);
    Check((back - Vec3(-2.1, 0.3, 0.3)).Norm() < 1e-9, "pose: local -> world -> local");
}

void Roles()
{
    Check(RoleForCameraType(5) == ListenerRole::Driver && RoleForCameraType(6) == ListenerRole::Backseat &&
          RoleForCameraType(3) == ListenerRole::Bumper && RoleForCameraType(4) == ListenerRole::Bonnet &&
          RoleForCameraType(1) == ListenerRole::Exterior && RoleForCameraType(7) == ListenerRole::Exterior &&
          RoleForCameraType(-1) == ListenerRole::Unknown, "camera types: 5 driver, 6 backseat, 3 bumper, 4 bonnet, others exterior");
}

void ReplayHelmet()
{
    ReplayCameraRole camera;
    CutDetector cuts;
    Pose car, mic, used;
    mic.p = {32.07, -4.53, 1.19};
    auto update = [&](double now, const Pose* pose, bool replay = true, int type = 1) {
        return camera.Update(now, type, replay, car, pose);
    };
    Check(update(0, &mic) == ListenerRole::Exterior, "replay type 1 trackside camera is exterior");
    mic.p = {-0.46, 0.31, 1.10};  // Driver's-head coordinates recorded in the RSF Yaris replay.
    const auto exterior = update(0.01, &mic);
    cuts.Update(0.01, 1, true, mic, used, exterior);
    const auto before = cuts.Generation();
    car.p.x = 0.6;
    const auto passing = update(0.07, &mic);
    Check(exterior == ListenerRole::Exterior && passing == ListenerRole::Exterior,
          "a fixed camera passing through the cabin stays exterior");
    mic.p = car.ToWorld({-0.46, 0.31, 1.10});
    const auto candidate = update(0.08, &mic);
    car.p.x = 1.6;
    mic.p = car.ToWorld({-0.46, 0.31, 1.10});
    const auto carried = update(0.14, &mic);
    car.p.x = 2.3;
    mic.p = car.ToWorld({-0.46, 0.31, 1.10});
    const auto helmet = update(0.19, &mic);
    cuts.Update(0.19, 1, true, mic, used, helmet);
    Check(candidate == ListenerRole::Exterior && carried == ListenerRole::Exterior && helmet == ListenerRole::Driver &&
          cuts.Generation() == before + 1, "co-moving helmet selects driver and cuts even though the camera type stays 1");
    Check(update(0.22, nullptr) == ListenerRole::Driver, "a missing pose briefly holds the helmet role");
    mic.p = car.ToWorld({-0.85, 0.31, 1.10});
    const auto skew = update(0.23, &mic);
    mic.p = car.ToWorld({-0.46, 0.31, 1.10});
    Check(skew == ListenerRole::Driver && update(0.24, &mic) == ListenerRole::Driver,
          "a single mismatched car and camera poll keeps the helmet role");
    mic.p = car.ToWorld({-5.3, 0, 0.55});
    update(0.25, &mic);
    Check(update(0.30, &mic) == ListenerRole::Exterior, "same-type switch away from the helmet restores exterior");
    mic.p = car.ToWorld({-0.46, -0.31, 1.10});
    update(0.31, &mic);
    update(0.37, &mic);
    Check(update(0.43, &mic) == ListenerRole::Driver, "a right-hand-drive helmet selects driver");
    Check(update(0.55, nullptr) == ListenerRole::Exterior, "the helmet role expires after tracking is lost");
    Check(update(0.56, &mic, false) == ListenerRole::Exterior && update(0.57, &mic, true, 5) == ListenerRole::Driver,
          "regular chase and cockpit retain their explicit roles");
}

void Track()
{
    CameraTrack t;
    std::string err;
    std::string text = std::string(kHeader) +
        "0,0,exterior,0,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n"
        "1,1,exterior,10,0,0,0,0,0,1,4,0,1.4,0,0,0,1,0,0\n"
        "1,1,driver,10,0,0,0,0,0,1,10,0.38,1,0,0,0,1,1,0\n"   // a cut at t = 1
        "2,2,driver,20,0,0,0,0,0,1,20,0.38,1,0,0,0,1,1,0\n"
        "2.5,0.5,driver,0,0,0,0,0,0,1,0,0.38,1,0,0,0,1,1,1\n"; // a seek at 2.5
    bool ok = t.Parse(text, err);
    Check(ok && t.Rows().size() == 5, "camera track parses");
    CameraFrame f = t.At(0.5);
    Check(std::fabs(f.car.p.x - 5) < 1e-9 && std::fabs(f.mic.p.x + 1) < 1e-9 && f.role == ListenerRole::Exterior,
          "poses interpolate within a cut", "car x %.2f mic x %.2f", f.car.p.x, f.mic.p.x);
    f = t.At(1.5);
    Check(f.role == ListenerRole::Driver && f.cutId == 1 && std::fabs(f.mic.p.x - 15) < 1e-9, "role and cut take effect at their row");
    uint32_t seek = 0;
    f = t.At(2.25, &seek);
    Check(seek == 0 && std::fabs(f.car.p.x - 20) < 1e-9, "nothing interpolates across a seek", "car x %.2f (want 20)", f.car.p.x);
    Check(std::fabs(t.NextEvent(0, 3) - 1) < 1e-9 && std::fabs(t.NextEvent(1, 3) - 2.5) < 1e-9, "events: the cut, then the seek");

    struct Bad { const char* body; const char* what; };
    const Bad bad[] = {
        {"0,0,exterior,0,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n1,0,exterior,nan,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n", "a non-finite value"},
        {"1,0,exterior,0,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n0.5,0,exterior,0,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n", "audio_s decreasing"},
        {"0,0,exterior,0,0,0,0,0,0,2,-6,0,1.4,0,0,0,1,0,0\n", "a rotation that is not a unit quaternion"},
        {"0,0,chase,0,0,0,0,0,0,1,-6,0,1.4,0,0,0,1,0,0\n", "an unknown role"},
    };
    for (const Bad& b : bad) {
        CameraTrack u;
        std::string e;
        bool refused = !u.Parse(std::string(kHeader) + b.body, e);
        std::string what = std::string("camera track refuses ") + b.what + " (" + e + ")";
        Check(refused && e.find("line ") != std::string::npos, what.c_str());
    }
    CameraTrack u;
    int paused = 0;
    t.At(0.5, nullptr, &paused);
    Check(paused == -1, "older tracks retain the clock-based pause fallback");
    std::string pauseTrack(kHeader);
    pauseTrack.pop_back();
    pauseTrack += ",paused\n0,0,driver,0,0,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0\n"
                  "1,0,driver,0,0,0,0,0,0,1,0,0,0,0,0,0,1,0,0,1\n"
                  "2,0,driver,0,0,0,0,0,0,1,0,0,0,0,0,0,1,0,0,0\n";
    Check(u.Parse(pauseTrack, err), "recorded pause column parses");
    for (int i = 0; i < 3; ++i) {
        u.At(i + 0.5, nullptr, &paused);
        Check(paused == (i == 1), "recorded pause held until the next transition");
    }
    Check(u.NextEvent(0, 3) == 1 && u.NextEvent(1, 3) == 2, "pause and resume split render blocks");
    Check(!u.Parse("audio_s,role\n0,driver\n", err) && err.find("missing column") != std::string::npos, "camera track refuses missing columns");
}

void History()
{
    PoseHistory h;
    h.Init(64);
    for (int i = 0; i <= 10; ++i) {
        CameraFrame f;
        f.valid = true; f.audioTime = 0.1 * i;
        f.car.p = {10.0 * i, 0, 0};
        f.mic.p = i < 5 ? Vec3(10.0 * i - 6, 0, 1.4) : Vec3(100, 20, 3);   // a cut at frame 5
        f.cutId = i < 5 ? 0 : 1;
        f.role = ListenerRole::Exterior;
        h.Push(f);
    }
    Pose c = h.Car(0.45);
    Check(std::fabs(c.p.x - 45) < 1e-9, "history: the car interpolates across a cut", "x %.2f", c.p.x);
    uint32_t cut = 9;
    Pose m = h.Mic(0.45, nullptr, &cut);
    Check(std::fabs(m.p.x - 34) < 1e-9 && cut == 0, "history: the mic holds its own segment before the cut", "x %.2f (want 34)", m.p.x);
    m = h.Mic(0.55, nullptr, &cut);
    Check(std::fabs(m.p.x - 100) < 1e-9 && cut == 1, "history: after the cut, the new camera");
    h.Forget(0.75);
    Check(h.Count() == 4 && std::fabs(h.Oldest().audioTime - 0.7) < 1e-9, "history: forgets what is older than needed");
    for (int i = 0; i < 200; ++i) { CameraFrame f; f.audioTime = 2 + i * 0.01; h.Push(f); }
    Check(h.Count() == 64, "history: bounded");
}

void Cuts()
{
    CutDetector d;
    Pose p, out;
    // Moving at 30 m/s, 100 Hz polls: no cut.
    int gens = 0;
    for (int i = 0; i < 100; ++i) { p.p = {0.3 * i, 0, 1}; d.Update(0.01 * i, 1, true, p, out); }
    gens = (int)d.Generation();
    Check(gens == 1, "cut detector: a moving camera is one generation", "%.0f", gens);
    // A single missing read holds; a long gap drops to the fallback.
    bool held = d.Update(1.0, 1, false, p, out);
    bool lost = !d.Update(1.2, 1, false, p, out);
    Check(held && lost, "cut detector: one missing read holds, a long gap does not");
    p.p = {30.3, 0, 1};
    d.Update(1.21, 1, true, p, out);
    p.p = {30.6, 0, 1};
    d.Update(1.22, 1, true, p, out);
    p.p = {200, 50, 4};   // a trackside camera somewhere else, same type
    d.Update(1.23, 1, true, p, out);
    Check(d.Generation() == 3, "cut detector: a jump is a cut, and losing the pose then finding it again is one", "%.0f", d.Generation());
    p.p = {200, 50, 4};
    d.Update(1.24, 7, true, p, out);
    Check(d.Generation() == 4, "cut detector: a camera type change at the same place is a cut");
}

void Replay()
{
    Drivetrain dt;
    auto run = [&](int polls, ReplayEstimate& last) {
        ReplayEstimator e;
        e.SetDrivetrain(dt);
        e.Reset();
        double wall = 0;
        for (int fr = 0; fr < 120; ++fr) {   // 60 Hz replay frames
            ReplayRaw r;
            r.simTime = fr / 60.0f;
            r.speedKph = 60 + fr * 0.03f; r.rpm = 3600 + fr * 1.0f; r.gear = 4; r.carSlot = 2;
            for (int k = 0; k < polls; ++k) { r.wall = wall; wall += 1.0 / 60 / polls; last = e.Update(r); }
        }
    };
    ReplayEstimate once, ten;
    run(1, once);
    run(10, ten);
    Check(once.throttle == ten.throttle && once.throttle > 0.05f && once.throttle < 0.95f && once.seekId == ten.seekId, "replay: polling each frame ten times = once", "%.6f vs %.6f", once.throttle, ten.throttle);
    Check(once.throttleConf > 0 && once.throttleConf < 1 && std::string(once.branch) == "coupled", "replay: no pedals -> coupled estimate, not certain");

    ReplayEstimator e;
    e.SetDrivetrain(dt);
    e.Reset();
    ReplayRaw r;
    r.carSlot = 1; r.gear = 4; r.rpm = 5000; r.speedKph = 80; r.pedalsRead = true; r.throttle = 0.7f;
    uint32_t s0 = 0;
    for (int i = 0; i < 10; ++i) { r.wall = i * 0.02; r.simTime = i * 0.02f; s0 = e.Update(r).seekId; }
    Check(e.Last().throttleConf < 1, "replay: a pedal that never moved is not taken");
    r.throttle = 0.9f; r.wall = 0.3; r.simTime = 0.3f; e.Update(r);
    r.wall = 0.32; r.simTime = 0.32f; e.Update(r);
    Check(e.Last().throttleConf == 1 && e.Last().throttle == 0.9f && e.Last().clutchConf == 0, "replay: a moved pedal is taken, held, the untouched clutch unknown");
    r.wall = 0.34; r.simTime = 0.1f; e.Update(r);
    Check(e.Last().seekId == s0 + 1 && e.Last().throttleConf < 1, "replay: the clock going back is a seek, evidence reset");
    r.wall = 0.36; r.simTime = 30.0f; e.Update(r);
    Check(e.Last().seekId == s0 + 2, "replay: a forward jump far past the wall time is a discontinuity");
    for (int i = 0; i < 40; ++i) { r.wall = 0.4 + i * 0.02; e.Update(r); }
    Check(e.Last().paused && !e.Last().fresh, "replay: a clock standing still is a pause");
    r.carSlot = 5; r.wall = 2; r.simTime = 30.02f; e.Update(r);
    Check(e.Last().seekId == s0 + 3, "replay: a car change resets");
    // Neutral, clutch slip.
    ReplayEstimator n;
    n.SetDrivetrain(dt);
    n.Reset();
    r = ReplayRaw(); r.carSlot = 1; r.gear = 1; r.rpm = 6000; r.speedKph = 50;
    for (int i = 0; i < 30; ++i) { r.wall = i / 60.0; r.simTime = i / 60.0f; r.rpm = 3000 + 100.0f * i; n.Update(r); }
    Check(std::string(n.Last().branch) == "neutral" && n.Last().throttle > 0.5f, "replay: neutral free-rev reads as throttle", "%.2f", n.Last().throttle);
    r.gear = 3; r.speedKph = 20; r.rpm = 7000;
    for (int i = 30; i < 40; ++i) { r.wall = i / 60.0; r.simTime = i / 60.0f; n.Update(r); }
    Check(std::string(n.Last().branch) == "slip", "replay: engine far above the road speed is clutch slip");
}

// The same replay, a steady pull in 4th, at the update rates a game runs at, polled at the plugin's 200 Hz: the estimate
// does not depend on the frame rate, and no rate reads as a seek or a pause.
void ReplayRates()
{
    Drivetrain dt;
    const float ratio = dt.ratios[2] * dt.finalDrive / (2 * 3.14159265f * dt.wheelRadius) * 60.0f;   // rpm per m/s in 3rd (gear index 4)
    auto run = [&](double hz, uint32_t& seeks, bool& steady) {
        ReplayEstimator e;
        e.SetDrivetrain(dt);
        e.Reset();
        const uint32_t s0 = e.Last().seekId;
        steady = true;
        ReplayEstimate last;
        for (int p = 0; p < 800; ++p) {   // 4 s of polls, 5 ms apart
            const double wall = p * 0.005, sim = std::floor(wall * hz) / hz;
            const float v = 20.0f + 1.5f * (float)sim;   // m/s
            ReplayRaw r;
            r.wall = wall; r.simTime = (float)sim; r.speedKph = v * 3.6f; r.rpm = v * ratio; r.gear = 4; r.carSlot = 2;
            last = e.Update(r);
            if (p > 0 && (last.paused || !last.fresh)) steady = false;
        }
        seeks = last.seekId - s0;
        return last;
    };
    uint32_t seeks60;
    bool steady60;
    const ReplayEstimate ref = run(60, seeks60, steady60);
    Check(seeks60 == 0 && steady60 && std::string(ref.branch) == "coupled" && ref.throttle > 0.3f && ref.throttle < 1, "replay at 60 Hz: a steady pull reads as coupled driving", "throttle %.3f", ref.throttle);
    for (double hz : {30.0, 144.0}) {
        uint32_t seeks;
        bool steady;
        const ReplayEstimate got = run(hz, seeks, steady);
        char what[64];
        std::snprintf(what, sizeof what, "replay at %.0f Hz: the same estimate, no false seek or pause", hz);
        Check(seeks == 0 && steady && std::string(got.branch) == "coupled" && std::fabs(got.throttle - ref.throttle) < 0.03f, what, "throttle %.3f (60 Hz: %.3f)", got.throttle, ref.throttle);
    }
}

void ReplayGroundSpeed()
{
    ReplayEstimator e;
    ReplayRaw r;
    r.haveCarPosition = true;
    r.speedKph = 0;
    for (int i = 0; i <= 20; ++i) {
        r.wall = i * 0.02;
        r.simTime = (float)(r.wall * 0.5);  // half-speed playback
        r.carPosition.x = 25 * r.simTime;
        e.Update(r);
    }
    Check(std::fabs(e.Last().speedKph - 90) < 0.01, "replay wheel lock: road speed follows body travel in simulation time");
    r.wall += 0.5;
    Check(e.Update(r).paused && std::fabs(e.Last().speedKph - 90) < 0.01, "paused polls preserve replay road speed");
    r.simTime = 0.02f;
    r.carPosition.x = 400;
    r.speedKph = 15;
    Check(e.Update(r).speedKph == 15, "a replay seek discards the earlier position window");
    r.haveCarPosition = false;
    r.speedKph = 42;
    Check(e.Update(r).speedKph == 42, "a missing replay pose uses the speedometer");
}

// A replay opened right after a live drive: the replay's state takes over at once, whatever the telemetry still says, and
// nothing of the drive before it survives into the first frame.
void ReplayAfterLive()
{
    Check(ReplayInputWanted(kGameModeReplay, false), "replay right after live telemetry: replay input at once");
    Check(ReplayInputWanted(kGameModePaused, true), "a replay paused from the game menu stays the replay");
    Check(!ReplayInputWanted(kGameModePaused, false), "a live drive paused from the game menu stays live");
    Check(!ReplayInputWanted(1, true) && !ReplayInputWanted(1, false), "out of the replay: back to telemetry");

    // The plugin resets the estimator when the mode turns to replay. The last replay ended flat out in another car.
    Drivetrain dt;
    ReplayEstimator e;
    e.SetDrivetrain(dt);
    e.Reset();
    ReplayRaw r;
    r.carSlot = 3; r.gear = 5; r.speedKph = 150; r.rpm = 7000; r.pedalsRead = true; r.throttle = 0.5f;
    for (int i = 0; i < 40; ++i) { r.wall = i / 60.0; r.simTime = i / 60.0f; r.throttle = i % 2 ? 1.0f : 0.5f; r.rpm = 6000 + 25.0f * i; e.Update(r); }
    Check(e.Last().throttleConf == 1, "replay after live: the earlier replay had its pedal established");
    const uint32_t before = e.Last().seekId;
    e.Reset();
    ReplayRaw f;
    f.wall = 5; f.simTime = 0.5f; f.carSlot = 7; f.gear = 3; f.speedKph = 40; f.rpm = 3000; f.pedalsRead = true; f.throttle = 0.9f;
    const ReplayEstimate first = e.Update(f);
    Check(first.seekId == before + 1 && first.rpm == 3000 && first.gear == 3 && first.fresh, "replay after live: the first frame is the new car's, as one seek", "%.0f rpm", first.rpm);
    Check(first.throttle == 0 && first.throttleConf == 0 && first.clutchConf == 0 && std::string(first.branch) == "init",
          "replay after live: the first frame only initialises (no throttle, no confidence)", "throttle %.2f, confidence %.2f", first.throttle, first.throttleConf);
}

void Shift()
{
    Check(!IsForwardUpshift(1, 2) && IsForwardUpshift(2, 3) && !IsForwardUpshift(0, 2) && !IsForwardUpshift(4, 3),
          "flat-shift gate: neutral -> first is not an upshift, 1st -> 2nd is");
}

void ReplayClutchInference()
{
    Drivetrain dt;
    ReplayEstimator e;
    e.SetDrivetrain(dt);
    e.Reset();
    ReplayRaw r;
    r.carSlot = 1; r.pedalsRead = true; r.throttle = 1.0f; r.clutch = 0.0f;
    // Standing launch in 1st gear (RBR gear 2): stationary wheels at 5500 rpm -> clutch disengaged.
    r.gear = 2; r.speedKph = 0.0f; r.rpm = 5500.0f;
    for (int i = 0; i < 15; ++i) { r.wall = i * 0.02; r.simTime = i * 0.02f; r.throttle = (i % 2) ? 1.0f : 0.98f; e.Update(r); }
    Check(e.Last().clutch > 0.8f && e.Last().clutchConf > 0.0f, "replay clutch inference: standing launch in gear disengages clutch", "clutch %.2f", e.Last().clutch);
    // Coupled driving in 3rd (RBR gear 4): clutch relaxes back to 0 and confidence 0.
    r.gear = 4; r.speedKph = 80.0f; r.rpm = 4775.0f; r.throttle = 0.8f;
    for (int i = 15; i < 45; ++i) { r.wall = i * 0.02; r.simTime = i * 0.02f; e.Update(r); }
    Check(e.Last().clutch == 0.0f && e.Last().clutchConf == 0.0f, "replay clutch inference: coupled driving keeps clutch at 0", "clutch %.2f", e.Last().clutch);
    // Moving clutch kick in 3rd: engine jumps far above learned wheel ratio -> clutch inferred.
    r.rpm = 7200.0f;
    for (int i = 45; i < 55; ++i) { r.wall = i * 0.02; r.simTime = i * 0.02f; e.Update(r); }
    Check(e.Last().clutch > 0.8f && e.Last().clutchConf > 0.0f, "replay clutch inference: moving clutch kick inferred", "clutch %.2f", e.Last().clutch);
}

// ReplayFrameClock: 60 Hz replay frames read every ~5.55 ms. A car at 30 m/s: the speed its stamped positions give,
// against the same positions stamped with the reads' own time.
void ReplayFrames()
{
    auto run = [](double fps, double speed, bool stamped, double& worst, double& late, int& repeats) {
        ReplayFrameClock c;
        double wall = 5.0, lastStamp = -1, lastX = 0;
        worst = late = 0; repeats = 0;
        for (int i = 0; i < 3000; ++i) {
            wall += 0.00555 + 0.0003 * ((i * 7919) % 11 - 5) / 5.0;       // Sleep's jitter
            const double sim = std::floor((wall - 5.0) * fps) / fps * speed;   // the frame on screen
            const double t = stamped ? c.Stamp(wall, sim) : wall, x = 30.0 / speed * sim;
            if (t == lastStamp) { ++repeats; continue; }
            if (i > 1000 && lastStamp >= 0) {
                worst = std::max(worst, std::fabs((x - lastX) / (t - lastStamp) - 30.0));
                late = std::max(late, std::fabs(wall - t));
            }
            lastStamp = t; lastX = x;
        }
    };
    double before, after, slow, late, l2;
    int rep, r2;
    run(60, 1, false, before, l2, r2);
    run(60, 1, true, after, late, rep);
    Check(before > 25 && after < 3 && rep > 1500, "replay frames: steady speed from 60 Hz frames read at 180 Hz", "off by up to %.1f m/s by read time, %.2f by the replay clock", before, after);
    Check(late < 0.010, "replay frames: the stamp stays by the wall clock", "%.1f ms", late * 1e3);
    run(60, 0.25, true, slow, l2, r2);
    Check(slow < 3 && l2 < 0.010, "replay frames: slow motion", "off by up to %.2f m/s, %.1f ms", slow, l2 * 1e3);
    ReplayFrameClock c;
    const double a = c.Stamp(1.0, 10.0), b = c.Stamp(1.005, 10.0), p = c.Stamp(1.2, 10.0), q = c.Stamp(1.205, 10.0);
    Check(a == 1.0 && b == a && p == 1.2 && q > p, "replay frames: a repeat keeps its stamp, a pause runs on the wall clock");
    const double s = c.Stamp(1.21, 3.0), h = c.Stamp(1.2101, 60.0);
    Check(s == 1.21 && h > s && h < 1.212, "replay frames: a seek restarts at the read, never backwards");

    PoseHistory hist;
    hist.Init(16);
    CameraFrame f;
    f.valid = true; f.role = ListenerRole::Exterior; f.audioTime = 1; f.car.p = {1, 0, 0};
    hist.Push(f);
    f.car.p = {2, 0, 0};
    hist.Push(f);
    Check(hist.Count() == 1 && hist.Car(1).p.x == 2, "replay frames: the same frame read again replaces its pose");
    f.cutId = 1;
    hist.Push(f);
    Check(hist.Count() == 2, "replay frames: a cut at the same time is kept");
}
}

int main()
{
    ReplayFrames();
    Rotations();
    Roles();
    ReplayHelmet();
    Track();
    History();
    Cuts();
    Replay();
    ReplayRates();
    ReplayGroundSpeed();
    ReplayAfterLive();
    Shift();
    ReplayClutchInference();
    std::printf(g_fail ? "%d camera check(s) failed\n" : "all camera checks passed\n", g_fail);
    return g_fail ? 1 : 0;
}
