// Saves what the plugin hands the synth during a replay, as the two files the tester renders from:
//   <base>_trace.csv    the drive (the positional --trace format)
//   <base>_camera.csv   the camera (the --camera-track format, plus columns the tester ignores: the camera id and the raw
//                       replay values next to what the estimator made of them)
// so the same replay can be rendered again after a change, without the game. Pure code (no game memory): the plugin
// fills a frame per worker poll and SynthTest renders a recording through the tester's own parsers.
#pragma once
#include "Camera.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <mutex>

namespace es {

struct ReplayRecordFrame {
    double wall = 0;            // s, monotonic; the first frame is time 0 in both files
    float simTime = -1;         // the replay's race clock
    // What the engine was given.
    float rpm = 0, throttle = 0, speedKph = 0, clutch = 0, handbrake = 0, coolantC = 85, interior = -1, brake = 0;
    int gear = 1;
    uint32_t seek = 0;          // seek generation
    // The receiver; placed false: no pose this poll, only the drive is written.
    bool placed = false, micFromMount = false;
    ListenerRole role = ListenerRole::Unknown;
    Pose car, mic;
    uint32_t cut = 0;
    // For diagnosis only.
    int cameraType = -1;
    const float* rawCameraRows = nullptr; // nine values for this poll, absent for a held pose
    bool rollValid = false;
    bool paused = false;
    const char* branch = "";    // the estimator's throttle branch (no commas)
    float throttleConf = 0, clutchConf = 0, handbrakeConf = 0;
    float rawRpm = 0, rawKph = 0, rawThrottle = 0, rawBrake = 0, rawHandbrake = 0, rawClutch = 0;
    int carSlot = -1;
};

class ReplayRecorder {
public:
    // Rows at most this often (the worker polls at up to 200 Hz, RBR's frames are slower), events always get a row.
    static constexpr double kMinStepS = 0.01, kFlushS = 1.0;

    ReplayRecorder() = default;
    ReplayRecorder(const ReplayRecorder&) = delete;
    ReplayRecorder& operator=(const ReplayRecorder&) = delete;
    ~ReplayRecorder() { Stop(); }

    // Opens <base>_trace.csv and <base>_camera.csv. header: lines starting with '#', copied to the top of both.
    bool Start(const std::wstring& base, const std::string& header)
    {
        std::lock_guard<std::mutex> g(lock_);
        closeFiles();
        trace_ = _wfopen((base + L"_trace.csv").c_str(), L"w");
        camera_ = _wfopen((base + L"_camera.csv").c_str(), L"w");
        if (!trace_ || !camera_) { closeFiles(); return false; }
        std::fputs(header.c_str(), trace_);
        std::fputs("t,rpm,throttle,gear,speedKph,clutch,interior,handbrake,coolantC,brake\n", trace_);
        std::fputs(header.c_str(), camera_);
        std::fputs("audio_s,sim_s,role,car_x,car_y,car_z,car_qx,car_qy,car_qz,car_qw,mic_x,mic_y,mic_z,mic_qx,mic_qy,mic_qz,mic_qw,cut_id,seek_id,"
                   "mic_from_mount,camera_type,paused,throttle_branch,throttle_conf,clutch_conf,handbrake_conf,"
                   "raw_rpm,raw_kph,raw_throttle,raw_brake,raw_handbrake,raw_clutch,car_slot,pose_status,roll_valid,cam_local_x,cam_local_y,cam_local_z,"
                   "cam_r00,cam_r01,cam_r02,cam_r10,cam_r11,cam_r12,cam_r20,cam_r21,cam_r22\n", camera_);
        started_ = haveCamera_ = false;
        rows_ = 0;
        cameraRows_ = 0;
        duration_ = 0;
        return true;
    }

    void Add(const ReplayRecordFrame& f)
    {
        std::lock_guard<std::mutex> g(lock_);
        if (!trace_) return;
        if (!started_) {
            started_ = true;
            t0_ = lastFlush_ = f.wall;
            seek0_ = f.seek;
            lastT_ = -1;
            lastSeek_ = 0;
        }
        const double t = f.wall - t0_;
        const uint32_t seek = f.seek - seek0_;
        const bool poseOk = f.placed && f.car.p.Finite() && f.mic.p.Finite() && f.car.q.Finite() && f.mic.q.Finite() &&
                            f.car.q.Norm() > 0.5 && f.mic.q.Norm() > 0.5;
        if (poseOk && !haveCamera_) cut0_ = f.cut;
        const uint32_t cut = f.cut - cut0_;
        const bool event = seek != lastSeek_ || (poseOk && (!haveCamera_ || cut != lastCut_ || f.role != lastRole_ || f.paused != lastPaused_));
        if (!event && lastT_ >= 0 && t - lastT_ < kMinStepS) return;
        std::fprintf(trace_, "%.4f,%.1f,%.4f,%d,%.2f,%.4f,%.3f,%.4f,%.1f,%.4f\n", t, f.rpm, f.throttle, f.gear, f.speedKph, f.clutch, f.interior,
                     f.handbrake, f.coolantC, f.brake);
        ++rows_;
        if (poseOk) {
            const Quat cq = f.car.q.Normalized(), mq = f.mic.q.Normalized();
            std::fprintf(camera_,
                         "%.6f,%.4f,%s,%.4f,%.4f,%.4f,%.7f,%.7f,%.7f,%.7f,%.4f,%.4f,%.4f,%.7f,%.7f,%.7f,%.7f,%u,%u,"
                         "%d,%d,%d,%s,%.2f,%.2f,%.2f,%.1f,%.2f,%.4f,%.4f,%.4f,%.4f,%d",
                         t, f.simTime, RoleName(f.role), f.car.p.x, f.car.p.y, f.car.p.z, cq.x, cq.y, cq.z, cq.w, f.mic.p.x, f.mic.p.y,
                         f.mic.p.z, mq.x, mq.y, mq.z, mq.w, cut, seek, f.micFromMount ? 1 : 0, f.cameraType, f.paused ? 1 : 0, f.branch,
                         f.throttleConf, f.clutchConf, f.handbrakeConf, f.rawRpm, f.rawKph, f.rawThrottle, f.rawBrake, f.rawHandbrake,
                         f.rawClutch, f.carSlot);
            const Vec3 local = f.car.ToLocal(f.mic.p);
            std::fprintf(camera_, ",%s,%d,%.4f,%.4f,%.4f", f.rawCameraRows ? "live" : "held",
                         f.rollValid ? 1 : 0, local.x, local.y, local.z);
            for (int i = 0; i < 9; ++i) {
                std::fputc(',', camera_);
                if (f.rawCameraRows) std::fprintf(camera_, "%.7f", f.rawCameraRows[i]);
            }
            std::fputc('\n', camera_);
            ++cameraRows_;
            haveCamera_ = true;
            lastCut_ = cut;
            lastRole_ = f.role;
            lastPaused_ = f.paused;
        }
        lastT_ = t;
        lastSeek_ = seek;
        duration_ = t;
        // RBR never shuts plugins down cleanly: what has been flushed is what survives quitting from a replay.
        if (f.wall - lastFlush_ >= kFlushS) {
            lastFlush_ = f.wall;
            std::fflush(trace_);
            std::fflush(camera_);
        }
    }

    void Stop()
    {
        std::lock_guard<std::mutex> g(lock_);
        closeFiles();
    }

    bool Active() const { std::lock_guard<std::mutex> g(lock_); return trace_ != nullptr; }
    int Rows() const { std::lock_guard<std::mutex> g(lock_); return rows_; }
    int CameraRows() const { std::lock_guard<std::mutex> g(lock_); return cameraRows_; }
    double Duration() const { std::lock_guard<std::mutex> g(lock_); return duration_; }

private:
    mutable std::mutex lock_;
    void closeFiles()
    {
        if (trace_) std::fclose(trace_);
        if (camera_) std::fclose(camera_);
        trace_ = camera_ = nullptr;
    }

    FILE* trace_ = nullptr;
    FILE* camera_ = nullptr;
    bool started_ = false, haveCamera_ = false;
    double t0_ = 0, lastT_ = -1, lastFlush_ = 0, duration_ = 0;
    uint32_t seek0_ = 0, cut0_ = 0, lastSeek_ = 0, lastCut_ = 0;
    ListenerRole lastRole_ = ListenerRole::Unknown;
    bool lastPaused_ = false;
    int rows_ = 0, cameraRows_ = 0;
};

}
