#pragma once

#include "../../synth/Engine.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>

namespace acs {

// Keep in sync with the memory mapping layout in EngineSynthBridge.lua.
struct CspFrame {
    LONG sequence, audioAck;
    LONG enabled, replay, paused, cameraType, role, gear;
    float time, rpm, gas, brake, clutch, handbrake, speed, ground;
    float carPos[3], carForward[3], carUp[3], micPos[3], micForward[3], micUp[3];
    // The equalizer's settings, 1 = 100%. Levels in kSources order.
    float volume, levels[8], highCut, bright;
    // Written back by the synth: the output's RMS (dBFS) and each source's share of the measured activity (0..1).
    float outputDb, shares[8];
};
static_assert(sizeof(CspFrame) == 216 && offsetof(CspFrame, carPos) == 64 && offsetof(CspFrame, volume) == 136);

// Exhaust, intake, turbo, mechanical, gearbox, ancillaries, brakes, road: the RBR plugin's Mixing page.
constexpr int kSources = 8;

// Output level and source activity over ~100 ms: written by the audio thread, read by the main loop.
class MixMeter {
public:
    void Render(syn::Engine& synth, float* out, int frames)
    {
        constexpr int order[] = {syn::Stems::kExhaust, syn::Stems::kIntake, syn::Stems::kTurbo, syn::Stems::kBlock,
                                 syn::Stems::kGearbox, syn::Stems::kAncillary, syn::Stems::kBrakes};
        syn::Stems stems;
        const bool capture = frames <= kMaxFrames;
        if (capture) {
            // The engine can return early during a seek. An unwritten stem is silence.
            for (auto& s : samples_) std::fill_n(s, frames, 0.0f);
            for (int i = 0; i < kSources - 1; ++i) stems.source[order[i]] = samples_[i];
            stems.tyres = samples_[kSources - 1];
        }
        synth.render(out, frames, capture ? &stems : nullptr);
        if (capture)
            for (int i = 0; i < kSources; ++i)
                for (int k = 0; k < frames; ++k) energy_[i] += double(samples_[i][k]) * samples_[i][k];
        for (int k = 0; k < 2 * frames; ++k) output_ += 0.5 * double(out[k]) * out[k];
        frames_ += frames;
        if (frames_ < synth.sampleRate() / 10) return;
        double total = 0;
        for (double e : energy_) total += e;
        for (int i = 0; i < kSources; ++i) {
            shares[i] = total > 0 ? static_cast<float>(energy_[i] / total) : 0.0f;
            energy_[i] = 0;
        }
        outputDb = static_cast<float>(10 * std::log10(std::max(output_ / frames_, 1e-12)));
        output_ = 0;
        frames_ = 0;
    }

    std::atomic<float> outputDb{-120.0f}, shares[kSources] = {};

private:
    static constexpr int kMaxFrames = 4096;
    float samples_[kSources][kMaxFrames];
    double energy_[kSources] = {}, output_ = 0;
    int frames_ = 0;
};

class CspTelemetry {
public:
    explicit CspTelemetry(const es::Preset& preset)
        : nearer_(std::max(0.1f, preset.replayDistanceScale))
    {
        replay_.SetDrivetrain({preset.simGearRatios, preset.finalDriveRatio, preset.wheelRadius,
                               preset.idleRpm, preset.limiterRpm});
        mapping_ = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr, PAGE_READWRITE, 0,
                                      sizeof(CspFrame), L"Local\\EngineSynthAC_CSP_v2");
        if (mapping_)
            page_ = static_cast<CspFrame*>(MapViewOfFile(mapping_, FILE_MAP_WRITE, 0, 0, sizeof(CspFrame)));
        Acknowledge(false);
    }

    ~CspTelemetry()
    {
        Acknowledge(false);
        if (page_) UnmapViewOfFile(page_);
        if (mapping_) CloseHandle(mapping_);
    }

    bool Poll(double now)
    {
        updated_ = false;
        if (!page_) return false;
        const auto* shared = static_cast<volatile CspFrame*>(page_);
        const LONG seq = shared->sequence;
        if (seq && !(seq & 1) && seq != frame_.sequence) {
            CspFrame copy;
            MemoryBarrier();
            std::memcpy(&copy, page_, sizeof(copy));
            MemoryBarrier();
            if (shared->sequence == seq && copy.sequence == seq) {
                frame_ = copy;
                lastFrame_ = now;
                updated_ = true;
            }
        }
        return frame_.sequence && now - lastFrame_ < 0.35;
    }

    void Reset()
    {
        replay_.Reset();
        cuts_.Reset();
        haveMode_ = false;
        estimatorSeek_ = 0;
    }

    void Acknowledge(bool ready)
    {
        if (page_) InterlockedExchange(&page_->audioAck, ready ? frame_.sequence : 0);
    }

    // The equalizer's settings; false: unchanged since the last call.
    bool Mix(float& volume, es::MixTrim& mix)
    {
        float now[kSources + 3] = {frame_.volume};
        std::copy_n(frame_.levels, kSources, now + 1);
        now[kSources + 1] = frame_.highCut;
        now[kSources + 2] = frame_.bright;
        if (std::equal(std::begin(now), std::end(now), mix_)) return false;
        std::copy(std::begin(now), std::end(now), mix_);
        for (float& v : now) v = std::isfinite(v) ? std::clamp(v, 0.0f, 3.0f) : 1.0f;
        volume = now[0];
        float* levels[kSources] = {&mix.exhaust, &mix.intake, &mix.turbo, &mix.mech, &mix.gearbox, &mix.ancillary, &mix.brakes, &mix.road};
        for (int i = 0; i < kSources; ++i) *levels[i] = now[i + 1];
        mix.highCut = std::max(now[kSources + 1], 0.25f);
        mix.bright = now[kSources + 2];
        return true;
    }

    void Meters(const MixMeter& meter)
    {
        if (!page_) return;
        page_->outputDb = meter.outputDb;
        for (int i = 0; i < kSources; ++i) page_->shares[i] = meter.shares[i];
    }

    // One input update per CSP frame keeps repeated backend polls out of the replay estimator.
    bool Apply(double now, es::EngineInput& in, unsigned& seek)
    {
        if (!updated_) return false;
        updated_ = false;
        const auto& f = frame_;
        const bool replay = f.replay != 0;
        if (!haveMode_ || replay != lastReplay_ || (!wasEnabled_ && f.enabled)) {
            Reset();
            ++seek;
        }
        haveMode_ = true;
        lastReplay_ = replay;
        wasEnabled_ = f.enabled != 0;
        in = {};
        in.active = f.enabled && std::isfinite(f.rpm) && f.rpm > 0;
        in.paused = f.paused != 0;
        in.source = replay ? 1 : 0;
        in.rpm = f.rpm;
        in.gear = f.gear;
        in.speedKph = f.speed;
        in.throttle = f.gas;
        in.brake = f.brake;
        in.clutch = f.clutch;
        in.handbrake = f.handbrake;
        in.captureTime = now;
        if (replay) in.listenerNearer = nearer_;   // as the RBR plugin at Replay distance 100%

        es::CameraFrame camera;
        camera.car.p = FromAc(f.carPos);
        es::Pose mic;
        mic.p = FromAc(f.micPos);
        const bool carValid = camera.car.p.Finite() &&
            es::OrientationFromLook(FromAc(f.carForward), FromAc(f.carUp), camera.car.q);
        const bool micValid = mic.p.Finite() &&
            es::OrientationFromLook(FromAc(f.micForward), FromAc(f.micUp), mic.q);
        camera.role = f.role >= 1 && f.role <= 5 ? static_cast<es::ListenerRole>(f.role) : es::ListenerRole::Exterior;
        camera.captureTime = now;
        camera.simTime = replay ? f.time : -1;
        camera.groundValid = std::isfinite(f.ground) && std::fabs(camera.car.p.z - f.ground) < 10;
        camera.groundZ = camera.groundValid ? f.ground : 0;

        if (replay && in.active) {
            es::ReplayRaw raw;
            raw.carPosition = camera.car.p;
            raw.haveCarPosition = carValid;
            raw.wall = now;
            raw.simTime = f.time;
            raw.rpm = f.rpm;
            raw.speedKph = f.speed;
            raw.gear = f.gear;
            raw.pedalsRead = true;
            raw.throttle = f.gas;
            raw.brake = f.brake;
            raw.clutch = f.clutch;
            raw.handbrake = f.handbrake;
            const auto& e = replay_.Update(raw);
            if (e.seekId != estimatorSeek_) {
                estimatorSeek_ = e.seekId;
                ++seek;
                cuts_.Reset();
            }
            in.paused = in.paused || e.paused;
            in.speedKph = e.speedKph;
            in.throttle = e.throttle;
            in.brake = e.brake;
            in.clutch = e.clutch;
            in.handbrake = e.handbrake;
            in.throttleConf = e.throttleConf;
            in.brakeConf = e.brakeConf;
            in.clutchConf = e.clutchConf;
            in.handbrakeConf = e.handbrakeConf;
        }
        const bool listenerValid = cuts_.Update(now, f.cameraType, micValid, mic, camera.mic);
        camera.valid = carValid && listenerValid;
        camera.cutId = cuts_.Generation();
        in.camera = camera;
        in.seekId = seek;
        return true;
    }

private:
    // AC uses X left, Y up, Z forward. The synth uses X forward, Y left, Z up.
    static es::Vec3 FromAc(const float values[3]) { return {values[2], values[0], values[1]}; }

    float nearer_ = 1;
    float mix_[kSources + 3] = {};
    HANDLE mapping_ = nullptr;
    CspFrame* page_ = nullptr;
    CspFrame frame_{};
    double lastFrame_ = 0;
    bool updated_ = false;
    bool haveMode_ = false, lastReplay_ = false, wasEnabled_ = false;
    unsigned estimatorSeek_ = 0;
    es::CutDetector cuts_;
    es::ReplayEstimator replay_;
};

} // namespace acs
