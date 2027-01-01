// The tester's --trace renderer, without Win32: a drive trace (the positional CSV every score case uses) and, optionally,
// a camera track (src/core/Camera.h) and the engine's diagnostic stems. Shared by the tester and the tests.
#pragma once
#include "../core/Camera.h"
#include "../core/EngineTypes.h"
#include "../synth/Engine.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

namespace es {

// Drive trace rows: "t,rpm,throttle,gear,speedKph,clutch[,interior[,handbrake,coolantC[,brake]]]" (gear in RBR's numbering);
// lines starting with a letter or '#' are skipped. The format stays as it is: the camera has its own file.
struct TraceRow { float t = 0, rpm = 0, thr = 0, gear = 1, kph = 0, clutch = 0, interior = -1, handbrake = 0, coolant = 85, brake = 0; };

inline std::vector<TraceRow> ParseTrace(const std::string& text)
{
    std::vector<TraceRow> rows;
    size_t at = 0;
    while (at < text.size()) {
        size_t nl = text.find('\n', at);
        std::string line = text.substr(at, nl == std::string::npos ? std::string::npos : nl - at);
        at = nl == std::string::npos ? text.size() : nl + 1;
        if (line.empty() || !(line[0] == '-' || line[0] == '.' || (line[0] >= '0' && line[0] <= '9'))) continue;
        TraceRow r;
        if (std::sscanf(line.c_str(), "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &r.t, &r.rpm, &r.thr, &r.gear, &r.kph, &r.clutch, &r.interior,
                        &r.handbrake, &r.coolant, &r.brake) >= 2)
            rows.push_back(r);
    }
    return rows;
}

// --mix: "exhaust=1.5,highcut=0.75" (the plugin's level sliders as fractions of the preset; the keys not named stay at 1).
// False with err naming what is wrong.
inline bool ParseMixTrim(const std::string& text, MixTrim& m, std::string& err)
{
    struct Key { const char* name; float MixTrim::*f; };
    static const Key keys[] = {{"exhaust", &MixTrim::exhaust}, {"intake", &MixTrim::intake},     {"turbo", &MixTrim::turbo},
                               {"mech", &MixTrim::mech},       {"gearbox", &MixTrim::gearbox},   {"ancillary", &MixTrim::ancillary},
                               {"highcut", &MixTrim::highCut}, {"road", &MixTrim::road},         {"wind", &MixTrim::wind},
                               {"hifi", &MixTrim::hifi},       {"brakes", &MixTrim::brakes},
                               {"bright", &MixTrim::bright},   {"agc", &MixTrim::cameraAgc},
                               {"load", &MixTrim::load}};
    size_t at = 0;
    while (at <= text.size()) {
        size_t end = text.find(',', at);
        if (end == std::string::npos) end = text.size();
        const std::string item = text.substr(at, end - at);
        at = end + 1;
        const size_t eq = item.find('=');
        const Key* key = nullptr;
        for (const Key& k : keys)
            if (eq != std::string::npos && item.compare(0, eq, k.name) == 0) key = &k;
        char* tail = nullptr;
        const float v = key ? std::strtof(item.c_str() + eq + 1, &tail) : 0.0f;
        if (!key || tail == item.c_str() + eq + 1 || *tail || !std::isfinite(v) || v < 0) {
            err = "--mix: bad item '" + item + "' (exhaust, intake, turbo, mech, gearbox, ancillary, highcut, road, wind, hifi, brakes, bright, agc, load = a number)";
            return false;
        }
        m.*(key->f) = v;
    }
    return true;
}

struct TraceOptions {
    float interior = -1;           // --in / --out; < 0 = the trace's column, else the preset's
    float volume = 1, loudness = 0;
    int surface = -1;              // --surface: the tyres outside on tarmac (0) or gravel (1); < 0 = the preset's roadSurface
    float nearer = 1;              // --nearer: the share of a path past 5 m that the outside mics hear (EngineInput::listenerNearer)
    const CameraTrack* camera = nullptr;   // --camera-track
    bool stems = false;            // --stems: capture the engine's diagnostic stems
    int block = 240;
    // --poll hz / --poll-step hz: feed the input as the plugin does, held between readings taken every 1 / hz s (a
    // 5 ms sleep reads ~174 times a second) instead of once per block at its exact trace value. --poll timestamps the
    // readings (EngineInput::captureTime, the plugin's ControlGlide=1); --poll-step does not (ControlGlide=0).
    double pollS = 0;
    bool pollStamped = true;
};

struct TraceResult {
    std::vector<float> audio;                          // stereo, interleaved
    std::vector<float> source[syn::Stems::kSources];   // mono
    std::vector<float> receiver[syn::Stems::kReceivers];   // stereo
    int nonFinite = 0, events = 0;
    std::string err;
};

// Renders the trace on synth (its preset already set). Audio sample 0 is trace time 0 (before the first row, its values
// hold); the camera track's audio_s runs on the same clock. Role, cut, seek and pause events split the block.
// Tracks without an explicit pause flag use 0.25 s of stationary sim_s as the fallback.
// perBlock (optional) sees each block's time, input and status. False with err when the trace is too short;
// nothing is rendered then.
inline bool RenderTrace(syn::Engine& synth, const std::vector<TraceRow>& rows, const TraceOptions& o, TraceResult& res,
                        const std::function<void(float, const EngineInput&, const EngineStatus&)>& perBlock = {})
{
    if (rows.size() < 2) { res.err = "trace needs at least 2 rows"; return false; }
    const int kRate = synth.sampleRate();
    // Whole blocks, as the tester always rendered (score results stay comparable).
    const int total = (int)std::ceil(std::max(0.0f, rows.back().t) * kRate / o.block) * o.block;
    std::vector<float> buf(2 * o.block), src[syn::Stems::kSources], rcv[syn::Stems::kReceivers];
    syn::Stems st;
    for (int i = 0; i < syn::Stems::kSources; ++i) { src[i].resize(o.block); st.source[i] = src[i].data(); }
    for (int i = 0; i < syn::Stems::kReceivers; ++i) { rcv[i].resize(2 * o.block); st.receiver[i] = rcv[i].data(); }
    size_t j = 0;
    int done = 0;
    double nextPoll = 0;                 // --poll: the next reading's time
    EngineInput lastPolled, lastPolledRowProbe;
    uint32_t lastSeek = 0;
    bool lastPaused = false;
    int lastSource = 0;
    double simAt = -1, simChanged = 0;   // a camera track's replay clock: standing still for 0.25 s is a pause
    while (done < total) {
        // Time from the sample count in double: a float accumulating dt drifted -890 ppm over a 13-minute trace.
        const double t0 = (double)done / kRate;
        int n = std::min(o.block - (done % o.block), total - done);
        if (o.camera) {
            const double ev = o.camera->NextEvent(t0, t0 + (double)n / kRate);
            if (ev > t0) {
                int upTo = (int)std::ceil((ev - t0) * kRate - 1e-9);
                if (upTo > 0 && upTo < n) { n = upTo; ++res.events; }
            }
        }
        // The input at trace time tt (rows interpolated); the camera's state at t0 (camera, seek, pause).
        auto make = [&](double tt, EngineInput& in, const TraceRow*& rowA) {
            const float t = (float)tt;
            while (j + 2 < rows.size() && rows[j + 1].t <= t) ++j;
            const TraceRow& a = rows[j];
            const TraceRow& b = rows[j + 1];
            rowA = &a;
            float u = std::min(1.0f, std::max(0.0f, (t - a.t) / std::max(1e-6f, b.t - a.t)));
            in.rpm = a.rpm + (b.rpm - a.rpm) * u;
            in.throttle = a.thr + (b.thr - a.thr) * u;
            in.gear = (int)std::lround(u < 0.5f ? a.gear : b.gear);
            in.speedKph = a.kph + (b.kph - a.kph) * u;
            in.clutch = a.clutch + (b.clutch - a.clutch) * u;
            in.handbrake = a.handbrake;
            in.coolantC = a.coolant;
            in.brake = a.brake + (b.brake - a.brake) * u;
        };
        const float t = (float)t0;
        EngineInput in;
        const TraceRow* rowA = nullptr;
        if (o.pollS > 0) {   // the readings since the last block, each sent as the plugin's worker sends it
            while (nextPoll <= t0) {
                make(nextPoll, in, rowA);
                in.captureTime = o.pollStamped ? nextPoll : -1.0;
                lastPolled = in;
                if (nextPoll + o.pollS <= t0) {   // not the block's last: sent now, before the block's camera is known
                    EngineInput early = in;
                    early.listenerNearer = o.nearer; early.surface = o.surface;
                    early.camera = {};
                    early.seekId = lastSeek; early.paused = lastPaused; early.source = lastSource;
                    synth.setInput(early);
                }
                nextPoll += o.pollS;
            }
            in = lastPolled;
            make(t0, lastPolledRowProbe, rowA);   // the row for the interior column
        } else {
            make(t0, in, rowA);
        }
        const TraceRow& a = *rowA;
        in.listenerNearer = o.nearer;
        in.surface = o.surface;
        if (o.camera) {
            uint32_t seek = 0;
            int recordedPause = -1;
            in.camera = o.camera->At(t0, &seek, &recordedPause);
            in.seekId = seek;
            if (in.camera.simTime >= 0) {
                if (in.camera.simTime != simAt) { simAt = in.camera.simTime; simChanged = t0; }
                in.paused = t0 - simChanged > 0.25;
                in.source = 1;
            }
            if (recordedPause >= 0) in.paused = recordedPause != 0;
        }
        synth.setInteriorMix(o.interior >= 0 ? o.interior : a.interior);
        synth.setVolume(o.volume);
        synth.setLoudness(std::max(o.loudness, 0.0f));
        lastSeek = in.seekId; lastPaused = in.paused; lastSource = in.source;
        synth.setInput(in);
        if (o.stems) synth.render(buf.data(), n, &st);
        else synth.render(buf.data(), n);
        if (perBlock) perBlock(t, in, synth.status());
        for (int k = 0; k < 2 * n; ++k) if (!std::isfinite(buf[k])) ++res.nonFinite;
        res.audio.insert(res.audio.end(), buf.begin(), buf.begin() + 2 * n);
        if (o.stems) {
            for (int i = 0; i < syn::Stems::kSources; ++i) res.source[i].insert(res.source[i].end(), src[i].begin(), src[i].begin() + n);
            for (int i = 0; i < syn::Stems::kReceivers; ++i) res.receiver[i].insert(res.receiver[i].end(), rcv[i].begin(), rcv[i].begin() + 2 * n);
        }
        done += n;
    }
    return true;
}

// The stems' metadata (JSON): what each file is, its units and how to scale it to pascals.
inline std::string StemsMetadata(const Preset& p, const TraceOptions& o, int sampleRate)
{
    const double paPerFs = 20e-6 * std::pow(10.0, p.fullScaleDb / 20.0), cabinPaPerFs = 20e-6 * std::pow(10.0, p.cabinFullScaleDb / 20.0);
    char head[512];
    std::snprintf(head, sizeof head,
                  "{\n  \"sampleRate\": %d,\n  \"format\": \"32-bit float WAV, before master volume, loudness compensation and the limiter\",\n"
                  "  \"volume\": %g, \"loudness\": %g, \"fullScaleDb\": %g, \"cabinFullScaleDb\": %g,\n"
                  "  \"paPerFullScale\": %.6g, \"cabinPaPerFullScale\": %.6g,\n  \"stems\": [\n",
                  sampleRate, o.volume, o.loudness, p.fullScaleDb, p.cabinFullScaleDb, paPerFs, cabinPaPerFs);
    std::string s = head;
    const char* srcNote[syn::Stems::kSources] = {
        "exhaust open ends, pressure x distance at the source",
        "intake open ends; the turbo whistle is injected into the intake network, so it is in here",
        "engine block: valve seating and combustion-driven modes",
        "turbo housing radiation, bypass valve and surge (shaft model only)",
        "gearbox casing, airborne",
        "radiator fan, diff cooler fan, fuel pumps",
        "brakes, both axles: pad grind, squeal, groan, caliper knock, disc ticks (airborne)"};
    for (int i = 0; i < syn::Stems::kSources; ++i)
        s += std::string("    {\"file\": \"source_") + syn::Stems::SourceName(i) + ".wav\", \"channels\": 1, \"units\": \"Pa m / paPerFullScale\", \"note\": \"" +
             srcNote[i] + "\"},\n";
    const char* rcvNote[syn::Stems::kReceivers] = {
        "exterior receiver, direct sound (with a car-mounted camera's wind and vibration), before the High cut",
        "exterior receiver, ground image (only with a road plane in the camera track)",
        "exterior receiver, the outdoor field's return",
        "active cabin receiver: entries' direct sound, early reflections, pressure chamber",
        "active cabin receiver: structure-borne (mounts, tunnel)",
        "active cabin receiver: late diffuse field"};
    for (int i = 0; i < syn::Stems::kReceivers; ++i)
        s += std::string("    {\"file\": \"receiver_") + syn::Stems::ReceiverName(i) + ".wav\", \"channels\": 2, \"units\": \"" +
             (i < 3 ? "Pa / paPerFullScale" : "Pa / cabinPaPerFullScale") + "\", \"note\": \"" + rcvNote[i] + "\"}" +
             (i + 1 < syn::Stems::kReceivers ? ",\n" : "\n");
    s += "  ],\n  \"additive\": \"direct_exterior + ground_return + exterior_late = the exterior receiver; cabin_airborne + cabin_structure + "
         "cabin_late = the cabin receiver; the output weights the receivers by the active role\"\n}\n";
    return s;
}

}
