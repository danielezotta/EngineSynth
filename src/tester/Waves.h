// The sound on its way through the car and the air round it, kept up with the moment being heard. A thread of its own
// follows the running engine's stream (WaveCapture.h), drives a live wave simulation of the air (WaveField.h, the one the
// engine's sound outside is made with) with what every part sends out, and hands the scene what it needs to draw.
#pragma once
#include "../synth/Engine.h"
#include "../synth/WaveField.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace scene {

using es::Vec3;
using syn::WaveCapture;

enum Show { kAll, kTailpipe, kMouth, kWalls, kEngineBlock, kTurbos, kGears, kFans, kBrakes, kTyres, kShowCount };
constexpr const wchar_t* kShowName[kShowCount] = {L"All", L"Exhaust", L"Intake", L"Pipe walls", L"Block", L"Turbo", L"Gearbox", L"Fans", L"Brakes", L"Tyres"};
inline int ShowOf(WaveCapture::Kind kind)
{
    static constexpr int of[] = {kTailpipe, kMouth, kWalls, kEngineBlock, kTurbos, kGears, kFans, kFans, kFans, kBrakes, kBrakes, kTyres, kTyres};
    return of[kind];
}

// The scope's traces: exhaust, intake, pipe walls, engine (block and turbo), the rest of the car, the microphone.
constexpr int kTraces = 6, kMicTrace = 5;
inline int TraceOf(WaveCapture::Kind kind)
{
    const int s = ShowOf(kind);
    return s <= kWalls ? s - 1 : s <= kTurbos ? 3 : 4;
}

// Reads the engine's stream at any moment it still holds.
struct Tape {
    std::shared_ptr<WaveCapture> raw;
    bool Ready() const { return raw && raw->described.load(std::memory_order_acquire) && raw->frames.load(std::memory_order_acquire) > 2; }
    double FrameAt(double time) const { return (time - raw->start) * raw->rate - 1; }
    double TimeOf(double frame) const { return raw->start + (frame + 1) / raw->rate; }
    double First() const { return TimeOf((double)raw->Oldest()); }
    double Last() const { return TimeOf((double)raw->frames.load(std::memory_order_acquire) - 2); }
    // Two frames round a moment (the nearest the stream has) and how far between them it lies.
    struct Between { const float *a, *b; float t; float operator()(int offset) const { return a[offset] + (b[offset] - a[offset]) * t; } };
    Between At(double time) const
    {
        const long long last = raw->frames.load(std::memory_order_acquire) - 2;
        const double f = std::clamp(FrameAt(time), (double)raw->Oldest(), (double)std::max(last, raw->Oldest()));
        const long long i = (long long)f;
        return {raw->Frame(i), raw->Frame(i + 1), (float)(f - i)};
    }
    // Something that turns, with this many units to a turn.
    static double Turning(const Between& at, int offset, double turn)
    {
        const double a = at.a[offset], x = a + std::remainder(at.b[offset] - a, turn) * at.t;
        return x - turn * std::floor(x / turn);
    }
    double Crank(double time) const { return Turning(At(time), raw->motionOffset + WaveCapture::kCrank, 720); }
};

// Points that make a surface.
struct Sheet {
    std::vector<std::array<float, 3>> place;
    std::vector<unsigned> index;
    void Grid(int nu, int nv, const std::function<Vec3(int, int)>& at, const std::function<bool(int, int)>& open)
    {
        place.resize((size_t)nu * nv);
        for (int j = 0; j < nv; ++j) for (int i = 0; i < nu; ++i) {
            const Vec3 p = at(i, j);
            place[(size_t)j * nu + i] = {(float)p.x, (float)p.y, (float)p.z};
        }
        for (int j = 0; j + 1 < nv; ++j) for (int i = 0; i + 1 < nu; ++i) {
            if (!open(i, j) || !open(i + 1, j) || !open(i, j + 1) || !open(i + 1, j + 1)) continue;
            const unsigned a = j * nu + i, b = a + 1, c = a + nu, d = c + 1;
            for (unsigned k : {a, b, d, a, d, c}) index.push_back(k);
        }
    }
};
enum { kGround, kSlice, kSkin, kSheets };
using Pressures = std::array<std::vector<float>, kSheets>;

// The air round the car, simulated.
class Air {
public:
    // The box round the car and its cells: fine ones good to 700 Hz, coarse ones to 350 Hz at a sixteenth of the work.
    // A truck's box is bigger, so its cells are too: 540 and 290 Hz.
    struct Box {
        double x0 = -5.4, x1 = 4.8, y1 = 4.02, z1 = 2.5, fine = 0.06, coarse = 0.12;
        explicit Box(const syn::CarBody& car)
        {
            if (car.truck) x0 = car.rear - 3.0, x1 = car.front + 2.4, y1 = 4.2, z1 = car.roof + 0.9, fine = 0.08, coarse = 0.15;
        }
    };
    // What does not change: where the shown points are.
    struct Shape {
        Sheet ground, slice, skin;
        std::vector<Vec3> skinNormal;
        std::vector<float> skinBase;      // its own opacity: glass thinner than metal, none in the wheel arches
        syn::CarBody car;
        Box box{car};
        const Sheet& Of(int s) const { return s == kGround ? ground : s == kSlice ? slice : skin; }
        // The coarse grid's road is drawn twice as fine, and cells inside a wheel take the air's value beside them.
        int across = 0, along = 0;        // cells of the road
        bool twice = false;
        std::vector<std::array<int, 2>> filled;
        void Finish(Pressures& p) const
        {
            std::vector<float>& road = p[kGround];
            for (const auto& [to, from] : filled) road[to] = road[from];
            if (!twice) return;
            const int nu = 2 * across - 1, nv = 2 * along - 1;
            std::vector<float> fine((size_t)nu * nv);
            const auto between = [](float a, float b, float c, float d) { return 0.5625f * (b + c) - 0.0625f * (a + d); };   // a cubic through four
            for (int j = 0; j < along; ++j) for (int i = 0; i < across; ++i) {
                const float* row = &road[(size_t)j * across];
                fine[(size_t)2 * j * nu + 2 * i] = row[i];
                if (i + 1 < across) fine[(size_t)2 * j * nu + 2 * i + 1] = between(row[std::max(i - 1, 0)], row[i], row[i + 1], row[std::min(i + 2, across - 1)]);
            }
            for (int j = 1; j < nv; j += 2) for (int i = 0; i < nu; ++i) {
                const auto at = [&](int k) { return fine[(size_t)std::clamp(k, 0, nv - 1) * nu + i]; };
                fine[(size_t)j * nu + i] = between(at(j - 3 < 0 ? 0 : j - 3), at(j - 1), at(j + 1), at(j + 3 > nv - 1 ? nv - 1 : j + 3));
            }
            road.swap(fine);
        }
    };
    std::shared_ptr<const Shape> shape;
    std::vector<WaveCapture::Source> sources;
    Pressures now, before;                // the last two steps

    Air(const es::Preset& p, const std::vector<WaveCapture::Source>& from, bool coarse) : sources(from)
    {
        auto s = std::make_shared<Shape>();
        s->car = syn::CarBody::Of(p);
        const syn::CarBody& car = s->car;
        const Box box = s->box = Box(car);
        const double cell = coarse ? box.coarse : box.fine;
        field_.Build({box.x0, -box.y1, 0}, {box.x1, box.y1 - 0.01, box.z1}, cell, &car);
        for (const auto& source : sources) if (source.gain > 0) field_.Open(source.at, source.out);
        field_.Clear();
        drive_.resize(sources.size());
        open_.resize(sources.size());
        for (size_t i = 0; i < sources.size(); ++i) {
            Vec3 at = sources[i].at;   // as Radiation.h: a pipe under the floor hangs between it and the road
            if (sources[i].out.z < 0 && !car.InBay(at) && at.z < car.floor + 0.15) at.z = car.floor - 0.05;
            open_[i] = sources[i].gain > 0 && field_.At(at, drive_[i]);
        }
        const auto free = [&](int i, int j, int k) { return !field_.Solid(i, j, k); };
        s->across = field_.Nx() - 2; s->along = field_.Ny() - 2; s->twice = coarse;
        const int fold = s->twice ? 2 : 1;
        s->ground.Grid(fold * (s->across - 1) + 1, fold * (s->along - 1) + 1, [&](int i, int j) {
            const Vec3 q = field_.Center(1, 1, 1);
            return Vec3{q.x + i * cell / fold, q.y + j * cell / fold, 0.012}; }, [](int, int) { return true; });
        for (int j = 0; j < s->along; ++j) for (int i = 0; i < s->across; ++i) {
            if (free(i + 1, j + 1, 1)) continue;
            int best = 1 << 20, from = 0;
            for (int b = std::max(0, j - 6); b <= std::min(s->along - 1, j + 6); ++b) for (int a = std::max(0, i - 6); a <= std::min(s->across - 1, i + 6); ++a)
                if (const int d = (a - i) * (a - i) + (b - j) * (b - j); d < best && free(a + 1, b + 1, 1)) { best = d; from = b * s->across + a; }
            if (best < 1 << 20) s->filled.push_back({j * s->across + i, from});
        }
        middle_ = field_.Ny() / 2;
        s->slice.Grid(field_.Nx() - 2, field_.Nz() - 2, [&](int i, int k) { Vec3 q = field_.Center(i + 1, middle_, k + 1); q.y = 0; return q; },
                      [&](int i, int k) { return free(i + 1, middle_, k + 1); });
        Skin(*s);
        if (coarse) {   // the coarse grid has to keep up with real time: one cell for each point of the body
            nearest_.assign(skinAt_.size(), 0);
            for (size_t i = 0; i < nearest_.size(); ++i)
                if (skinOpen_[i]) nearest_[i] = skinAt_[i].cell[std::max_element(skinAt_[i].w, skinAt_[i].w + 8) - skinAt_[i].w];
        }
        for (int i = 0; i < kSheets; ++i) { now[i].assign(i == kGround ? (size_t)s->across * s->along : s->Of(i).place.size(), 0.0f); before[i] = now[i]; }
        shape = std::move(s);
    }
    double Dt() const { return field_.Dt(); }
    void Clear() { field_.Clear(); for (int i = 0; i < kSheets; ++i) { std::fill(now[i].begin(), now[i].end(), 0.0f); before[i] = now[i]; } }
    void Step(const std::vector<float>& pascalMetres)
    {
        for (size_t i = 0; i < drive_.size(); ++i) if (open_[i] && pascalMetres[i] != 0) field_.Drive(drive_[i], pascalMetres[i]);
        field_.Step();
        for (int i = 0; i < kSheets; ++i) now[i].swap(before[i]);
        const float* p = field_.Pressure();
        const int nx = field_.Nx() - 2;
        for (int j = 0; j < field_.Ny() - 2; ++j) std::copy_n(p + field_.Index(1, j + 1, 1), nx, now[kGround].data() + (size_t)j * nx);
        for (int k = 0; k < field_.Nz() - 2; ++k) std::copy_n(p + field_.Index(1, middle_, k + 1), nx, now[kSlice].data() + (size_t)k * nx);
        if (nearest_.empty()) for (size_t i = 0; i < now[kSkin].size(); ++i) now[kSkin][i] = skinOpen_[i] ? field_.Read(skinAt_[i]) : 0;
        else for (size_t i = 0; i < now[kSkin].size(); ++i) now[kSkin][i] = p[nearest_[i]];   // cell 0 is outside the box: always 0
    }
    // The pressure at a point; false outside the box or in the car.
    bool Hear(Vec3 at, float& pressure) const
    {
        syn::WaveField::Point p;
        if (!field_.At(at, p)) return false;
        pressure = field_.Read(p);
        return true;
    }

private:
    syn::WaveField field_;
    std::vector<syn::WaveField::Point> drive_, skinAt_;
    std::vector<char> open_, skinOpen_;
    std::vector<int> nearest_;
    int middle_ = 1;

    // A truck's: the faces of its blocks, the very ones the sound meets.
    void Truck(Shape& shape)
    {
        const syn::CarBody& car = shape.car;
        for (const auto& b : car.blocks) for (int mirror = b.only < 0; mirror < (b.y0 > 0 && b.only <= 0 ? 2 : 1); ++mirror) {
            const double y0 = b.y0 > 0 ? mirror ? -b.y1 : b.y0 : -b.y1, y1 = b.y0 > 0 && mirror ? -b.y0 : b.y1;
            const auto corner = [&](double u, double v, double w) {   // 0..1 along x, y, z
                const double z = b.z0 + (b.z1 - b.z0) * w;
                return Vec3{b.x0 + (car.Face(b, z) - b.x0) * u, y0 + (y1 - y0) * v, z};
            };
            for (int axis = 0; axis < 3; ++axis) for (int side = 0; side < 2; ++side) {
                const auto at = [&](double s, double t) {   // s x t points out
                    if (!side) std::swap(s, t);
                    return axis == 0 ? corner(side, s, t) : axis == 1 ? corner(t, side, s) : corner(s, t, side);
                };
                const int nu = std::max(1, (int)std::ceil((at(1, 0) - at(0, 0)).Norm() / 0.09)), nv = std::max(1, (int)std::ceil((at(0, 1) - at(0, 0)).Norm() / 0.09));
                const unsigned first = (unsigned)shape.skin.place.size();
                Vec3 out = (at(1, 0) - at(0, 0)).Cross(at(0, 1) - at(0, 0));
                out = out * (1 / std::max(out.Norm(), 1e-9));
                for (int j = 0; j <= nv; ++j) for (int i = 0; i <= nu; ++i) {
                    const Vec3 p = at((double)i / nu, (double)j / nv);
                    shape.skin.place.push_back({(float)p.x, (float)p.y, (float)p.z});
                    shape.skinNormal.push_back(out);
                    const bool glass = b.rake > 0 && std::fabs(p.z - car.eye) < syn::CarBody::kGlass && ((axis == 0 && side) || (axis == 1 && p.x > car.front - 1.45));
                    shape.skinBase.push_back(glass ? 0.07f : b.rake > 0 ? 0.17f : 0.13f);
                    skinAt_.push_back({}); skinOpen_.push_back(0);
                    for (double away : {0.06, 0.12, 0.18}) if (!skinOpen_.back()) skinOpen_.back() = field_.At(p + out * away, skinAt_.back());
                    if (i == nu || j == nv) continue;
                    const unsigned a = first + j * (nu + 1) + i, c = a + 1, d = a + nu + 1;
                    for (unsigned k : {a, c, d + 1, a, d + 1, d}) shape.skin.index.push_back(k);
                }
            }
        }
    }
    // The body's surface as rings along the car, listening just outside itself.
    void Skin(Shape& shape)
    {
        const syn::CarBody& car = shape.car;
        if (car.truck) { Truck(shape); return; }
        const int stations = std::max(8, (int)std::ceil((car.front - car.rear) / 0.06)), per = 4, half = 9 * per;
        const auto top = [&](double x) {   // the simulation's profile with its edges rounded
            double sum = 0;
            for (int i = -3; i <= 3; ++i) sum += car.Top(std::clamp(x + i * 0.05, car.rear, car.front));
            return sum / 7;
        };
        const double belt = car.Belt();
        const auto point = [&](int s, int n) {
            const double x = car.rear + (car.front - car.rear) * s / stations;
            const double end = std::min(x - car.rear, car.front - x), nose = std::clamp(1 - end / 0.45, 0.0, 1.0);
            const double w = car.side - 0.16 * nose * nose, z = top(x), h = std::clamp((z - belt) / std::max(car.roof - belt, 0.1), 0.0, 1.0);
            const double low = std::min(z, belt), roof = (w - 0.09) * (1 - h) + (w - 0.34) * h, lift = car.floor + 0.07 * nose;
            const double profile[10][2] = {{0, z}, {0.55 * roof, z}, {roof - 0.02, z - 0.02}, {roof + 0.45 * (w - 0.06 - roof), z - 0.5 * (z - low) - 0.01},
                                           {w - 0.05, low - 0.02}, {w, low - 0.12}, {w, 0.5 * (low + lift)}, {w, lift + 0.10}, {w - 0.05, lift}, {0, lift}};
            const int m = std::abs(n - half), k = std::min(m / per, 8);
            const double t = (double)(m - k * per) / per;
            const double y = profile[k][0] + (profile[k + 1][0] - profile[k][0]) * t, up = profile[k][1] + (profile[k + 1][1] - profile[k][1]) * t;
            return Vec3{x, n < half ? -y : y, up};
        };
        const int around = 2 * half + 1;
        shape.skin.Grid(around, stations + 1, [&](int n, int s) { return point(s, n); }, [](int, int) { return true; });
        for (int end : {0, stations})   // the tail and the nose, closed
            for (int n = 0; n < half; ++n) {
                const unsigned a = end * around + n, b = a + 1, c = end * around + 2 * half - n, d = c - 1;
                for (unsigned k : {a, b, d, a, d, c}) shape.skin.index.push_back(k);
            }
        skinAt_.resize(shape.skin.place.size()); skinOpen_.resize(skinAt_.size()); shape.skinNormal.resize(skinAt_.size()); shape.skinBase.resize(skinAt_.size());
        for (int s = 0; s <= stations; ++s) for (int n = 0; n < around; ++n) {
            const Vec3 p = point(s, n), a = point(std::min(s + 1, stations), n) - point(std::max(s - 1, 0), n),
                       b = point(s, std::min(n + 1, around - 1)) - point(s, std::max(n - 1, 0));
            Vec3 out = a.Cross(b) * -1.0;
            if (out.Norm() < 1e-9) out = {0, 0, 1};
            out = out * (1 / out.Norm());
            if (out.Dot(p - Vec3{0.1, 0, 0.5 * belt}) < 0) out = out * -1.0;
            const size_t i = (size_t)s * around + n;
            shape.skinNormal[i] = out;
            skinOpen_[i] = 0;
            for (double away : {0.05, 0.09, 0.14, 0.20}) if (!skinOpen_[i]) skinOpen_[i] = field_.At(p + out * away, skinAt_[i]);
            double shade = p.z > belt + 0.02 && std::fabs(p.y) > 0.1 && p.z < top(p.x) - 0.04 ? 0.10 : 0.19;
            for (double axle : {car.frontAxle, car.rearAxle})
                if (std::fabs(p.y) > car.side - 0.3 && p.z < car.wheel * 2 + 0.15) shade *= std::clamp((std::hypot(p.x - axle, p.z - car.wheel) - car.wheel - 0.02) / 0.10, 0.0, 1.0);
            shape.skinBase[i] = (float)shade;
        }
    }
};

// One turn of the engine cycle by crank angle, always the latest of each angle: what a strobe light would show.
struct CycleMap {
    static constexpr int kSteps = 240;   // 3 degrees each
    std::vector<Pressures> air;
    std::vector<std::array<float, kTraces>> trace;
    std::vector<double> time;            // when each was last passed, on the engine's clock; < 0 not yet
    void Reset(const Pressures& like)
    {
        air.resize(kSteps); trace.assign(kSteps, {}); time.assign(kSteps, -1.0);
        for (auto& a : air) for (int i = 0; i < kSheets; ++i) a[i].assign(like[i].size(), 0.0f);
    }
};

class Waves {
public:
    static constexpr double kFastRate = 0.06;       // above it the coarse grid, and more waves than the eye can follow
    static constexpr int kTraceLength = 1200;
    struct Want {
        std::shared_ptr<WaveCapture> tape;
        std::shared_ptr<const es::Preset> car;
        double time = 0, rate = 1;                  // the moment to show, on the engine's clock, and its speed
        int show = kAll;
        std::optional<Vec3> mic;
    };
    // The state at the moment `time`, or as near to it as the machine manages.
    struct Shown {
        std::shared_ptr<const Air::Shape> shape;    // none yet: nothing to show
        std::shared_ptr<WaveCapture> tape;
        bool fast = false, behind = false, micInside = false;
        double time = 0, step = 1e-4;               // now at time, before one step earlier
        Pressures now, before, level;               // level: mean square over the last moments, fast only
        std::vector<float> mean, power;             // of every value in a frame: its slow mean and its mean square about it
        std::vector<float> heard;                   // per source, mean square at its level outside
        std::array<std::vector<float>, kTraces> trace;
        std::array<float, kTraces> traceRef{};
        int traceAt = 0;
        CycleMap cycle;
    };

    ~Waves() { Stop(); }
    void Start() { thread_ = std::thread([this] { Run(); }); }
    void Stop()
    {
        { std::lock_guard<std::mutex> g(askLock_); quit_ = true; }
        wake_.notify_all();
        if (thread_.joinable()) thread_.join();
    }
    void Ask(Want w)
    {
        { std::lock_guard<std::mutex> g(askLock_); want_ = std::move(w); asked_ = true; }
        wake_.notify_all();
    }
    // Reads what there is to show while the thread waits.
    template <class F> void Look(F&& read) { std::lock_guard<std::mutex> g(shownLock_); read((const Shown&)shown_); }

    // Brings the picture to the moment asked for. The thread calls it; the offline pictures call it themselves.
    void Work(double budget)
    {
        Want w;
        { std::lock_guard<std::mutex> g(askLock_); w = want_; }
        const Tape tape{w.tape};
        if (!tape.Ready() || !w.car) return;
        const auto begun = std::chrono::steady_clock::now();
        const bool other = w.tape != tape_.raw, fast = w.rate > kFastRate;
        if (other) {
            tape_ = tape;
            if (!Same(w.tape->sources)) air_[0].reset(), air_[1].reset();
            seen_ = -1;
            restart_ = true;
        }
        auto& air = air_[fast];
        if (!air) { air = std::make_unique<Air>(*w.car, w.tape->sources, fast); restart_ = true; }
        if (fast != fast_ || w.time - time_ > 0.15 || time_ - w.time > 0.02) restart_ = true;
        Means(w.time);
        const double until = std::min(w.time, tape.Last());
        if (restart_) {   // from still air a little earlier: by the moment asked for its waves have crossed the box
            fast_ = fast;
            time_ = began_ = std::max(until - kFill, tape.First() + 0.003);
            if (time_ >= until) return;
            air->Clear();
            level_ = air->now;
            heard_.assign(w.tape->sources.size(), 0.0f);
            for (auto& t : trace_) t.assign(kTraceLength, 0.0f);
            traceRef_.fill(0); traceAt_ = 0;
            crank_ = tape.Crank(time_);
            std::lock_guard<std::mutex> g(shownLock_);
            shown_.cycle.Reset(air->now);
            restart_ = false;
        }
        bool late = false;
        while (time_ < until) {
            Step(*air, w);
            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count() > budget) { late = until - time_ > 0.03 * w.rate + 2 * air->Dt(); break; }
        }
        std::lock_guard<std::mutex> g(shownLock_);
        Shown& s = shown_;
        s.shape = air->shape; s.tape = w.tape;
        s.fast = fast; s.behind = late; s.micInside = micInside_;
        s.time = time_; s.step = air->Dt();
        s.now = air->now; s.before = air->before;
        if (fast) s.level = level_;
        s.mean = mean_; s.power = power_; s.heard = heard_;
        s.trace = trace_; s.traceRef = traceRef_; s.traceAt = traceAt_;
    }

private:
    static constexpr double kFill = 0.03;
    std::mutex askLock_, shownLock_;
    std::condition_variable wake_;
    std::thread thread_;
    Want want_;
    bool asked_ = false, quit_ = false;
    Shown shown_;

    // The thread's own.
    Tape tape_;
    std::unique_ptr<Air> air_[2];         // fine, coarse
    bool fast_ = false, restart_ = true, micInside_ = false;
    double time_ = 0, began_ = 0, crank_ = 0;
    long long seen_ = -1;                 // the last frame in the means
    std::vector<float> mean_, power_, heard_, drive_;
    Pressures level_;
    std::array<std::vector<float>, kTraces> trace_;
    std::array<float, kTraces> traceRef_{};
    int traceAt_ = 0;

    void Run()
    {
        for (;;) {
            {
                std::unique_lock<std::mutex> g(askLock_);
                wake_.wait(g, [this] { return asked_ || quit_; });
                if (quit_) return;
                asked_ = false;
            }
            Work(0.030);
        }
    }
    bool Same(const std::vector<WaveCapture::Source>& from) const
    {
        const Air* a = air_[0] ? air_[0].get() : air_[1].get();
        if (!a || a->sources.size() != from.size()) return false;
        for (size_t i = 0; i < from.size(); ++i) if ((from[i].at - a->sources[i].at).Norm() > 1e-4 || (from[i].gain > 0) != (a->sources[i].gain > 0)) return false;
        return true;
    }
    // The slow mean of every value in the frames and the mean square about it, up to the moment asked for.
    void Means(double until)
    {
        const WaveCapture& w = *tape_.raw;
        const long long last = std::min((long long)tape_.FrameAt(until), w.frames.load(std::memory_order_acquire) - 1), oldest = w.Oldest();
        const int n = w.motionOffset;
        if (seen_ < 0 || seen_ < oldest || (int)mean_.size() != n) {
            const long long from = std::max(oldest, last - (long long)(0.25 * w.rate));
            if (last - from < 8) return;
            std::vector<double> sum(n), square(n);
            long long count = 0;
            for (long long f = from; f <= last; f += 4, ++count) {
                const float* x = w.Frame(f);
                for (int i = 0; i < n; ++i) { sum[i] += x[i]; square[i] += (double)x[i] * x[i]; }
            }
            mean_.resize(n); power_.resize(n);
            for (int i = 0; i < n; ++i) { mean_[i] = (float)(sum[i] / count); power_[i] = (float)std::max(0.0, square[i] / count - (sum[i] / count) * (sum[i] / count)); }
            seen_ = last;
            return;
        }
        const float slow = (float)(1 - std::exp(-2 / (0.2 * w.rate))), quick = (float)(1 - std::exp(-2 / (0.05 * w.rate)));
        for (; seen_ + 2 <= last; seen_ += 2) {
            const float* __restrict x = w.Frame(seen_ + 2);
            float *__restrict m = mean_.data(), *__restrict p = power_.data();
            for (int i = 0; i < n; ++i) {
                const float d = x[i] - m[i];
                m[i] += slow * d;
                p[i] += quick * (d * d - p[i]);
            }
        }
    }
    // What a source sends into the air: at its level outside, without what is too high for the grid.
    float Heard(size_t source, double time) const
    {
        const WaveCapture& w = *tape_.raw;
        const auto& s = w.sources[source];
        const long long last = std::min((long long)tape_.FrameAt(time) + 1, w.frames.load(std::memory_order_acquire) - 1), oldest = w.Oldest();
        const int half = std::max(1, (int)((fast_ ? 0.0010 : 0.0005) * w.rate));   // two running means, one after the other
        float sum = 0;
        for (int i = 0; i < 2 * half; ++i) sum += (i < half ? i + 1 : 2 * half - i) * w.Frame(std::max(last - i, oldest))[s.offset];
        return s.gain * (sum / (half * (half + 1.0f)) - (s.offset < (int)mean_.size() ? mean_[s.offset] : 0.0f));
    }
    void Step(Air& air, const Want& w)
    {
        const double dt = air.Dt(), next = time_ + dt;
        const float in = (float)std::clamp((next - began_) / 0.002, 0.0, 1.0), share = (float)(1 - std::exp(-dt / 0.05));
        std::array<float, kTraces> sum{};
        drive_.assign(air.sources.size(), 0.0f);
        for (size_t s = 0; s < drive_.size(); ++s) {
            if (!(tape_.raw->sources[s].gain > 0)) continue;
            const float v = in * Heard(s, next);
            const auto kind = air.sources[s].kind;
            sum[TraceOf(kind)] += v;
            heard_[s] += (v * v - heard_[s]) * share;
            if (w.show == kAll || w.show == ShowOf(kind)) drive_[s] = v;
        }
        air.Step(drive_);
        micInside_ = w.mic && air.Hear(*w.mic, sum[kMicTrace]);
        for (int i = 0; i < kTraces; ++i) {
            trace_[i][traceAt_] = sum[i];
            traceRef_[i] = std::max({traceRef_[i] * (1 - (float)dt * 8), std::fabs(sum[i]), 1e-6f});
        }
        traceAt_ = (traceAt_ + 1) % kTraceLength;
        if (fast_) {
            for (int i = 0; i < kSheets; ++i) {
                const float* __restrict p = air.now[i].data();
                float* __restrict l = level_[i].data();
                for (size_t k = 0, n = level_[i].size(); k < n; ++k) l[k] += share * (p[k] * p[k] - l[k]);
            }
            const double crank = tape_.Crank(next), turned = std::remainder(crank - crank_, 720.0);
            if (turned > 0 && next > began_ + 0.6 * kFill) {
                constexpr double each = 720.0 / CycleMap::kSteps;
                std::lock_guard<std::mutex> g(shownLock_);
                CycleMap& c = shown_.cycle;
                for (double k = std::floor(crank_ / each) + 1; k * each <= crank_ + turned; ++k) {
                    const float t = (float)((k * each - crank_) / turned);
                    const int slot = (int)k % CycleMap::kSteps;
                    for (int i = 0; i < kSheets; ++i) {
                        const float *__restrict a = air.before[i].data(), *__restrict b = air.now[i].data();
                        float* __restrict to = c.air[slot][i].data();
                        for (size_t q = 0, n = air.now[i].size(); q < n; ++q) to[q] = a[q] + (b[q] - a[q]) * t;
                    }
                    c.trace[slot] = sum;
                    c.time[slot] = time_ + t * dt;
                }
            }
            crank_ = crank;
        }
        time_ = next;
    }
};

} // namespace scene
