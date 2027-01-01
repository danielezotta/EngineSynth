// The scene: the car with everything in it that makes sound, at the moment being heard. In the pipes and the cylinders is
// the pressure of the gas, round the car the waves in the air (Waves.h), and each part shows the sound it sends out.
#pragma once
#include "EngineGeometry.h"
#include "Gl.h"
#include "Tubes.h"
#include "Waves.h"

#include <queue>
#include <sstream>

namespace scene {

using gl::Color;

// Pressure -1..1: blue below the mean, orange above, grey at rest.
inline Color PressureColor(double v, float alpha = 1)
{
    static constexpr Color low[] = {{0.52f, 0.55f, 0.60f}, {0.13f, 0.47f, 0.95f}, {0.55f, 0.90f, 1.00f}};
    static constexpr Color high[] = {{0.52f, 0.55f, 0.60f}, {0.98f, 0.42f, 0.10f}, {1.00f, 0.92f, 0.55f}};
    const Color* map = v < 0 ? low : high;
    const float x = (float)std::min(std::fabs(v), 1.0) * 2;
    const int i = x < 1 ? 0 : 1;
    Color c = gl::Mix(map[i], map[i + 1], x - i);
    c.a = alpha;
    return c;
}
// Quiet waves stay visible beside loud ones.
inline double Compress(double x) { return std::copysign(std::pow(std::min(std::fabs(x), 1.0), 0.6), x); }
// In the air, where a wave is a hundred times louder at the outlet than across the road: never quite full.
inline double Soften(double x) { return x / std::sqrt(1 + x * x); }

// How loud, 0..1, for speeds at which single waves are a blur.
inline Color LevelColor(double v, float alpha = 1)
{
    static constexpr Color map[] = {{0.30f, 0.34f, 0.42f}, {0.42f, 0.25f, 0.62f}, {0.85f, 0.28f, 0.42f}, {0.99f, 0.62f, 0.22f}, {1.00f, 0.95f, 0.65f}};
    const float x = (float)std::clamp(v, 0.0, 1.0) * 4;
    const int i = std::min((int)x, 3);
    Color c = gl::Mix(map[i], map[i + 1], x - i);
    c.a = alpha;
    return c;
}
// A mean square in Pa^2 between two levels in dB.
inline double Loudness(double square, double from, double to) { return std::clamp((10 * std::log10(std::max(square, 0.0) / 4e-10 + 1e-12) - from) / (to - from), 0.0, 1.0); }

struct Camera {
    double yaw = 2.35, pitch = 0.42, distance = 7.4;
    Vec3 target{-0.25, 0, 0.35};
    Vec3 Eye() const { return target + Vec3{std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)} * distance; }
};

// The preset as the scene shows it.
struct Model {
    preview::EngineGeometry geometry;
    Tubes tubes;
    // A silencer, a cooler or a filter round a pipe; a chamber where pipes meet.
    struct Can { std::string kind; Vec3 a, b, u, v; double halfU, halfV; int pipe; float inside; bool exhaust; };
    struct Chamber { Vec3 at; double radius; int pipe; float inside; bool exhaust; int node; };   // left here: those no drawn pipe reaches
    std::vector<Can> cans;
    std::vector<Chamber> chambers;
    // From each cylinder's port out to the air, pipe by pipe.
    struct Leg { int pipe; bool backwards; double length; };
    using Route = std::vector<Leg>;
    std::vector<Route> routes[2];     // exhaust, intake

    Model(const es::Preset& p, float sampleRate) : geometry(p, sampleRate)
    {
        for (bool exhaust : {true, false}) {
            const syn::Network& net = exhaust ? geometry.exhaust : geometry.intake;
            tubes.Add(net, exhaust);
            Cans(p, net, exhaust);
            const auto& at = (exhaust ? geometry.exhaustDrawing : geometry.intakeDrawing).nodes;
            for (const auto& n : net.Nodes()) {
                const auto where = at.find(n.name);
                if (n.kind != syn::NodeKind::Volume || where == at.end() || n.pipes.empty()) continue;
                const int pipe = n.pipes[0];
                const double r = std::cbrt(3 * n.litres * 1e-3 / (4 * kPi));
                chambers.push_back({where->second, std::clamp(r, 0.03, 0.13), pipe, &net.Nodes()[net.Pipes()[pipe].a] == &n ? 0.0f : 1.0f, exhaust, (int)(&n - net.Nodes().data())});
            }
            for (int c = 0; c < p.cylinders() && !net.Empty(); ++c) routes[exhaust ? 0 : 1].push_back(Out(net, c));
        }
        // The pipes run into one another and into the chambers; at a turbo or a blower they end.
        std::vector<char> skinned(chambers.size(), 0);
        const auto net = [&](bool exhaust) -> const syn::Network& { return exhaust ? geometry.exhaust : geometry.intake; };
        tubes.Join([&](bool exhaust, int node) -> std::optional<Tubes::Ball> {
            for (size_t i = 0; i < chambers.size(); ++i) if (chambers[i].exhaust == exhaust && chambers[i].node == node) { skinned[i] = 1; return Tubes::Ball{chambers[i].at, chambers[i].radius}; }
            return {};
        }, [&](bool exhaust, int node) {
            const auto& machines = exhaust ? net(true).Turbines() : net(false).Compressors();
            return std::find(machines.begin(), machines.end(), node) != machines.end() || node == net(exhaust).Blower();
        });
        for (size_t i = chambers.size(); i-- > 0;) if (skinned[i]) chambers.erase(chambers.begin() + i);
    }

private:
    static Route Out(const syn::Network& net, int cylinder)
    {
        const auto& pipes = net.Pipes();
        const auto& nodes = net.Nodes();
        std::vector<double> best(nodes.size(), 1e9);
        std::vector<int> from(nodes.size(), -1);
        std::priority_queue<std::pair<double, int>> todo;
        for (int i = 0; i < (int)nodes.size(); ++i) if (nodes[i].kind == syn::NodeKind::Port && nodes[i].cyl == cylinder) { best[i] = 0; todo.push({0.0, i}); }
        while (!todo.empty()) {
            const auto [minus, at] = todo.top();
            todo.pop();
            if (-minus > best[at]) continue;
            if (nodes[at].kind == syn::NodeKind::Open) {
                Route route;
                for (int n = at; from[n] >= 0;) {
                    const auto& p = pipes[from[n]];
                    route.push_back({from[n], p.a == n, p.len});
                    n = p.a == n ? p.b : p.a;
                }
                std::reverse(route.begin(), route.end());
                return route;
            }
            for (int k : nodes[at].pipes) {
                const int to = pipes[k].a == at ? pipes[k].b : pipes[k].a;
                if (nodes[to].kind == syn::NodeKind::Port || best[at] + pipes[k].len >= best[to]) continue;
                best[to] = best[at] + pipes[k].len;
                from[to] = k;
                todo.push({-best[to], to});
            }
        }
        return {};
    }
    void Cans(const es::Preset& p, const syn::Network& net, bool exhaust)
    {
        for (const auto& [section, row] : p.network) {
            if (section != (exhaust ? "geometry.exhaust" : "geometry.intake")) continue;
            const auto eq = row.find('='), bar = row.find('|');
            if (eq == std::string::npos || bar == std::string::npos || bar < eq) continue;
            std::string key, a, b, kind;
            std::istringstream(row.substr(0, eq)) >> key;
            if (syn::LowerCase(key) != "body") continue;
            std::istringstream ends(row.substr(eq + 1, bar - eq - 1)), values(row.substr(bar + 1));
            double at = 0, length = 0, width = 0, height = 0, roll = 0;
            if (!(ends >> a >> b) || !(values >> kind >> at >> length >> width >> height)) continue;
            values >> roll;
            const double unit = width > 2 ? 0.001 : 1;   // mm, or metres
            size_t t = 0;
            for (const auto& drawn : net.DrawnPipes()) {
                if (drawn.shape.samples.size() < 2 || !(drawn.shape.length > 0)) continue;
                while (t < tubes.tubes.size() && tubes.tubes[t].exhaust != exhaust) ++t;
                if (t >= tubes.tubes.size()) return;
                const auto& rings = tubes.tubes[t++].rings;
                if (syn::LowerCase(net.Nodes()[drawn.a].name) != syn::LowerCase(a) || syn::LowerCase(net.Nodes()[drawn.b].name) != syn::LowerCase(b)) continue;
                const auto ring = [&](double share) -> const Tubes::Ring& { return rings[(size_t)(std::clamp(share, 0.0, 1.0) * (rings.size() - 1) + 0.5)]; };
                const double half = 0.5 * length / drawn.shape.length;
                const auto &from = ring(at - half), &to = ring(at + half), &middle = ring(at);
                Vec3 along = to.at - from.at;
                if (along.Norm() < 1e-3) break;
                along = along * (1 / along.Norm());
                Vec3 side = std::fabs(along.z) < 0.95 ? Vec3{-along.y, along.x, 0} : Vec3{0, 1, 0};
                side = side * (1 / side.Norm());
                const Vec3 up = along.Cross(side);
                const double r = roll * kPi / 180;
                const Vec3 centre = (from.at + to.at) * 0.5;
                cans.push_back({syn::LowerCase(kind), centre - along * (0.5 * length), centre + along * (0.5 * length), side * std::cos(r) + up * std::sin(r),
                                up * std::cos(r) - side * std::sin(r), 0.5 * width * unit, 0.5 * height * unit, middle.pipe, middle.inside, exhaust});
                break;
            }
        }
    }
};

class Scene {
public:
    Camera camera;
    int show = kAll;
    bool strobe = false, body = true, ground = true, slice = false, engine = true, names = true;
    std::optional<Vec3> mic;          // the microphone, or the ears wherever they are: heard in the simulation and marked
    bool micShown = false, micHot = false;

    // For the scope: the last moments, or one engine cycle by crank angle when they fly past.
    std::array<std::vector<float>, kTraces> trace;
    std::array<float, kTraces> traceRef{};
    int traceAt = 0;
    bool traceCycle = false, micInside = false;

    void Start() { waves_.Start(); }
    void SetModel(std::shared_ptr<const Model> model) { model_ = std::move(model); ready_ = false; Fit(); if (closeUp_) AtEngine(); }
    // Looks at the car as a whole, or at the engine, wherever this car and the next have it.
    void View(double yaw, double pitch, double distance, bool atEngine)
    {
        camera = Camera{yaw, pitch, distance};
        size_ = 1;
        closeUp_ = atEngine;
        if (!atEngine) Fit();
        if (atEngine) AtEngine();
    }
    void SetTape(std::shared_ptr<WaveCapture> tape) { tape_ = std::move(tape); }
    const Model* Get() const { return model_.get(); }
    bool Playing() const { return ready_; }
    bool Drawable() const { return model_ && !model_->tubes.tubes.empty(); }
    bool Fast() const { return fast_; }
    bool Levels() const { return mode_ == kLevels; }
    bool Behind() const { return behind_; }
    double Time() const { return time_; }
    double Crank() const { return ready_ ? Turned(WaveCapture::kCrank, 720) : 0; }
    double AirStep() const { return step_; }

    // To the moment heard, dt seconds of real time after the last picture.
    void Advance(double time, double rate, double dt)
    {
        if (!model_ || !tape_) return;
        waves_.Ask(Wanted(time, rate));
        Take(time, dt);
    }
    // The same without the thread, finished when it returns.
    void Compute(double time, double rate, double dt)
    {
        waves_.Ask(Wanted(time, rate));
        waves_.Work(1e9);
        Take(time, dt);
    }

    void Draw(gl::Rect view, int width, int height, const gl::Fonts& fonts)
    {
        view_ = view;
        glEnable(GL_SCISSOR_TEST);
        glViewport((int)view.x, (int)(height - view.Bottom()), (int)view.w, (int)view.h);
        glScissor((int)view.x, (int)(height - view.Bottom()), (int)view.w, (int)view.h);
        const Color back = gl::Hex(0x0C1118);
        glClearColor(back.r, back.g, back.b, 1);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        labels_.clear();
        if (view.w > 1 && view.h > 1) {
            Look(view.w / view.h);
            Road();
            if (model_ && ready_) {
                Wheels();
                if (engine) { Engine(); Turbo(); Blower(); Gearbox(); Ancillaries(); }
                Gas();
                if (ground) Paint(kGround, 0.85f, 0.06f);
                Glass();
                if (slice) Paint(kSlice, 0.70f, 0);
                if (body) Body();
                Glow();
            }
            if (model_) Mic();
        }
        glDisable(GL_SCISSOR_TEST);
        glViewport(0, 0, width, height);
        gl::Flat(width, height);
        std::stable_sort(labels_.begin(), labels_.end(), [](const Label& a, const Label& b) { return a.rank < b.rank; });
        std::vector<gl::Rect> taken;
        for (const Label& l : labels_) {   // the first come first
            const float w = fonts.small.Width(l.text), h = (float)fonts.small.Height(), x = std::clamp(l.x - w / 2, view.x + 6, std::max(view.x + 6, view.Right() - w - 6));
            const gl::Rect box{x - 6, l.y - h - 9, w + 12, h + 4};
            if (std::any_of(taken.begin(), taken.end(), [&](const gl::Rect& r) { return box.x < r.Right() && r.x < box.Right() && box.y < r.Bottom() && r.y < box.Bottom(); })) continue;
            taken.push_back(box);
            gl::Round(box, 4, gl::Hex(0x0C1118, 0.72f));
            fonts.small.Draw(x, box.y + 2, l.text, gl::Hex(0xDCE5EF));
        }
    }

    // The pressure along the way from the intake's mouth through a cylinder to the tailpipe: metres from the valves
    // (the intake's negative), and the pressure against the side's scale.
    struct Reading { float metres, value; bool joint; };
    std::vector<Reading> Along(int cylinder) const
    {
        std::vector<Reading> out;
        if (!ready_) return out;
        for (int side : {1, 0}) {
            if (cylinder >= (int)model_->routes[side].size()) continue;
            std::vector<Reading> way;
            double gone = 0;
            for (const Model::Leg& leg : model_->routes[side][cylinder]) {
                const int n = std::max(2, (int)std::ceil(leg.length / 0.03));
                for (int i = 0; i <= n; ++i) {
                    const float x = (float)i / n;
                    way.push_back({(float)((gone + leg.length * x) * (side ? -1 : 1)), (float)(GasPressure(side == 0, leg.pipe, leg.backwards ? 1 - x : x) / Scale(side == 0)), i == 0 && gone > 0});
                }
                gone += leg.length;
            }
            if (side) std::reverse(way.begin(), way.end());
            out.insert(out.end(), way.begin(), way.end());
        }
        return out;
    }
    // Which cylinder's valves matter most now: the one whose exhaust stroke is under way.
    int Exhausting() const
    {
        int best = 0;
        double lift = -1;
        for (int i = 0; ready_ && i < model_->geometry.preset.cylinders(); ++i)
            if (const double l = preview::ValveLift(model_->geometry.preset, Age(i), false); l > lift) { lift = l; best = i; }
        return best;
    }

    // Where a point of the window meets the horizontal plane at height z.
    bool OnPlane(float x, float y, double z, Vec3& at) const
    {
        const double u = (2 * (x - view_.x) / view_.w - 1) * kTan * view_.w / view_.h, v = (1 - 2 * (y - view_.y) / view_.h) * kTan;
        const Vec3 ray = f_ + r_ * u + u_ * v;
        if (ray.z > -1e-3 && camera.Eye().z > z) return false;
        const double t = (z - camera.Eye().z) / ray.z;
        if (t <= 0) return false;
        at = camera.Eye() + ray * t;
        return true;
    }
    bool OnScreen(Vec3 p, float& x, float& y) const
    {
        const Vec3 d = p - camera.Eye();
        const double deep = d.Dot(f_);
        if (deep < 0.05) return false;
        x = (float)(view_.x + view_.w * (0.5 + 0.5 * d.Dot(r_) / (deep * kTan * view_.w / view_.h)));
        y = (float)(view_.y + view_.h * (0.5 - 0.5 * d.Dot(u_) / (deep * kTan)));
        return true;
    }

private:
    static constexpr double kTan = 0.3640;   // half the view's height
    enum Mode { kWaves, kStrobe, kLevels };
    struct Label { float x, y; std::wstring text; int rank; };
    std::shared_ptr<const Model> model_;
    std::shared_ptr<WaveCapture> tape_;
    Waves waves_;

    // What this picture shows, taken from the waves' thread.
    Mode mode_ = kWaves;
    bool ready_ = false, fast_ = false, behind_ = false;
    double time_ = 0, step_ = 1e-4, strobeAt_ = 0;
    std::shared_ptr<const Air::Shape> shape_;
    Tape shown_;
    Tape::Between at_{};
    std::vector<float> frame_[2], mean_, power_, heard_;
    Pressures sheet_;
    std::vector<std::array<float, 3>> place_[kSheets];
    std::vector<Color> color_;
    std::vector<double> lineRef_;     // per pipe: the pressure shown at full colour
    double pipeRef_[2] = {}, airRef_ = 0;

    std::vector<std::vector<double>> glow_;   // per tube and ring, what Gas showed
    mutable std::vector<std::array<float, 7>> skin_;   // a joint's points as drawn: colour, place
    bool closeUp_ = false;
    std::vector<Label> labels_;
    gl::Rect view_;
    Vec3 f_{1, 0, 0}, r_{0, -1, 0}, u_{0, 0, 1};

    double size_ = 1;                     // how much further off than a car this one is looked at
    void Fit()
    {
        const bool truck = model_ && model_->geometry.preset.truckBody == 1;
        const double size = truck ? 1.75 : 1.0;
        if (size == size_) return;
        if (!closeUp_) {
            camera.distance *= size / size_;
            camera.target = truck ? Vec3{-1.9, 0, 1.3} : Camera{}.target;
        }
        size_ = size;
    }
    void AtEngine()
    {
        if (!model_ || model_->geometry.cylinderBases.empty()) return;
        Vec3 sum;
        for (const Vec3& b : model_->geometry.cylinderBases) sum = sum + b;
        camera.target = sum * (1.0 / model_->geometry.cylinderBases.size());
    }
    Waves::Want Wanted(double time, double rate) const
    {
        return {tape_, std::shared_ptr<const es::Preset>(model_, &model_->geometry.preset), time, rate, show, mic};
    }
    void Take(double time, double dt)
    {
        strobeAt_ = std::fmod(strobeAt_ + 90 * dt, 720.0);
        bool fits = false;
        waves_.Look([&](const Waves::Shown& s) {
            const Model& m = *model_;
            fits = s.shape && s.tape && s.tape->lines.size() == m.geometry.exhaust.Pipes().size() + m.geometry.intake.Pipes().size() &&
                   (int)s.mean.size() == s.tape->motionOffset;
            if (!fits) return;
            if (shape_ != s.shape) {
                shape_ = s.shape;
                for (int i = 0; i < kSheets; ++i) place_[i] = shape_->Of(i).place;
            }
            shown_.raw = s.tape;
            fast_ = s.fast; behind_ = s.behind; micInside = s.micInside; step_ = s.step;
            mean_ = s.mean; power_ = s.power; heard_ = s.heard;
            mode_ = !s.fast ? kWaves : strobe ? kStrobe : kLevels;
            traceCycle = s.fast;
            if (mode_ == kLevels) { sheet_ = s.level; time_ = s.time; }
            else {
                const Pressures *a = &s.before, *b = &s.now;
                double t0 = s.time - s.step, t1 = s.time, part = std::clamp((time - t0) / s.step, 0.0, 1.0);
                if (mode_ == kStrobe) {
                    const double x = strobeAt_ / 720 * CycleMap::kSteps;
                    const int i = (int)x % CycleMap::kSteps, j = (i + 1) % CycleMap::kSteps;
                    if (s.cycle.time[i] >= 0 && s.cycle.time[j] >= 0) {
                        a = &s.cycle.air[i]; b = &s.cycle.air[j];
                        t0 = s.cycle.time[i]; t1 = s.cycle.time[j]; part = x - std::floor(x);
                        if (std::fabs(t1 - t0) > 0.03) t1 = t0;   // one angle is a cycle older than the other
                    }
                }
                time_ = t0 + (t1 - t0) * part;
                for (int i = 0; i < kSheets; ++i) {
                    sheet_[i].resize((*a)[i].size());
                    for (size_t k = 0; k < sheet_[i].size(); ++k) sheet_[i][k] = (float)((*a)[i][k] + ((*b)[i][k] - (*a)[i][k]) * part);
                }
            }
            shape_->Finish(sheet_);
            for (int i = 0; i < kTraces; ++i) {
                if (s.fast) {
                    trace[i].resize(CycleMap::kSteps + 1);
                    for (int k = 0; k <= CycleMap::kSteps; ++k) trace[i][k] = s.cycle.trace[k % CycleMap::kSteps][i];
                } else trace[i] = s.trace[i];
            }
            traceRef = s.traceRef; traceAt = s.traceAt;
        });
        if (!fits) { ready_ = false; return; }
        const Tape::Between at = shown_.At(time_);   // copied: the engine goes on writing
        const int n = shown_.raw->stride;
        frame_[0].assign(at.a, at.a + n); frame_[1].assign(at.b, at.b + n);
        at_ = {frame_[0].data(), frame_[1].data(), at.t};
        const double follow = ready_ ? 1 - std::exp(-dt / 0.3) : 1;
        double sum[2] = {}, count[2] = {};
        for (const auto& l : shown_.raw->lines) for (int i = 0; i < l.points; ++i) { sum[!l.exhaust] += power_[l.offset + i]; ++count[!l.exhaust]; }
        for (int i = 0; i < 2; ++i) pipeRef_[i] += (std::max(2.4 * std::sqrt(sum[i] / std::max(count[i], 1.0)), 50.0) - pipeRef_[i]) * follow;
        // Each pipe mostly on its own scale: past the turbine and the silencer a wave is a tenth of what it was, and still
        // the one that is heard.
        const auto& lines = shown_.raw->lines;
        if (lineRef_.size() != lines.size()) lineRef_.assign(lines.size(), 0.0);
        for (size_t k = 0; k < lines.size(); ++k) {
            double own = 0;
            for (int i = 0; i < lines[k].points; ++i) own += power_[lines[k].offset + i];
            const double want = std::max(2.2 * std::pow(own / lines[k].points, 0.5 * 0.8) * std::pow(pipeRef_[!lines[k].exhaust] / 2.4, 0.2), 20.0);
            lineRef_[k] += (want - lineRef_[k]) * (lineRef_[k] > 0 ? follow : 1);
        }
        double most = 0;
        for (size_t i = 0; i < heard_.size(); ++i) if (show == kAll || show == ShowOf(shown_.raw->sources[i].kind)) most = std::max(most, (double)heard_[i]);
        airRef_ += (std::max(1.75 * std::sqrt(most), 1e-3) - airRef_) * follow;   // full colour some 1.6 m from the loudest
        ready_ = true;
    }

    // ---- values at the moment shown ----
    double Turned(WaveCapture::Motion what, double turn = 1) const { return Tape::Turning(at_, shown_.raw->motionOffset + what, turn); }
    int Offset(bool exhaust, int pipe) const { return pipe + (exhaust ? 0 : (int)model_->geometry.exhaust.Pipes().size()); }
    // The gas in a pipe: its pressure about the mean, or how much it swings when waves are a blur.
    double GasPressure(bool exhaust, int pipe, double inside) const
    {
        const auto& line = shown_.raw->lines[Offset(exhaust, pipe)];
        const double x = inside * (line.points - 1);
        const int k = std::clamp((int)x, 0, line.points - 2), a = line.offset + k;
        const double t = x - k;
        if (mode_ == kLevels) return std::sqrt(power_[a] + (power_[a + 1] - power_[a]) * t);
        return (at_(a) - mean_[a]) * (1 - t) + (at_(a + 1) - mean_[a + 1]) * t;
    }
    double Scale(bool exhaust) const { return pipeRef_[exhaust ? 0 : 1]; }
    // How far a tube swells and its colour: -1..1 as a wave, 0..1 as a level.
    double GasShare(bool exhaust, int pipe, double inside) const
    {
        const double p = GasPressure(exhaust, pipe, inside);
        return mode_ == kLevels ? Loudness(p * p, 142, 186) : Compress(p / lineRef_[Offset(exhaust, pipe)]);
    }
    Color GasColor(double share, float alpha = 1) const { return mode_ == kLevels ? LevelColor(share, alpha) : PressureColor(share, alpha); }
    // A part's own colour lit by the sound it sends out.
    Color Sounding(Color base, WaveCapture::Kind kind) const
    {
        for (const auto& s : shown_.raw->sources) if (s.kind == kind) return Sounding(base, s);
        return base;
    }
    Color Sounding(Color base, const WaveCapture::Source& s) const
    {
        const double square = power_[s.offset], level = Loudness(square, 45, 118);
        if (level <= 0) return base;
        Color c;
        if (mode_ == kLevels) c = gl::Mix(base, LevelColor(level), (float)(0.85 * level));
        else {
            const double v = Compress((at_(s.offset) - mean_[s.offset]) / (2.4 * std::sqrt(square)));
            c = gl::Mix(base, PressureColor(std::copysign(0.45 + 0.45 * std::fabs(v), v)), (float)(std::fabs(v) * std::min(1.0, 0.35 + level)));
        }
        c.a = base.a;
        return c;
    }

    static void Put(Vec3 p) { glVertex3d(p.x, p.y, p.z); }
    static void Face(Vec3 n) { glNormal3d(n.x, n.y, n.z); }
    void Look(double aspect)
    {
        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        const double nearZ = 0.1, farZ = 90, top = nearZ * kTan;
        glFrustum(-top * aspect, top * aspect, -top, top, nearZ, farZ);
        glMatrixMode(GL_MODELVIEW);
        const Vec3 eye = camera.Eye();
        f_ = camera.target - eye; f_ = f_ * (1 / f_.Norm());
        r_ = f_.Cross({0, 0, 1}); r_ = r_ * (1 / r_.Norm());
        u_ = r_.Cross(f_);
        const double m[16] = {r_.x, u_.x, -f_.x, 0, r_.y, u_.y, -f_.y, 0, r_.z, u_.z, -f_.z, 0, -r_.Dot(eye), -u_.Dot(eye), f_.Dot(eye), 1};
        glLoadMatrixd(m);
        const float light[] = {(float)-f_.x, (float)-f_.y, (float)(0.8 - f_.z), 0}, dim[] = {0.52f, 0.52f, 0.52f, 1}, bright[] = {0.68f, 0.68f, 0.68f, 1};
        glLightfv(GL_LIGHT0, GL_POSITION, light);
        glLightfv(GL_LIGHT0, GL_DIFFUSE, bright);
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, dim);
        glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, 1);
        glEnable(GL_LIGHT0); glEnable(GL_COLOR_MATERIAL); glEnable(GL_NORMALIZE);
        glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
        glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LEQUAL); glShadeModel(GL_SMOOTH);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    // The road with a line every metre, fading out.
    static void Road()
    {
        glDisable(GL_LIGHTING); glEnable(GL_BLEND);
        glLineWidth(1);
        glBegin(GL_LINES);
        const auto shade = [](double d) { glColor4f(0.45f, 0.58f, 0.72f, (float)(0.17 * std::max(0.0, 1 - d / 13))); };
        for (int i = -12; i <= 12; ++i) for (int j = -12; j < 12; ++j) {
            const double d0 = std::hypot(i, j), d1 = std::hypot(i, j + 1);
            shade(d0); glVertex3d(i, j, 0); shade(d1); glVertex3d(i, j + 1, 0);
            shade(d0); glVertex3d(j, i, 0); shade(d1); glVertex3d(j + 1, i, 0);
        }
        glEnd();
        glDisable(GL_BLEND);
    }
    static void Ring(Vec3 at, Vec3 axis, double radius, double thick, int around = 28)
    {
        Vec3 u = axis.Cross(std::fabs(axis.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
        u = u * (1 / u.Norm());
        const Vec3 v = axis.Cross(u);
        constexpr int sides = 10;
        for (int i = 0; i < around; ++i) {
            glBegin(GL_TRIANGLE_STRIP);
            for (int s = 0; s <= sides; ++s) for (int k = 0; k < 2; ++k) {
                const double a = (i + k) * 2 * kPi / around, b = s * 2 * kPi / sides;
                const Vec3 r = u * std::cos(a) + v * std::sin(a), n = r * std::cos(b) + axis * std::sin(b);
                Face(n); Put(at + r * radius + n * thick);
            }
            glEnd();
        }
    }
    // Blades or teeth round an axis, turned by `turn` turns.
    static void Blades(Vec3 at, Vec3 axis, int count, double inner, double outer, double width, double twist, double turn)
    {
        Vec3 u = axis.Cross(std::fabs(axis.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
        u = u * (1 / u.Norm());
        const Vec3 v = axis.Cross(u);
        glBegin(GL_QUADS);
        for (int i = 0; i < count; ++i) {
            const double a = ((double)i / count + turn) * 2 * kPi, b = a + twist;
            const Vec3 r0 = u * std::cos(a) + v * std::sin(a), r1 = u * std::cos(b) + v * std::sin(b), h = axis * (0.5 * width);
            Vec3 n = (r0 * outer - r0 * inner).Cross(axis + (r1 - r0) * 0.5);
            n = n * (1 / std::max(n.Norm(), 1e-9));
            Face(n);
            Put(at + r0 * inner - h); Put(at + r0 * outer - h); Put(at + r1 * outer + h); Put(at + r1 * inner + h);
        }
        glEnd();
    }
    // A closed shell with a rounded box for its section, from a to b.
    static void Shell(Vec3 a, Vec3 b, Vec3 u, Vec3 v, double halfU, double halfV, double power)
    {
        constexpr int sides = 32;
        const auto rim = [&](int i) {
            const double t = i * 2 * kPi / sides, c = std::cos(t), s = std::sin(t);
            return u * (halfU * std::copysign(std::pow(std::fabs(c), power), c)) + v * (halfV * std::copysign(std::pow(std::fabs(s), power), s));
        };
        glBegin(GL_TRIANGLE_STRIP);
        for (int i = 0; i <= sides; ++i) {
            const double t = i * 2 * kPi / sides;
            Vec3 n = u * (std::cos(t) / halfU) + v * (std::sin(t) / halfV);
            Face(n * (1 / n.Norm())); Put(a + rim(i)); Put(b + rim(i));
        }
        glEnd();
        for (const Vec3& end : {a, b}) {
            const Vec3 n = &end == &a ? a - b : b - a;
            glBegin(GL_TRIANGLE_FAN);
            Face((end.x == a.x && end.y == a.y && end.z == a.z ? a - b : b - a) * (1 / std::max(n.Norm(), 1e-9)));
            Put(end);
            for (int i = 0; i <= sides; ++i) Put(end + rim(i));
            glEnd();
        }
    }
    static void Ball(Vec3 at, double r)
    {
        for (int k = 0; k < 12; ++k) {
            const double a = (k / 12.0 - 0.5) * kPi, b = ((k + 1) / 12.0 - 0.5) * kPi;
            Tube(at + Vec3{0, 0, r * std::sin(a)}, at + Vec3{0, 0, r * std::sin(b)}, r * std::cos(a), r * std::cos(b), false);
        }
    }

    void Wheels()
    {
        const syn::CarBody& car = shape_->car;
        const double turn = Turned(WaveCapture::kWheels) * 2 * kPi;
        glEnable(GL_LIGHTING); glDisable(GL_BLEND);
        for (bool rear : {false, true}) for (double side : {-1.0, 1.0}) {
            const double x = car.Axle(rear);
            const Vec3 in{x, side * (car.side - car.TyreIn(rear)), car.wheel}, out{x, side * (car.side - 0.03), car.wheel}, d{0, side, 0};
            const auto spoke = [&](double a) { return Vec3{std::sin(a + turn), 0, std::cos(a + turn)}; };   // over the top forwards
            gl::Set(Sounding({0.13f, 0.14f, 0.16f}, rear ? WaveCapture::kRearTyres : WaveCapture::kFrontTyres));
            Tube(in, out, car.wheel, car.wheel, false);
            for (int face = 0; face < 2; ++face) {   // the tyre's sides
                const Vec3 c = face ? out : in;
                Face(face ? d : d * -1.0);
                glBegin(GL_TRIANGLE_STRIP);
                for (int i = 0; i <= 28; ++i) {
                    const Vec3 u = spoke(i * 2 * kPi / 28);
                    Put(c + u * car.wheel); Put(c + u * (0.70 * car.wheel));
                }
                glEnd();
            }
            gl::Set(Sounding({0.42f, 0.43f, 0.46f}, rear ? WaveCapture::kRearBrakes : WaveCapture::kFrontBrakes));
            const Vec3 disc = out + d * -0.13;
            Tube(disc, disc + d * 0.028, 0.52 * car.wheel, 0.52 * car.wheel, true);
            glColor3f(0.62f, 0.20f, 0.16f);
            const Vec3 pad{rear ? 0.42 * car.wheel : -0.42 * car.wheel, 0, 0.08};   // the caliper stands still
            Tube(disc + pad + d * -0.03, disc + pad + d * 0.06, 0.045, 0.045, true);
            glColor3f(0.46f, 0.49f, 0.54f);
            const Vec3 hub = out + d * -0.03;
            Tube(in, out, 0.70 * car.wheel, 0.70 * car.wheel, false);
            for (int i = 0; i < 7; ++i) Tube(hub, hub + spoke(i * 2 * kPi / 7) * (0.70 * car.wheel), 0.026, 0.020, false);
            Tube(hub + d * -0.03, hub + d * 0.01, 0.055, 0.050, true);
            if (side * camera.Eye().y > 0) {
                if (Running(rear ? WaveCapture::kRearTyres : WaveCapture::kFrontTyres)) Name({x, side * car.side, 0.02}, rear ? L"Rear tyres" : L"Front tyres", 3);
                if (Running(rear ? WaveCapture::kRearBrakes : WaveCapture::kFrontBrakes)) Name(disc + Vec3{0, 0, 0.17}, rear ? L"Rear brakes" : L"Front brakes", 3);
            }
        }
    }
    bool Running(WaveCapture::Kind kind) const
    {
        for (const auto& s : shown_.raw->sources) if (s.kind == kind) return Loudness(power_[s.offset], 45, 118) > 0;
        return false;
    }
    void Vertices(int sheet) const
    {
        const auto& index = shape_->Of(sheet).index;
        if (index.empty()) return;
        glEnableClientState(GL_VERTEX_ARRAY); glEnableClientState(GL_COLOR_ARRAY);
        glVertexPointer(3, GL_FLOAT, 0, place_[sheet].data());
        glColorPointer(4, GL_FLOAT, 0, color_.data());
        glDrawElements(GL_TRIANGLES, (GLsizei)index.size(), GL_UNSIGNED_INT, index.data());
        glDisableClientState(GL_VERTEX_ARRAY); glDisableClientState(GL_COLOR_ARRAY);
    }
    // The body's skin, coloured by the pressure on it: its far side first, then the near one. Close up it clears.
    void Body()
    {
        const Vec3 eye = camera.Eye();
        const float clear = (float)std::clamp((camera.distance - 2.0) / 2.0, 0.12, 1.0);
        const auto& value = sheet_[kSkin];
        color_.resize(value.size());
        for (size_t i = 0; i < value.size(); ++i) {
            const auto& p = place_[kSkin][i];
            const Vec3 to = Vec3{p[0], p[1], p[2]} - eye;
            const double facing = std::fabs(to.Dot(shape_->skinNormal[i])) / to.Norm();
            const double a = mode_ == kLevels ? Loudness(value[i], 88, 128) : Soften(0.7 * value[i] / airRef_);
            const float base = shape_->skinBase[i], size = (float)std::fabs(a), edge = (float)std::pow(1 - facing, 2);
            const float there = std::min(base / 0.10f, 1.0f);
            const Color rest{0.55f, 0.66f, 0.80f, clear * (0.6f * base + 0.34f * edge * there)};
            const Color lit = mode_ == kLevels ? LevelColor(0.2 + 0.8 * size) : PressureColor(std::copysign(0.45 + 0.4 * size, a));
            color_[i] = gl::Mix(rest, {lit.r, lit.g, lit.b, clear * there * (0.16f + 0.22f * size)}, size);
        }
        glDisable(GL_LIGHTING); glEnable(GL_BLEND); glDepthMask(GL_FALSE); glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT); Vertices(kSkin);
        glCullFace(GL_BACK); Vertices(kSkin);
        glDisable(GL_CULL_FACE); glDepthMask(GL_TRUE); glDisable(GL_BLEND);
    }
    // A sheet through the simulated air.
    void Paint(int sheet, float strength, float relief)
    {
        const bool flat = relief > 0;
        const auto& value = sheet_[sheet];
        const Air::Box& box = shape_->box;
        color_.resize(value.size());
        for (size_t i = 0; i < value.size(); ++i) {
            auto& p = place_[sheet][i];
            const double a = mode_ == kLevels ? Loudness(value[i], 84, 128) : Soften(value[i] / airRef_), size = std::fabs(a);
            double edge = std::min(p[0] - box.x0, box.x1 - p[0]);
            edge = std::min(edge, flat ? box.y1 - std::fabs(p[1]) : box.z1 - p[2]);
            edge = std::clamp(edge / 1.1, 0.0, 1.0);
            color_[i] = mode_ == kLevels ? LevelColor(a, (float)(strength * size * edge)) : PressureColor(std::copysign(0.42 + 0.5 * size * size, a), (float)(strength * size * edge));
            if (flat) p[2] = (float)(0.012 + relief * (mode_ == kLevels ? 0.3 * size : 1 + a) * edge * size);
        }
        glDisable(GL_LIGHTING); glEnable(GL_BLEND); glDepthMask(GL_FALSE);
        Vertices(sheet);
        glDepthMask(GL_TRUE); glDisable(GL_BLEND);
    }
    void Name(Vec3 at, const std::wstring& text, int rank = 1)
    {
        float x, y;
        if (names && camera.distance < (rank > 2 ? 9 : 14) * size_ && OnScreen(at, x, y) && view_.Has(x, y)) labels_.push_back({x, y, text, rank});
    }
    void Mic()
    {
        if (!mic || !micShown) return;
        const Vec3 p = *mic;
        glDisable(GL_LIGHTING); glEnable(GL_BLEND);
        glLineWidth(1.5f);
        glColor4f(0.55f, 0.77f, 1.0f, 0.8f);
        glBegin(GL_LINES); Put({p.x, p.y, 0}); Put(p); glEnd();
        glBegin(GL_LINE_LOOP);
        for (int i = 0; i < 40; ++i) glVertex3d(p.x + 0.16 * std::cos(i * kPi / 20), p.y + 0.16 * std::sin(i * kPi / 20), 0.005);
        glEnd();
        glEnable(GL_LIGHTING); glDisable(GL_BLEND);
        const double r = micHot ? 0.10 : 0.08;
        glColor3f(0.55f, 0.77f, 1.0f);
        Ball(p, r);
        Name(p + Vec3{0, 0, r}, L"Microphone");
    }

    // ---- the gas: a thread of pressure inside every pipe, thick and bright where a wave is ----
    void Gas()
    {
        glDisable(GL_LIGHTING);   // it shines by itself
        const Tubes& t = model_->tubes;
        glow_.resize(t.tubes.size());
        for (size_t k = 0; k < t.tubes.size(); ++k) {
            const auto& tube = t.tubes[k];
            glow_[k].resize(tube.rings.size());
            for (size_t i = 0; i < tube.rings.size(); ++i) glow_[k][i] = GasShare(tube.exhaust, tube.rings[i].pipe, tube.rings[i].inside);
        }
        // Each pipe is shown against its own usual pressure: where they meet they ease to one value.
        for (const auto& m : t.meetings) {
            const auto end = [&](Tubes::End e, size_t i) -> double& { auto& v = glow_[e.tube]; return e.last ? v[v.size() - 1 - i] : v[i]; };
            double sum = 0, area = 0;
            for (const auto& e : m.ends) { const double r = t.At(e, 0).radius; sum += r * r * end(e, 0); area += r * r; }
            for (const auto& e : m.ends) {
                const double off = sum / area - end(e, 0);
                for (size_t i = 0; i < glow_[e.tube].size(); ++i) {
                    const double ease = t.Near(e, (int)i, 0.16, m.inside);
                    if (ease <= 0) break;
                    end(e, i) += off * ease;
                }
            }
        }
        for (size_t k = 0; k < t.tubes.size(); ++k) {
            const auto& tube = t.tubes[k];
            const auto& v = glow_[k];
            for (int i = t.cut[k][0]; i < t.cut[k][1]; ++i) {
                glBegin(GL_TRIANGLE_STRIP);
                for (int s = 0; s <= Tubes::kSides; ++s) {
                    const double a = s * 2 * kPi / Tubes::kSides;
                    for (int j = i; j <= i + 1; ++j) {
                        const auto& ring = tube.rings[j];
                        const Vec3 out = ring.u * std::cos(a) + ring.v * std::sin(a);
                        gl::Set(GasColor(v[j]));
                        Put(ring.at + out * (ring.radius * (0.62 + 0.36 * v[j])));
                    }
                }
                glEnd();
            }
        }
        for (const auto& joint : t.joints) Skin(joint, [&](const Tubes::Point& p, Color& c) {
            double v = 0;
            for (const auto& h : p.holds) if (h.weight > 0) v += h.weight * (glow_[h.tube][h.ring] * (1 - h.t) + glow_[h.tube][h.ring + 1] * h.t);
            c = GasColor(v);
            return p.axis + (p.at - p.axis) * (0.62 + 0.36 * v);
        });
        for (const auto& c : model_->chambers) {
            const double share = GasShare(c.exhaust, c.pipe, c.inside);
            gl::Set(GasColor(share));
            Ball(c.at, c.radius * (0.55 + 0.25 * share));
        }
        glEnable(GL_LIGHTING);
        bool outlet = false;
        for (const auto& s : shown_.raw->sources) {
            if (s.kind == WaveCapture::kExhaustEnd && !outlet) { outlet = true; Name(s.at + Vec3{0, 0, 0.06}, L"Exhaust outlet"); }
            if (s.kind == WaveCapture::kIntakeEnd) Name(s.at + Vec3{0, 0, 0.08}, L"Intake mouth");
        }
    }
    // A joint's skin; place gives each of its points a colour and where it is.
    template <class Place> void Skin(const Tubes::Joint& joint, Place place) const
    {
        skin_.resize(joint.points.size());
        for (size_t i = 0; i < skin_.size(); ++i) {
            Color c{1, 1, 1};
            const Vec3 at = place(joint.points[i], c);
            skin_[i] = {c.r, c.g, c.b, c.a, (float)at.x, (float)at.y, (float)at.z};
        }
        glEnableClientState(GL_VERTEX_ARRAY); glEnableClientState(GL_COLOR_ARRAY);
        glColorPointer(4, GL_FLOAT, sizeof skin_[0], skin_[0].data());
        glVertexPointer(3, GL_FLOAT, sizeof skin_[0], skin_[0].data() + 4);
        glDrawElements(GL_TRIANGLES, (GLsizei)joint.corners.size(), GL_UNSIGNED_INT, joint.corners.data());
        glDisableClientState(GL_COLOR_ARRAY); glDisableClientState(GL_VERTEX_ARRAY);
    }
    // The waves shining through the metal and the body: a band of light along each pipe, always facing the eye.
    void Glow() const
    {
        const Vec3 eye = camera.Eye();
        const double shine = std::clamp(0.08 * camera.distance, 0.10, 0.55);   // close up the pipes themselves are plain to see
        glDisable(GL_LIGHTING); glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE); glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE);
        // Where pipes meet, their bands lie over one another: together they shine as one.
        std::vector<std::vector<double>> share(glow_.size());
        for (size_t t = 0; t < glow_.size(); ++t) share[t].assign(glow_[t].size(), 1.0);
        for (const auto& m : model_->tubes.meetings) if (m.skin) for (const auto& e : m.ends) {
            auto& s = share[e.tube];
            for (size_t i = 0; i < s.size(); ++i) s[e.last ? s.size() - 1 - i : i] *= 1 - (1 - 1.0 / m.ends.size()) * model_->tubes.Near(e, (int)i, 0.12, m.inside);
        }
        for (size_t t = 0; t < glow_.size(); ++t) {
            const auto& rings = model_->tubes.tubes[t].rings;
            std::vector<Vec3> side(rings.size());
            for (size_t i = 0; i < rings.size(); ++i) {
                const Vec3 across = rings[i].v.Cross(rings[i].u).Cross(rings[i].at - eye);
                side[i] = across * (1 / std::max(across.Norm(), 1e-9));
                if (i && side[i].Dot(side[i - 1]) < 0) side[i] = side[i] * -1.0;
            }
            for (int pass = 0; pass < 3; ++pass) for (size_t i = 1; i + 1 < side.size(); ++i) side[i] = (side[i - 1] + side[i] * 2.0 + side[i + 1]) * 0.25;   // tight bends
            // Seen along itself a pipe's band would lie on itself: it fades there.
            std::vector<double> faced(rings.size(), 1.0);
            for (size_t i = 0; i < rings.size(); ++i) {
                const Vec3 to = rings[i].at - eye;
                faced[i] = std::min(1.0, 1.6 * rings[i].u.Cross(rings[i].v).Cross(to).Norm() / std::max(to.Norm(), 1e-9));
            }
            std::vector<double> wide(rings.size());
            for (double edge : {-1.0, 1.0}) {
                // On the inside of a bend it is no wider than the bend, or it would fold over into a fan of light.
                for (size_t i = 0; i < rings.size(); ++i) wide[i] = 0.035 + rings[i].radius * (1 + 1.5 * std::fabs(glow_[t][i]));
                const auto step = [&](size_t i) { const Vec3 to = rings[i].at - eye, d = rings[i + 1].at - rings[i].at; return d - to * (d.Dot(to) / to.Dot(to)); };
                for (size_t i = 0; i + 1 < rings.size(); ++i) {
                    const Vec3 along = step(i);
                    const double closing = -(side[i + 1] - side[i]).Dot(along) * edge;
                    if (closing <= 0) continue;
                    const double most = 0.9 * along.Dot(along) / closing;
                    wide[i] = std::min(wide[i], most);
                    wide[i + 1] = std::min(wide[i + 1], most);
                }
                for (size_t i = 0; i + 1 < rings.size(); ++i) wide[i + 1] = std::min(wide[i + 1], wide[i] + step(i).Norm());
                for (size_t i = rings.size() - 1; i-- > 0;) wide[i] = std::min(wide[i], wide[i + 1] + step(i).Norm());
                glBegin(GL_TRIANGLE_STRIP);
                for (size_t i = 0; i < rings.size(); ++i) {
                    const double size = std::fabs(glow_[t][i]);
                    Color c = GasColor(glow_[t][i]);
                    c.a = (float)(shine * size * share[t][i] * faced[i]);
                    gl::Set(c); Put(rings[i].at);
                    c.a = 0;
                    gl::Set(c); Put(rings[i].at + side[i] * (edge * wide[i]));
                }
                glEnd();
            }
        }
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDisable(GL_BLEND); glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);
    }
    // Glass brightens where it is seen edge on.
    float Edge(Vec3 at, Vec3 normal, float least) const
    {
        const Vec3 to = at - camera.Eye();
        const double facing = std::min(1.0, std::fabs(to.Dot(normal)) / std::max(to.Norm(), 1e-6));
        return least + (0.55f - least) * (float)std::pow(1 - facing, 2);
    }
    void Glazed(Vec3 at, Vec3 normal, Color c, float least) const
    {
        c.a = Edge(at, normal, least);
        gl::Set(c);
        Put(at);
    }
    // The metal round the gas, seen through, lit by its own ringing; the cans and the chambers; the engine's castings.
    void Glass()
    {
        glDisable(GL_LIGHTING); glEnable(GL_BLEND); glDepthMask(GL_FALSE);
        const Tubes& t = model_->tubes;
        std::vector<std::vector<Color>> metal(t.tubes.size());
        for (size_t k = 0; k < t.tubes.size(); ++k) for (const auto& ring : t.tubes[k].rings) metal[k].push_back(Metal(t.tubes[k].exhaust, ring.at));
        for (size_t k = 0; k < t.tubes.size(); ++k) for (int i = t.cut[k][0]; i < t.cut[k][1]; ++i) {
            glBegin(GL_TRIANGLE_STRIP);
            for (int s = 0; s <= Tubes::kSides; ++s) {
                const double a = s * 2 * kPi / Tubes::kSides;
                for (int j = i; j <= i + 1; ++j) {
                    const auto& ring = t.tubes[k].rings[j];
                    const Vec3 out = ring.u * std::cos(a) + ring.v * std::sin(a);
                    Glazed(ring.at + out * (ring.radius * 1.06), out, metal[k][j], 0.05f);
                }
            }
            glEnd();
        }
        for (const auto& joint : t.joints) Skin(joint, [&](const Tubes::Point& p, Color& c) {
            c = {0, 0, 0, 0};
            for (const auto& h : p.holds) if (h.weight > 0) {
                const Color m = gl::Mix(metal[h.tube][h.ring], metal[h.tube][h.ring + 1], h.t);
                c.r += m.r * h.weight; c.g += m.g * h.weight; c.b += m.b * h.weight;
            }
            const Vec3 at = p.axis + (p.at - p.axis) * 1.06;
            c.a = Edge(at, p.normal, 0.05f);
            return at;
        });
        glEnable(GL_LIGHTING);
        for (const auto& c : model_->cans) {
            Color shade = gl::Mix(c.exhaust ? Metal(true, c.a) : Color{0.62f, 0.76f, 0.88f}, GasColor(GasShare(c.exhaust, c.pipe, c.inside)), 0.45f);
            shade.a = 0.26f;
            gl::Set(shade);
            Shell(c.a, c.b, c.u, c.v, c.halfU, c.halfV, c.kind == "intercooler" ? 0.35 : 0.8);
            Name((c.a + c.b) * 0.5 + Vec3{0, 0, std::fabs(c.v.z) * c.halfV + std::fabs(c.u.z) * c.halfU}, c.kind == "intercooler" ? L"Intercooler" : c.kind == "filter" ? L"Air filter" :
                 c.kind == "catalyst" ? L"Catalyst" : c.kind == "fishtail" ? L"Fishtail" : L"Silencer", 2);
        }
        for (const auto& c : model_->chambers) {
            glColor4f(0.70f, 0.78f, 0.88f, 0.16f);
            Ball(c.at, c.radius);
        }
        if (engine) Castings();
        glDepthMask(GL_TRUE); glDisable(GL_BLEND);
    }
    Color Metal(bool exhaust, Vec3 at) const
    {
        const Color steel{0.72f, 0.78f, 0.86f};
        if (!exhaust) return steel;
        const WaveCapture::Source* nearest = nullptr;
        double best = 1e9;
        for (const auto& s : shown_.raw->sources) if (s.kind == WaveCapture::kWall) if (const double d = (s.at - at).Norm(); d < best) { best = d; nearest = &s; }
        return nearest ? Sounding(steel, *nearest) : steel;
    }

    // ---- the engine: pistons, rods, crank, valves ----
    struct Crankcase { Vec3 axis{1, 0, 0}, bore{0, 0, 1}; double exhaust = 1; };   // exhaust: its side, along bore x axis
    Crankcase Layout(int cylinder) const
    {
        const auto& g = model_->geometry;
        Crankcase c;
        const auto& bases = g.cylinderBases;
        if (g.boxer != preview::BoxerLayout::None) { c.bore = preview::BoxerBoreAxis(g.boxer, cylinder); return c; }
        if (g.vee.on) { const int b = g.vee.Bank(cylinder, g.preset.cylinders()); return {g.vee.axis, g.vee.bore[b], g.vee.exhaust[b]}; }
        if (bases.size() < 2) return c;
        c.axis = bases.back() - bases.front();
        c.axis.z = 0;
        c.axis = c.axis.Norm() > 1e-6 ? c.axis * (1 / c.axis.Norm()) : Vec3{1, 0, 0};
        if (g.descendingCylinders) c.axis = c.axis * -1;
        c.bore = preview::InlineBoreAxis({-c.axis.y, c.axis.x, 0}, g.roll);
        return c;
    }
    static void Tube(Vec3 a, Vec3 b, double ra, double rb, bool caps)
    {
        const Vec3 along = b - a;
        const double length = along.Norm();
        if (length < 1e-7) return;
        const Vec3 d = along * (1 / length);
        Vec3 u = d.Cross(std::fabs(d.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
        u = u * (1 / u.Norm());
        const Vec3 v = d.Cross(u);
        constexpr int sides = 28;
        glBegin(GL_TRIANGLE_STRIP);
        for (int i = 0; i <= sides; ++i) {
            const Vec3 out = u * std::cos(i * 2 * kPi / sides) + v * std::sin(i * 2 * kPi / sides);
            Face(out); Put(a + out * ra); Put(b + out * rb);
        }
        glEnd();
        if (!caps) return;
        for (int end = 0; end < 2; ++end) {
            glBegin(GL_TRIANGLE_FAN);
            Face(end ? d : d * -1);
            Put(end ? b : a);
            for (int i = 0; i <= sides; ++i)
                Put((end ? b : a) + (u * std::cos(i * 2 * kPi / sides) + v * std::sin(i * 2 * kPi / sides)) * (end ? rb : ra));
            glEnd();
        }
    }
    double PistonTop(double age) const
    {
        const auto& p = model_->geometry.preset;
        const double r = 0.5 * p.stroke, rod = std::max<double>(p.conrod, p.stroke), s = r * std::sin(age * kPi / 180);
        return p.stroke - (r * (1 - std::cos(age * kPi / 180)) + rod - std::sqrt(rod * rod - s * s));
    }
    double Age(int cylinder) const { return preview::CycleDegrees(Crank() - model_->geometry.preset.firingAngles[cylinder]); }

    void Engine()
    {
        const auto& g = model_->geometry;
        const auto& p = g.preset;
        glEnable(GL_LIGHTING);
        if (g.cylinderBases.empty()) return;
        for (int i = 0; i < p.cylinders(); ++i) {
            const Crankcase c = Layout(i);
            const Vec3 base = g.cylinderBases[i], across = c.bore.Cross(c.axis);
            const double age = Age(i), angle = age * kPi / 180, r = 0.5 * p.stroke, radius = 0.5 * p.bore, top = PistonTop(age);
            const Vec3 crank = base + c.bore * preview::CrankOffset(p);
            const Vec3 pin = crank + across * (r * std::sin(angle)) + c.bore * (r * std::cos(angle));
            const Vec3 wrist = base + c.bore * (top - radius * 0.45);
            glColor3f(0.62f, 0.66f, 0.72f);
            Tube(base + c.bore * (top - radius * 0.75), base + c.bore * top, radius * 0.97, radius * 0.97, true);
            glColor3f(0.72f, 0.58f, 0.38f);
            Tube(wrist, pin, radius * 0.14, radius * 0.20, false);
            glColor3f(0.36f, 0.47f, 0.60f);
            Tube(crank - c.axis * (radius * 0.9), crank + c.axis * (radius * 0.9), radius * 0.28, radius * 0.28, true);
            Tube(pin - c.axis * (radius * 0.4), pin + c.axis * (radius * 0.4), radius * 0.25, radius * 0.25, true);
            for (bool intake : {true, false}) {
                const double lift = preview::ValveLift(p, age, intake), side = (intake ? -1 : 1) * c.exhaust;
                const Vec3 seat = base + c.bore * (p.stroke + 0.004 + radius * 0.10) + across * (side * radius * 0.45);
                const Vec3 valve = seat - c.bore * lift;
                if (intake) glColor3f(0.43f, 0.89f, 0.78f); else glColor3f(1.0f, 0.62f, 0.47f);
                for (double along : {-0.42, 0.42}) {
                    const Vec3 at = valve + c.axis * (along * radius);
                    Tube(at, at + c.bore * (radius * 0.12), radius * 0.36, radius * 0.10, true);
                    Tube(at + c.bore * (radius * 0.12), at + c.bore * (radius * 1.1), radius * 0.06, radius * 0.06, false);
                }
            }
        }
    }
    // The gas in the cylinders, brighter with its pressure, the liners round it and the block round them.
    void Castings()
    {
        const auto& g = model_->geometry;
        if (g.cylinderBases.empty()) return;
        const auto& p = g.preset;
        const WaveCapture& w = *shown_.raw;
        for (int i = 0; i < p.cylinders(); ++i) {
            const Crankcase c = Layout(i);
            const Vec3 base = g.cylinderBases[i];
            const double radius = 0.5 * p.bore, bar = i < w.cylinders ? at_(w.cylinderOffset + i) * 1e-5 : 1;
            const double heat = std::clamp(std::log10(std::max(bar, 1.0)) / 2, 0.0, 1.0);   // 1 to 100 bar
            glColor4f((float)(0.35 + 0.65 * heat), (float)(0.55 + 0.25 * heat), (float)(0.85 - 0.65 * heat), (float)(0.12 + 0.80 * heat));
            Tube(base + c.bore * (PistonTop(Age(i)) + 0.001), base + c.bore * (p.stroke + 0.004), radius * 0.96, radius * 0.96, true);
            glColor4f(0.60f, 0.76f, 0.92f, 0.16f);
            Tube(base, base + c.bore * (p.stroke + 0.004), radius * 1.06, radius * 1.06, false);
        }
        // The block: one box, or one round each bank of a V.
        Color block = Sounding({0.55f, 0.62f, 0.72f}, WaveCapture::kBlock);
        block.a = g.vee.on ? 0.14f : 0.20f;
        for (int bank = 0; bank < (g.vee.on ? 2 : 1); ++bank) {
        const int first = bank * p.cylinders() / 2, last = g.vee.on ? first + p.cylinders() / 2 : p.cylinders();
        const Crankcase c = Layout(first);
        const Vec3 up = g.boxer == preview::BoxerLayout::None ? c.bore : Vec3{0, 0, 1}, across = up.Cross(c.axis), origin = g.cylinderBases[first];
        double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
        for (int i = first; i < last; ++i) {
            const Crankcase own = Layout(i);
            for (double along : {preview::CrankOffset(p) - 0.45 * p.stroke, p.stroke + 0.9 * p.bore}) {
                const Vec3 q = g.cylinderBases[i] + own.bore * along - origin;
                const double at[3] = {q.Dot(c.axis), q.Dot(across), q.Dot(up)}, room[3] = {0.62 * p.bore, 0.66 * p.bore, 0.0};
                for (int k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], at[k] - room[k]); hi[k] = std::max(hi[k], at[k] + room[k]); }
            }
        }
        const Vec3 middle = origin + across * (0.5 * (lo[1] + hi[1])) + up * (0.5 * (lo[2] + hi[2]));
        gl::Set(block);
        Shell(middle + c.axis * lo[0], middle + c.axis * hi[0], across, up, 0.5 * (hi[1] - lo[1]), 0.5 * (hi[2] - lo[2]), 0.30);
        if (!bank) Name(middle + c.axis * (0.5 * (lo[0] + hi[0])) + up * (0.5 * (hi[2] - lo[2])), L"Engine block");
        }
    }

    // ---- everything else that turns ----
    void Turbo()
    {
        const auto& g = model_->geometry;
        if (!g.preset.turbo) return;
        const size_t count = std::max({g.exhaust.Turbines().size(), g.intake.Compressors().size(), (size_t)1});
        for (size_t n = 0; n < count; ++n) Turbo(n, count > 1);
    }
    void Turbo(size_t which, bool twin)
    {
        const auto& g = model_->geometry;
        Vec3 at = g.turboPlaced ? g.turbo : Vec3{g.preset.turboX, g.preset.turboY, g.preset.turboZ}, axis{0, 1, 0};
        const auto one = [which](const std::vector<int>& all) { return which < all.size() ? all[which] : -1; };
        const auto node = [](const syn::Network& net, const syn::Drawing& d, int n, Vec3& to) {
            if (n < 0) return false;
            const auto i = d.nodes.find(net.Nodes()[n].name);
            if (i == d.nodes.end()) return false;
            to = i->second;
            return true;
        };
        Vec3 hot, cold;
        const bool ends = node(g.exhaust, g.exhaustDrawing, one(g.exhaust.Turbines()), hot) && node(g.intake, g.intakeDrawing, one(g.intake.Compressors()), cold);
        if (twin && !ends) return;
        if (twin) at = (hot + cold) * 0.5;
        if (ends && (cold - hot).Norm() > 0.03) axis = (cold - hot) * (1 / (cold - hot).Norm());
        const double turn = Turned(WaveCapture::kTurboShaft);
        glColor3f(0.55f, 0.57f, 0.60f);
        Tube(at - axis * 0.045, at + axis * 0.045, 0.022, 0.022, true);
        gl::Set(Sounding({0.52f, 0.40f, 0.34f}, WaveCapture::kTurbo));
        Ring(at - axis * 0.045, axis, 0.052, 0.024);
        gl::Set(Sounding({0.58f, 0.62f, 0.68f}, WaveCapture::kTurbo));
        Ring(at + axis * 0.045, axis, 0.056, 0.024);
        glColor3f(0.88f, 0.90f, 0.94f);
        for (double end : {-0.062, 0.062}) Blades(at + axis * end, axis, 9, 0.008, 0.034, 0.024, 0.7, turn);
        Name(at + Vec3{0, 0, 0.08}, L"Turbo", 2);
    }
    void Blower()
    {
        const auto& g = model_->geometry;
        const int n = g.intake.Blower();
        if (n < 0) return;
        const auto where = g.intakeDrawing.nodes.find(g.intake.Nodes()[n].name);
        if (where == g.intakeDrawing.nodes.end()) return;
        const Vec3 at = where->second, axis = g.cylinderBases.empty() ? Vec3{1, 0, 0} : Layout(0).axis;
        Vec3 side = Vec3{0, 0, 1}.Cross(axis);
        side = side * (1 / std::max(side.Norm(), 1e-9));
        const Vec3 up = axis.Cross(side);
        const double turn = Turned(WaveCapture::kBlowerRotor) * 2 * kPi;
        for (double which : {-1.0, 1.0}) {   // two rotors, geared a quarter turn apart
            const Vec3 c = at + side * (which * 0.036);
            glColor3f(0.80f, 0.83f, 0.88f);
            glBegin(GL_TRIANGLE_STRIP);
            for (int i = 0; i <= 36; ++i) {
                const double a = i * 2 * kPi / 36, r = 0.036 + 0.017 * std::cos(2 * (a - which * turn - (which > 0 ? kPi / 2 : 0)));
                const Vec3 out = side * std::cos(a) + up * std::sin(a);
                Face(out); Put(c + out * r - axis * 0.11); Put(c + out * r + axis * 0.11);
            }
            glEnd();
        }
        gl::Set(Sounding({0.58f, 0.62f, 0.68f}, WaveCapture::kTurbo));
        for (double end : {-0.12, 0.12}) Ring(at + axis * end, axis, 0.085, 0.012);
        Name(at + Vec3{0, 0, 0.09}, L"Supercharger", 2);
    }
    void Gearbox()
    {
        const auto& p = model_->geometry.preset;
        const Vec3 at{p.gearboxX, 0, p.engineZ - 0.1};
        const double turn = Turned(WaveCapture::kGearShaft);
        const Color steel = Sounding({0.66f, 0.62f, 0.54f}, WaveCapture::kGearbox);
        for (int shaft = 0; shaft < 2; ++shaft) {   // the shafts one below the other, turning against each other
            const Vec3 c = at + Vec3{0, 0, shaft ? -0.055 : 0.045};
            gl::Set(steel);
            Tube(c - Vec3{0.15, 0, 0}, c + Vec3{0.15, 0, 0}, 0.014, 0.014, true);
            for (int i = 0; i < 5; ++i) {
                const double r = shaft ? 0.030 + 0.009 * i : 0.070 - 0.009 * i;
                const Vec3 gear = c + Vec3{-0.12 + 0.06 * i, 0, 0};
                Tube(gear - Vec3{0.011, 0, 0}, gear + Vec3{0.011, 0, 0}, 0.88 * r, 0.88 * r, true);
                Blades(gear, {1, 0, 0}, 13, 0.86 * r, r, 0.022, 0, shaft ? -turn : turn);
            }
        }
        Name(at + Vec3{-0.05, 0, 0.12}, L"Gearbox", 2);
    }
    void Ancillaries()
    {
        for (const auto& s : shown_.raw->sources) {
            if (!(s.gain > 0)) continue;
            const bool runs = Loudness(power_[s.offset], 45, 118) > 0;
            if (s.kind == WaveCapture::kFan || s.kind == WaveCapture::kDiffFan) {
                const bool front = s.kind == WaveCapture::kFan;
                const int blades = front ? 7 : 5;
                const double r = front ? 0.16 : 0.08;
                gl::Set(Sounding({0.34f, 0.38f, 0.44f}, s));
                Ring(s.at, {1, 0, 0}, r, 0.012);
                glColor3f(0.50f, 0.55f, 0.62f);
                Blades(s.at, {1, 0, 0}, blades, 0.03, 0.94 * r, 0.03, 0.5, Turned(front ? WaveCapture::kFanBlade : WaveCapture::kDiffFanBlade) / blades);
                Tube(s.at - Vec3{0.02, 0, 0}, s.at + Vec3{0.02, 0, 0}, 0.034, 0.034, true);
                if (runs) Name(s.at + Vec3{0, 0, r}, front ? L"Radiator fan" : L"Axle fan", 3);
            } else if (s.kind == WaveCapture::kPump) {
                gl::Set(Sounding({0.45f, 0.50f, 0.42f}, s));
                for (double side : {-0.04, 0.04}) Tube(s.at + Vec3{-0.08, side, 0}, s.at + Vec3{0.08, side, 0}, 0.024, 0.024, true);
                if (runs) Name(s.at + Vec3{0, 0, 0.05}, L"Fuel pumps", 3);
            }
        }
    }
};

} // namespace scene
