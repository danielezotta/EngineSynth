// Sound radiated by the walls of the drawn exhaust pipes: metal tubes shaken by the pressure waves running inside them.
//
// Each pipe is cut into pieces between its joints and hangers. In every piece the pressure at its own place in the
// pipe does two things:
//   - at a bend it pushes the tube sideways with F = 2 p A sin(angle / 2), which excites the tube's bending modes;
//   - it presses a section that is never perfectly round towards a circle, which excites the ovalling modes (n = 2, 3).
// The material and the wall thickness set the modes' frequencies, mass and damping, and a hot wall is softer. A mode
// radiates by its size against the wavelength in air, from where the piece is: nearby pieces share one source position.
#pragma once

#include "Network.h"

#include <array>

namespace syn {

struct WallMaterial {
    const char* name;
    float density;      // kg/m^3
    float young;        // Pa, at room temperature
    float softening;    // share of the stiffness lost per kelvin
    float loss;         // the metal's own loss factor
    float heat;         // J/(kg K)

    static const WallMaterial* Find(const std::string& name)
    {
        static const WallMaterial table[] = {
            {"steel", 7850, 205e9f, 5.0e-4f, 0.0030f, 490},
            {"stainless", 7950, 195e9f, 4.2e-4f, 0.0020f, 500},
            {"titanium", 4510, 107e9f, 5.6e-4f, 0.0015f, 540},
            {"inconel", 8440, 207e9f, 2.8e-4f, 0.0015f, 430},
            {"castiron", 7100, 165e9f, 4.5e-4f, 0.0100f, 500},
        };
        for (const auto& m : table) if (name == m.name) return &m;
        return nullptr;
    }
    static const char* Names() { return "steel, stainless, titanium, inconel, castiron"; }
};

class PipeWalls {
public:
    static constexpr int kGroups = 4;   // at most this many source positions
    struct Wall { const WallMaterial* material = nullptr; float mm = 1.5f; };

    // Frequency of a round tube's ovalling mode n (2, 3, ...), Hz: an inextensional ring, a = mean radius, h = wall.
    static double RingHz(int n, double a, double h, double young, double density)
    {
        return n * (n * n - 1) / std::sqrt(n * n + 1.0) * h * std::sqrt(young / density / 12) / (2 * kDrawingPi * a * a);
    }
    // Frequency of bending mode n (1, 2, ...) of a thin tube held at both ends, Hz.
    static double BendingHz(int n, double a, double length, double young, double density)
    {
        const double beta = (n + 0.5) * kDrawingPi / length;
        return beta * beta * a * std::sqrt(young / density / 2) / (2 * kDrawingPi);
    }
    // Radiation efficiency of a cylinder vibrating in the pattern cos(n theta), x = k a: the low-frequency limit of
    // 2 / (pi x |H_n'(x)|^2), rounded into 1 where the tube is no longer small against the wavelength.
    static double Efficiency(int n, double x)
    {
        double factorial = 1;
        for (int i = 2; i <= n; ++i) factorial *= i;
        const double low = 2 * kDrawingPi * std::pow(x, 2 * n + 1) / (factorial * factorial * std::pow(4.0, n));
        return low / (1 + low);
    }

    // After Network::Parse. manifold: the walls ahead of the turbine, or of the first junction.
    void Build(const Network& net, Wall manifold, Wall pipes, float db, float fs)
    {
        pieces_.clear(); links_.clear(); places_.clear(); groups_ = 0; fs_ = fs; primed_ = false;
        if ((!manifold.material && !pipes.material) || net.DrawnPipes().empty()) return;
        const auto front = Manifold(net);
        for (const auto& drawn : net.DrawnPipes()) {
            const Wall& wall = front[drawn.first] ? manifold : pipes;
            if (net.Pipes()[drawn.first].absorb) continue;   // inside a silencer, behind its packing and its case
            if (wall.material) Cut(net, drawn, wall);
        }
        if (pieces_.empty()) return;
        Join(net);
        gain_ = std::pow(10.0f, db / 20);
        Place();
    }

    bool Empty() const { return pieces_.empty(); }
    int Groups() const { return groups_; }
    const es::Vec3& Position(int group) const { return position_[group]; }
    size_t Pieces() const { return pieces_.size(); }
    float WallKelvin(size_t piece) const { return pieces_[piece].kelvin; }

    // Once per control block: the walls follow the gas and are retuned as they heat up or cool down.
    void Heat(const Network& net, float seconds)
    {
        for (Piece& piece : pieces_) {
            const Pipe& pipe = net.Pipes()[piece.pipe];
            const float gas = pipe.c * pipe.c / (pipe.gamma * 287.0f);
            // The gas heats the wall from inside, the air cools it from outside: it settles between the two.
            const float target = kAirKelvin + 0.65f * (gas - kAirKelvin);
            constexpr float kExchange = 150;   // W/(m^2 K), both sides together
            const float tau = piece.material->density * piece.material->heat * (float)piece.h / kExchange;
            piece.kelvin = primed_ ? piece.kelvin + (target - piece.kelvin) * (1 - std::exp(-seconds / tau)) : target;
            if (std::fabs(piece.kelvin - piece.tuned) > 5) Tune(piece);
        }
        primed_ = true;
    }

    // Each group's pressure x distance, Pa m.
    std::array<float, kGroups> Run(const Network& net)
    {
        std::array<float, kGroups> out{};
        // The pressure inside at every piece's middle and at every bend, two places at a time (Pipe::PressureInside).
        if (places_.empty()) {
            for (const Piece& piece : pieces_) {
                places_.push_back({piece.pipe, piece.fraction});
                for (const Bend& bend : piece.bends) places_.push_back({bend.pipe, bend.fraction});
            }
            inside_.resize(places_.size() + 1);
        }
        const __m128 most = _mm_set1_ps(1e6f), least = _mm_set1_ps(-1e6f);
        for (size_t i = 0; i < places_.size(); i += 2) {
            const Spot &s = places_[i], &t = places_[std::min(i + 1, places_.size() - 1)];
            const Pipe &p = net.Pipes()[s.pipe], &q = net.Pipes()[t.pipe];
            const __m128 waves = es::ac::VarDelay::Tap4(p.fwd, p.bwd, q.fwd, q.bwd, _mm_setr_ps(s.fraction * p.fwd.d, (1 - s.fraction) * p.bwd.d, t.fraction * q.fwd.d, (1 - t.fraction) * q.bwd.d));
            const __m128 sums = _mm_add_ps(_mm_shuffle_ps(waves, waves, _MM_SHUFFLE(2, 0, 2, 0)), _mm_shuffle_ps(waves, waves, _MM_SHUFFLE(3, 1, 3, 1)));
            _mm_storel_pi((__m64*)&inside_[i], _mm_min_ps(_mm_max_ps(sums, least), most));
        }
        const float* at = inside_.data();
        for (Piece& piece : pieces_) {
            piece.pressure = *at++;
            piece.force = 0;
            for (const Bend& bend : piece.bends) piece.force += bend.area * *at++;
        }
        for (Piece& piece : pieces_) {
            float force = piece.force;
            for (int i = piece.link; i < piece.linkEnd; ++i) force += kThroughJoint * pieces_[links_[i]].force;
            const float pa = piece.pressure;
            float sound = 0;
            for (int i = 0; i < kBending; ++i) sound += piece.gain[i] * piece.mode[i].Run(force);
            for (int i = kBending; i < kModes; ++i) sound += piece.gain[i] * piece.mode[i].Run(pa);
            out[piece.group] += sound * gain_;
        }
        return out;
    }

private:
    static constexpr int kBending = 3, kModes = kBending + 2;
    static constexpr float kAirKelvin = 293, kAirZ = 413, kAirC = 343;   // the air the walls radiate into
    static constexpr double kPieceM = 0.6;         // between hangers, flanges and welds
    static constexpr float kJointLoss = 0.02f;     // loss factor of an exhaust's gaskets, clamps and hangers
    static constexpr float kThroughJoint = 0.5f;   // share of the neighbouring piece's force that comes through
    struct Bend { int pipe; float fraction, area; };   // area: newtons per pascal
    struct Piece {
        const WallMaterial* material;
        int nodeA = -1, nodeB = -1;     // network nodes at its ends, -1 inside a pipe
        int before = -1;                // the piece ahead of it in the same pipe
        int pipe = 0;
        float fraction = 0;             // where its middle sits in that pipe
        std::vector<Bend> bends;
        double a = 0, h = 0, length = 0, ovality = 0, mass = 0;
        es::Vec3 position;
        int group = 0, link = 0, linkEnd = 0;
        float pressure = 0, force = 0, kelvin = kAirKelvin, tuned = -1e9f;
        float gain[kModes] = {};
        es::ac::BandPass mode[kModes];
    };
    std::vector<Piece> pieces_;
    std::vector<int> links_;
    struct Spot { int pipe; float fraction; };
    std::vector<Spot> places_;
    std::vector<float> inside_;          // Pa at each of them this sample
    es::Vec3 position_[kGroups];
    int groups_ = 0;
    float gain_ = 1, fs_ = 48000;
    bool primed_ = false;

    static std::vector<bool> Manifold(const Network& net)
    {
        const auto& nodes = net.Nodes();
        const auto& pipes = net.Pipes();
        std::vector<bool> seen(nodes.size()), front(pipes.size());
        std::deque<int> todo;
        for (size_t i = 0; i < nodes.size(); ++i)
            if (nodes[i].kind == NodeKind::Port) { seen[i] = true; todo.push_back((int)i); }
        while (!todo.empty()) {
            const int i = todo.front();
            todo.pop_front();
            if (net.IsTurbine(i) || (net.Turbine() < 0 && nodes[i].pipes.size() > 2)) continue;
            for (int k : nodes[i].pipes) {
                front[k] = true;
                const int other = pipes[k].a == i ? pipes[k].b : pipes[k].a;
                if (!seen[other]) { seen[other] = true; todo.push_back(other); }
            }
        }
        return front;
    }

    void Cut(const Network& net, const Network::DrawnPipe& drawn, const Wall& wall)
    {
        const auto& pipes = net.Pipes();
        double total = 0;
        for (int i = 0; i < drawn.count; ++i) total += pipes[drawn.first + i].len;
        // The network's pipe at a fraction of the drawn one, and the place in it counted from its own end a.
        auto locate = [&](double fraction, int& pipe, float& inside) {
            double x = fraction * total;
            int node = drawn.a;
            for (int i = 0; ; ++i) {
                const Pipe& p = pipes[drawn.first + i];
                const bool forward = p.a == node;
                if (x <= p.len || i + 1 == drawn.count) {
                    const float along = (float)std::clamp(x / p.len, 0.0, 1.0);
                    pipe = drawn.first + i;
                    inside = forward ? along : 1 - along;
                    return;
                }
                x -= p.len;
                node = forward ? p.b : p.a;
            }
        };
        auto place = [&](double fraction) {
            const auto& line = drawn.shape.samples;
            double x = fraction * drawn.shape.length;
            for (size_t i = 0; i + 1 < line.size(); ++i) {
                const es::Vec3 leg = line[i + 1].p - line[i].p;
                const double l = leg.Norm();
                if (x <= l && l > 0) return line[i].p + leg * (x / l);
                x -= l;
            }
            return line.back().p;
        };
        const int count = std::max(1, (int)std::ceil(total / kPieceM));
        for (int i = 0; i < count; ++i) {
            const double from = (double)i / count, to = (double)(i + 1) / count, mid = 0.5 * (from + to);
            Piece piece;
            piece.material = wall.material;
            piece.length = total / count;
            if (piece.length < 0.03) continue;   // a flange, not a tube
            piece.nodeA = i == 0 ? drawn.a : -1;
            piece.nodeB = i + 1 == count ? drawn.b : -1;
            piece.before = i > 0 ? (int)pieces_.size() - 1 : -1;
            locate(mid, piece.pipe, piece.fraction);
            piece.h = wall.mm * 1e-3;
            piece.a = 0.5 * pipes[piece.pipe].diam + 0.5 * piece.h;
            piece.mass = piece.material->density * 2 * kDrawingPi * piece.a * piece.h * piece.length;
            piece.position = place(mid);
            // Drawn tube is about 1% out of round, a bent one flattens by up to a few percent more.
            double turned = 0;
            for (const auto& bend : drawn.shape.bends) {
                if (bend.fraction < from || (bend.fraction >= to && i + 1 < count)) continue;
                Bend b;
                locate(bend.fraction, b.pipe, b.fraction);
                b.area = (float)(0.5 * kDrawingPi * bend.bore * bend.bore * std::sin(bend.degrees * kDrawingPi / 360));
                piece.bends.push_back(b);
                turned += bend.degrees;
            }
            piece.ovality = 0.01 + 0.03 * std::min(turned / 90, 1.0);
            pieces_.push_back(std::move(piece));
        }
    }

    // Pieces welded to each other: along a pipe, and at every node but the turbine and the volumes.
    void Join(const Network& net)
    {
        auto meet = [&](int a, int b) {
            return a >= 0 && a == b && !net.IsTurbine(a) && net.Nodes()[a].kind != NodeKind::Volume;
        };
        for (int i = 0; i < (int)pieces_.size(); ++i) {
            Piece& p = pieces_[i];
            p.link = (int)links_.size();
            for (int j = 0; j < (int)pieces_.size(); ++j) {
                const Piece& o = pieces_[j];
                if (i != j && (p.before == j || o.before == i || meet(p.nodeA, o.nodeA) || meet(p.nodeA, o.nodeB) ||
                               meet(p.nodeB, o.nodeA) || meet(p.nodeB, o.nodeB))) links_.push_back(j);
            }
            p.linkEnd = (int)links_.size();
        }
    }

    // Pieces to source positions: up to four stretches of the car's length, each at its pieces' centre.
    void Place()
    {
        double lo = 1e9, hi = -1e9;
        for (const Piece& p : pieces_) { lo = std::min(lo, p.position.x); hi = std::max(hi, p.position.x); }
        const int bins = std::clamp((int)std::ceil((hi - lo) / 0.8), 1, kGroups);
        double weight[kGroups] = {};
        es::Vec3 centre[kGroups];
        for (Piece& p : pieces_) {
            p.group = std::min((int)((hi - p.position.x) / std::max(hi - lo, 1e-6) * bins), bins - 1);
            const double w = p.a * p.length;
            centre[p.group] = centre[p.group] + p.position * w;
            weight[p.group] += w;
        }
        int used[kGroups] = {};
        for (int i = 0; i < bins; ++i) {
            if (!(weight[i] > 0)) continue;
            used[i] = groups_;
            position_[groups_++] = centre[i] * (1 / weight[i]);
        }
        for (Piece& p : pieces_) p.group = used[p.group];
    }

    void Tune(Piece& p)
    {
        const WallMaterial& m = *p.material;
        const double young = m.young * std::max(1.0 - m.softening * (p.kelvin - kAirKelvin), 0.2);
        const double q = 1 / (m.loss + kJointLoss);
        for (int i = 0; i < kModes; ++i) {
            const bool bending = i < kBending;
            const int n = bending ? 1 : i - kBending + 2;   // the pattern round the tube
            const double hz = bending ? BendingHz(i + 1, p.a, p.length, young, m.density) : RingHz(n, p.a, p.h, young, m.density);
            p.gain[i] = 0;
            if (hz < 0.4 * fs_) {
                const double w = 2 * kDrawingPi * hz;
                // The wall's velocity at resonance per newton (bending) or per pascal inside (ovalling).
                const double velocity = bending ? q / (p.mass * w)
                                                : p.ovality / (n - 1) * (n * n - 1) * q / (m.density * p.h * (1 + 1.0 / (n * n)) * w);
                // Pa m per m/s: W = Z S sigma <v^2>, p^2 = Z W / (4 pi), <v^2> = v^2 / 2 round the tube.
                p.gain[i] = (float)(velocity * 0.5 * kAirZ * std::sqrt(p.a * p.length * Efficiency(n, w / kAirC * p.a)));
            }
            p.mode[i].Set((float)std::min(hz, 0.4 * fs_), (float)q, fs_);
        }
        p.tuned = p.kelvin;
    }
};

} // namespace syn
