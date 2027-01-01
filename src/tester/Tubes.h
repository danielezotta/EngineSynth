// The drawn pipes as tubes, and the skins that join them where they meet: for the scene.
#pragma once
#include "EngineGeometry.h"

#include <algorithm>
#include <array>
#include <future>
#include <map>
#include <optional>
#include <vector>

namespace scene {

using es::Vec3;
constexpr double kPi = preview::kPi;

// The drawn pipes as tubes, each ring tied to its place in the network.
struct Tubes {
    static constexpr int kSides = 14;
    struct Ring { Vec3 at, u, v; double radius; int pipe; float inside; };
    struct Tube { bool exhaust; int node[2]; std::vector<Ring> rings; };   // node: of its network, at its first and last ring
    std::vector<Tube> tubes;

    void Add(const syn::Network& net, bool exhaust)
    {
        const auto& pipes = net.Pipes();
        for (const auto& drawn : net.DrawnPipes()) {
            const auto& line = drawn.shape.samples;
            if (line.size() < 2 || !(drawn.shape.length > 0)) continue;
            double total = 0;
            for (int i = 0; i < drawn.count; ++i) total += pipes[drawn.first + i].len;
            Tube tube{exhaust, {drawn.a, drawn.b}, {}};
            const int n = std::max(4, (int)std::ceil(drawn.shape.length / 0.02));
            size_t leg = 0;
            double before = 0;
            Vec3 lastU;
            for (int i = 0; i <= n; ++i) {
                const double x = drawn.shape.length * i / n;
                double length = (line[leg + 1].p - line[leg].p).Norm();
                while (leg + 2 < line.size() && x > before + length) {
                    before += length;
                    ++leg;
                    length = (line[leg + 1].p - line[leg].p).Norm();
                }
                if (length < 1e-9) continue;
                const double t = std::clamp((x - before) / length, 0.0, 1.0);
                Ring ring;
                ring.at = line[leg].p + (line[leg + 1].p - line[leg].p) * t;
                ring.radius = 0.5 * (line[leg].d + (line[leg + 1].d - line[leg].d) * t);
                const Vec3 along = (line[leg + 1].p - line[leg].p) * (1 / length);
                Vec3 u = lastU - along * lastU.Dot(along);   // carried along, so the tube does not twist
                if (u.Norm() < 1e-6) u = along.Cross(std::fabs(along.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0});
                ring.u = u * (1 / u.Norm());
                ring.v = along.Cross(ring.u);
                lastU = ring.u;
                double inside = total * i / n;
                int node = drawn.a;
                for (int k = 0; k < drawn.count; ++k) {
                    const syn::Pipe& p = pipes[drawn.first + k];
                    const bool forward = p.a == node;
                    if (inside <= p.len || k + 1 == drawn.count) {
                        ring.pipe = drawn.first + k;
                        ring.inside = (float)std::clamp(inside / p.len, 0.0, 1.0);
                        if (!forward) ring.inside = 1 - ring.inside;
                        break;
                    }
                    inside -= p.len;
                    node = forward ? p.b : p.a;
                }
                tube.rings.push_back(ring);
            }
            if (tube.rings.size() > 1) tubes.push_back(std::move(tube));
        }
    }

    // ---- where pipes meet ----
    // A point of a joint's skin hangs on the pipes ease it: their places, how much each counts.
    struct Hold { int tube = -1, ring = 0; float t = 0, weight = 0; };
    struct Point { Vec3 at, axis, normal; std::array<Hold, 4> holds; };
    // One skin round all the pipes that meet, filleted between them; it takes over from each tube at that tube's cut.
    struct Joint { std::vector<Point> points; std::vector<unsigned> corners; };
    struct End { int tube; bool last; };
    struct Meeting { std::vector<End> ends; bool skin; double inside; };   // inside: the radius of a chamber there
    std::vector<Meeting> meetings;
    std::vector<Joint> joints;
    std::vector<std::array<bool, 2>> met;   // per tube: whether its first and its last ring meet another
    std::vector<std::array<int, 2>> cut;   // per tube: the first and the last ring it draws itself

    const Ring& At(End e, int i) const { const auto& r = tubes[e.tube].rings; return e.last ? r[r.size() - 1 - i] : r[i]; }
    Ring& At(End e, int i) { auto& r = tubes[e.tube].rings; return e.last ? r[r.size() - 1 - i] : r[i]; }
    // How many of its rings a pipe gives to one meeting: nearly half, or most of them if it meets none at its other end.
    int Share(End e) const { return std::max(1, (int)(tubes[e.tube].rings.size() - 1) * (met[e.tube][e.last ? 0 : 1] ? 9 : 18) / 20); }
    // 1 at the meeting and inside its chamber, easing to 0 a length further up the pipe (at most its share).
    double Near(End e, int i, double length, double inside = 0) const
    {
        const int half = Share(e);
        double gone = 0, whole = 0;
        for (int k = 0; k < half; ++k) { const double step = (At(e, k + 1).at - At(e, k).at).Norm(); whole += step; if (k < i) gone += step; }
        const double x = i > half ? 0 : std::clamp(1 - (gone - std::min(inside, 0.6 * whole)) / std::max(1e-9, std::min(length, whole - std::min(inside, 0.6 * whole))), 0.0, 1.0);
        return x * x * (3 - 2 * x);
    }

    struct Ball { Vec3 at; double radius; };
    // ball(exhaust, node): the chamber there, if it is one; apart(exhaust, node): a machine, whose pipes stay apart.
    template <class BallAt, class Apart> void Join(BallAt ball, Apart apart)
    {
        cut.clear();
        for (const Tube& t : tubes) cut.push_back({0, (int)t.rings.size() - 1});
        met.assign(tubes.size(), {false, false});
        std::map<std::pair<bool, int>, std::vector<End>> nodes;
        for (int t = 0; t < (int)tubes.size(); ++t) for (int e = 0; e < 2; ++e) nodes[{tubes[t].exhaust, tubes[t].node[e]}].push_back({t, e == 1});
        std::vector<std::pair<Meeting, std::optional<Ball>>> skins;
        std::vector<std::vector<End>> straight;
        for (const auto& [key, ends] : nodes) {
            if (apart(key.first, key.second)) continue;
            const std::optional<Ball> chamber = ball(key.first, key.second);
            if (ends.size() < 2 && !chamber) continue;
            bool skin = chamber || ends.size() > 2;
            if (!skin) skin = Out(ends[0]).Dot(Out(ends[1])) > -0.94;   // a corner of 20 degrees or more
            for (End e : ends) met[e.tube][e.last] = true;
            const double inside = chamber ? chamber->radius : 0;
            if (skin) skins.push_back({{ends, true, inside}, chamber});
            else straight.push_back(ends);
            meetings.push_back({ends, skin, inside});
        }
        for (const auto& ends : straight) Flush(ends[0], ends[1]);
        Align(straight);
        // Each skin only reads the tubes: all at once, then the tubes give way to them.
        std::vector<std::future<Made>> making;
        for (const auto& s : skins) making.push_back(std::async(std::launch::async, [this, &s] { return Skin(s.first.ends, s.second); }));
        for (size_t i = 0; i < skins.size(); ++i) {
            Made made = making[i].get();
            if (made.joint.corners.empty()) continue;
            for (size_t k = 0; k < made.last.size(); ++k) {
                const End e = skins[i].first.ends[k];
                if (e.last) cut[e.tube][1] -= made.last[k]; else cut[e.tube][0] = made.last[k];
            }
            joints.push_back(std::move(made.joint));
        }
    }

private:
    Vec3 Out(End e) const { const Vec3 d = At(e, 1).at - At(e, 0).at; return d * (1 / std::max(d.Norm(), 1e-9)); }
    // Two pipes in line: one ring where they meet, the change of bore eased over a diameter or so either side.
    void Flush(End a, End b)
    {
        const double ra = At(a, 0).radius, rb = At(b, 0).radius, middle = 0.5 * (ra + rb), length = 3 * std::max(ra, rb);
        for (const auto& [e, r] : {std::pair{a, ra}, std::pair{b, rb}})
            for (int i = 0; i < (int)tubes[e.tube].rings.size(); ++i) {
                const double ease = Near(e, i, length);
                if (ease <= 0) break;
                At(e, i).radius += (middle - r) * ease;
            }
        Vec3 along = Out(a) - Out(b);
        along = along * (1 / along.Norm());
        for (End e : {a, b}) {
            Ring& ring = At(e, 0);
            Vec3 u = ring.u - along * ring.u.Dot(along);
            ring.u = u * (1 / u.Norm());
            ring.v = (ring.u.Cross(ring.v).Dot(along) < 0 ? along * -1.0 : along).Cross(ring.u);
        }
    }
    // Pipes in line share their corners too: each is turned about itself to match the one before.
    void Align(const std::vector<std::vector<End>>& straight)
    {
        std::vector<char> done(tubes.size(), 0);
        for (size_t start = 0; start < tubes.size(); ++start) {
            if (done[start]) continue;
            done[start] = 1;
            std::vector<int> todo{(int)start};
            while (!todo.empty()) {
                const int t = todo.back();
                todo.pop_back();
                for (const auto& ends : straight) for (int k = 0; k < 2; ++k) {
                    const End from = ends[k], to = ends[1 - k];
                    if (from.tube != t || done[to.tube]) continue;
                    done[to.tube] = 1;
                    todo.push_back(to.tube);
                    const Ring seat = At(to, 0);
                    const Vec3 u = At(from, 0).u;
                    const double turn = std::atan2(u.Dot(seat.v), u.Dot(seat.u)), c = std::cos(turn), s = std::sin(turn);
                    for (Ring& r : tubes[to.tube].rings) { const Vec3 ru = r.u, rv = r.v; r.u = ru * c + rv * s; r.v = rv * c - ru * s; }
                }
            }
        }
    }

    // The distance from a point to each pipe's wall, and the union of them with fillets k wide.
    struct Foot { double d = 1e9, along = 0; Vec3 axis; };   // along: rings from the meeting
    struct Field {
        const Tubes& all;
        const std::vector<End>& ends;
        std::optional<Ball> ball;
        std::vector<int> reach;      // rings of each pipe that count
        Vec3 node;
        double k = 0.01, fade = 1e9;   // fade: where the fillets have to be gone by

        Foot Wall(size_t e, Vec3 p) const
        {
            Foot best;
            for (int i = 0; i < reach[e]; ++i) {
                const Ring &a = all.At(ends[e], i), &b = all.At(ends[e], i + 1);
                const Vec3 leg = b.at - a.at;
                const double t = std::clamp((p - a.at).Dot(leg) / std::max(leg.Dot(leg), 1e-12), 0.0, 1.0);
                const Vec3 on = a.at + leg * t;
                const double d = (p - on).Norm() - (a.radius + (b.radius - a.radius) * t);
                if (d < best.d) best = {d, i + t, on};
            }
            return best;
        }
        double Width(Vec3 p) const { return std::max(1e-5, k * std::clamp((fade - (p - node).Norm()) / (0.35 * fade), 0.0, 1.0)); }
        double operator()(Vec3 p) const
        {
            double d[24];
            Vec3 out[24];
            size_t n = 0, first = 0;
            const auto add = [&](double distance, Vec3 axis) {
                const Vec3 from = p - axis;
                d[n] = distance;
                out[n] = from * (1 / std::max(from.Norm(), 1e-9));
                if (d[n] < d[first]) first = n;
                ++n;
            };
            for (size_t e = 0; e < ends.size() && n < 23; ++e) { const Foot f = Wall(e, p); add(f.d, f.axis); }
            if (ball) add((p - ball->at).Norm() - ball->radius, ball->at);
            // The deepest fillet only, and none between walls that run on into one another: pipes in line do not swell.
            const double w = Width(p);
            double deepest = 0;
            for (size_t i = 0; i < n; ++i) if (i != first) {
                const double h = std::max(0.0, 1 - (d[i] - d[first]) / w), turn = std::min(1.0, 1.3 * (1 - out[i].Dot(out[first])));
                deepest = std::max(deepest, h * h * turn);
            }
            return d[first] - 0.25 * w * deepest;
        }
        Vec3 Slope(Vec3 p) const
        {
            constexpr double h = 4e-4;
            const auto& f = *this;
            const Vec3 g{f(p + Vec3{h, 0, 0}) - f(p - Vec3{h, 0, 0}), f(p + Vec3{0, h, 0}) - f(p - Vec3{0, h, 0}), f(p + Vec3{0, 0, h}) - f(p - Vec3{0, 0, h})};
            return g * (1 / std::max(g.Norm(), 1e-12));
        }
    };

    struct Spot { Point point; int pipe; double over; };   // over: past that pipe's cut, in rings
    // Evens out what is shorter than about three radii, every corner, and leaves the pipes their width (Taubin 1995:
    // each step in is followed by one out). Towards the cuts it lets go: there the skin meets the tubes.
    static void Relax(std::vector<Spot>& spots, const std::vector<std::array<int, 4>>& quads)
    {
        std::vector<Vec3> sum(spots.size());
        std::vector<int> count(spots.size());
        for (int pass = 0; pass < 30; ++pass) {
            std::fill(sum.begin(), sum.end(), Vec3{});
            std::fill(count.begin(), count.end(), 0);
            for (const auto& q : quads) for (int i = 0; i < 4; ++i) {
                const int a = q[i], b = q[(i + 1) % 4];
                sum[a] = sum[a] + spots[b].point.at; ++count[a];
                sum[b] = sum[b] + spots[a].point.at; ++count[b];
            }
            for (size_t i = 0; i < spots.size(); ++i) if (count[i]) {
                const double free = std::clamp(-spots[i].over / 1.5, 0.0, 1.0);
                spots[i].point.at = spots[i].point.at + (sum[i] * (1.0 / count[i]) - spots[i].point.at) * ((pass % 2 ? -0.53 : 0.5) * free);
            }
        }
        for (const auto& q : quads) {
            const Vec3 n = (spots[q[2]].point.at - spots[q[0]].point.at).Cross(spots[q[3]].point.at - spots[q[1]].point.at);
            // The quads' sides are not ordered: outwards is away from the axis.
            for (int i : q) { Point& p = spots[i].point; p.normal = p.normal + n * (n.Dot(p.at - p.axis) < 0 ? -1.0 : 1.0); }
        }
        for (Spot& s : spots) s.point.normal = s.point.normal * (1 / std::max(s.point.normal.Norm(), 1e-12));
    }
    struct Made { Joint joint; std::vector<int> last; };   // last: the ring at which each pipe takes over
    Made Skin(const std::vector<End>& ends, const std::optional<Ball>& ball) const
    {
        Field field{*this, ends, ball, {}, At(ends[0], 0).at};
        double thin = 1e9, wide = 0;
        for (End e : ends) { thin = std::min(thin, At(e, 0).radius); wide = std::max(wide, At(e, 0).radius); }
        field.k = 1.2 * thin;
        // Each tube draws itself from where it is clear of the others.
        std::vector<int> most, last;
        for (End e : ends) {
            const int n = (int)tubes[e.tube].rings.size() - 1;
            most.push_back(Share(e));
            field.reach.push_back(n);
        }
        for (size_t e = 0; e < ends.size(); ++e) {
            int at = 1;
            for (; at < most[e]; ++at) {
                const Ring& ring = At(ends[e], at);
                if ((ring.at - field.node).Norm() > 0.45) break;
                double room = 1e9;
                for (int s = 0; s < kSides; ++s) {
                    const double a = s * 2 * kPi / kSides;
                    const Vec3 p = ring.at + (ring.u * std::cos(a) + ring.v * std::sin(a)) * ring.radius;
                    for (size_t o = 0; o < ends.size(); ++o) if (o != e) room = std::min(room, field.Wall(o, p).d);
                    if (ball) room = std::min(room, (p - ball->at).Norm() - ball->radius);
                }
                if (room > 1.02 * field.k) break;
            }
            if (at >= most[e] || (At(ends[e], at).at - field.node).Norm() > 0.45) field.fade = std::min(field.fade, (At(ends[e], at).at - field.node).Norm());
            last.push_back(at);
        }
        for (size_t e = 0; e < ends.size(); ++e) field.reach[e] = std::min(field.reach[e], last[e] + 2);

        // Surface nets: a point in every cell the wall passes through, drawn onto the wall.
        Vec3 low = field.node, high = field.node;
        const auto grow = [&](Vec3 p, double r) {
            low = {std::min(low.x, p.x - r), std::min(low.y, p.y - r), std::min(low.z, p.z - r)};
            high = {std::max(high.x, p.x + r), std::max(high.y, p.y + r), std::max(high.z, p.z + r)};
        };
        for (size_t e = 0; e < ends.size(); ++e) for (int i = 0; i <= field.reach[e]; ++i) grow(At(ends[e], i).at, At(ends[e], i).radius);
        if (ball) grow(ball->at, ball->radius);
        const Vec3 size = high - low;
        const double cell = std::max(thin / 3, std::max({size.x, size.y, size.z}) / 64), margin = 3 * cell + 0.3 * field.k;
        low = low - Vec3{margin, margin, margin};
        const int nx = (int)((size.x + 2 * margin) / cell) + 2, ny = (int)((size.y + 2 * margin) / cell) + 2, nz = (int)((size.z + 2 * margin) / cell) + 2;
        const auto index = [&](int x, int y, int z) { return ((size_t)z * ny + y) * nx + x; };
        const auto corner = [&](int x, int y, int z) { return low + Vec3{x * cell, y * cell, z * cell}; };
        std::vector<float> value((size_t)nx * ny * nz, 1e3f);
        const auto fill = [&](Vec3 p, double r) {
            const int x0 = (int)((p.x - r - low.x) / cell), y0 = (int)((p.y - r - low.y) / cell), z0 = (int)((p.z - r - low.z) / cell), n = (int)(2 * r / cell) + 2;
            for (int z = std::max(z0, 0); z < std::min(z0 + n, nz); ++z) for (int y = std::max(y0, 0); y < std::min(y0 + n, ny); ++y)
                for (int x = std::max(x0, 0); x < std::min(x0 + n, nx); ++x) if (float& v = value[index(x, y, z)]; v == 1e3f) v = (float)field(corner(x, y, z));
        };
        for (size_t e = 0; e < ends.size(); ++e) for (int i = 0; i <= field.reach[e]; ++i) {
            const double step = i < field.reach[e] ? (At(ends[e], i + 1).at - At(ends[e], i).at).Norm() : 0;
            fill(At(ends[e], i).at, At(ends[e], i).radius + step + margin);
        }
        if (ball) fill(ball->at, ball->radius + margin);

        std::vector<Spot> spots;
        std::vector<int> spot(value.size(), -1);
        for (int z = 0; z + 1 < nz; ++z) for (int y = 0; y + 1 < ny; ++y) for (int x = 0; x + 1 < nx; ++x) {
            Vec3 sum;
            int count = 0;
            for (int axis = 0; axis < 3; ++axis) for (int q = 0; q < 4; ++q) {
                int a[3] = {x, y, z};
                a[(axis + 1) % 3] += q & 1;
                a[(axis + 2) % 3] += q >> 1;
                int b[3] = {a[0], a[1], a[2]};
                ++b[axis];
                const float va = value[index(a[0], a[1], a[2])], vb = value[index(b[0], b[1], b[2])];
                if ((va < 0) == (vb < 0)) continue;
                const double t = va / (va - vb);
                sum = sum + corner(a[0], a[1], a[2]) * (1 - t) + corner(b[0], b[1], b[2]) * t;
                ++count;
            }
            if (!count) continue;
            Spot s{};
            s.point.at = sum * (1.0 / count);
            for (int i = 0; i < 2; ++i) {
                const Vec3 by = field.Slope(s.point.at) * -field(s.point.at);
                s.point.at = s.point.at + by * std::min(1.0, 0.7 * cell / std::max(by.Norm(), 1e-12));
            }
            Hang(s.point, field, last, s.pipe, s.over);
            spot[index(x, y, z)] = (int)spots.size();
            spots.push_back(s);
        }
        std::vector<std::array<int, 4>> quads;
        for (int z = 1; z + 1 < nz; ++z) for (int y = 1; y + 1 < ny; ++y) for (int x = 1; x + 1 < nx; ++x) for (int axis = 0; axis < 3; ++axis) {
            int b[3] = {x, y, z};
            ++b[axis];
            if ((value[index(x, y, z)] < 0) == (value[index(b[0], b[1], b[2])] < 0)) continue;
            std::array<int, 4> quad;
            for (int q = 0; q < 4; ++q) {
                int c[3] = {x, y, z};
                c[(axis + 1) % 3] -= q == 1 || q == 2;
                c[(axis + 2) % 3] -= q >= 2;
                quad[q] = spot[index(c[0], c[1], c[2])];
            }
            if (*std::min_element(quad.begin(), quad.end()) >= 0) quads.push_back(quad);
        }
        Relax(spots, quads);
        for (Spot& s : spots) Hang(s.point, field, last, s.pipe, s.over);

        Joint joint;
        std::vector<int> kept(spots.size(), -1);
        const auto keep = [&](int i) {
            if (kept[i] < 0) { kept[i] = (int)joint.points.size(); joint.points.push_back(spots[i].point); }
            return (unsigned)kept[i];
        };
        // Where the skin crosses a pipe's cut, a point on the tube's own ring.
        std::map<std::pair<int, int>, unsigned> seams;
        const auto seam = [&](int in, int out) {
            const auto known = seams.find({in, out});
            if (known != seams.end()) return known->second;
            const Spot &a = spots[in], &b = spots[out];
            const End e = ends[b.pipe];
            const Ring& ring = At(e, last[b.pipe]);
            const double t = a.pipe == b.pipe ? a.over / (a.over - b.over) : 0.5;
            const Vec3 to = a.point.at + (b.point.at - a.point.at) * t - ring.at;
            const double angle = std::atan2(to.Dot(ring.v), to.Dot(ring.u)), side = 2 * kPi / kSides;
            const double off = angle - side * std::floor(angle / side);
            Point p;
            p.axis = ring.at;
            p.normal = ring.u * std::cos(angle) + ring.v * std::sin(angle);
            p.at = ring.at + p.normal * (ring.radius * std::cos(side / 2) / std::cos(off - side / 2));
            const int n = (int)tubes[e.tube].rings.size() - 1, i = e.last ? n - last[b.pipe] : last[b.pipe];
            p.holds[0] = {e.tube, std::min(i, n - 1), i == n ? 1.0f : 0.0f, 1.0f};
            joint.points.push_back(p);
            return seams[{in, out}] = (unsigned)joint.points.size() - 1;
        };
        const auto triangle = [&](int a, int b, int c) {
            const int i[3] = {a, b, c};
            std::vector<unsigned> round;
            for (int k = 0; k < 3; ++k) {
                const int p = i[k], q = i[(k + 1) % 3];
                const bool in = spots[p].over <= 0, next = spots[q].over <= 0;
                if (in) round.push_back(keep(p));
                if (in != next) round.push_back(in ? seam(p, q) : seam(q, p));
            }
            for (size_t k = 2; k < round.size(); ++k) joint.corners.insert(joint.corners.end(), {round[0], round[k - 1], round[k]});
        };
        for (const auto& q : quads) { triangle(q[0], q[1], q[2]); triangle(q[0], q[2], q[3]); }
        return {std::move(joint), std::move(last)};
    }
    void Hang(Point& p, const Field& field, const std::vector<int>& last, int& pipe, double& over) const
    {
        std::vector<Foot> feet;
        double least = 1e9;
        pipe = 0;
        for (size_t e = 0; e < field.ends.size(); ++e) {
            feet.push_back(field.Wall(e, p.at));
            if (feet[e].d < least) { least = feet[e].d; pipe = (int)e; }
        }
        const double ball = field.ball ? (p.at - field.ball->at).Norm() - field.ball->radius : 1e9;
        over = ball < least ? -1e3 : feet[pipe].along - last[pipe];
        least = std::min(least, ball);
        // Near the cut only the pipe itself counts.
        const double wide = field.k * std::clamp(-over / (0.35 * last[pipe]), 1e-3, 1.0);
        const auto weigh = [&](double d) { const double x = std::max(0.0, 1 - (d - least) / wide); return x * x; };
        std::vector<std::pair<double, size_t>> order;
        for (size_t e = 0; e < feet.size(); ++e) order.push_back({-weigh(feet[e].d), e});
        std::sort(order.begin(), order.end());
        double total = weigh(ball), held = 0;
        for (size_t i = 0; i < std::min<size_t>(4, order.size()); ++i) { total -= order[i].first; held -= order[i].first; }
        p.axis = field.ball ? field.ball->at * (weigh(ball) / total) : Vec3{};
        for (size_t i = 0; i < std::min<size_t>(4, order.size()); ++i) {
            const size_t e = order[i].second;
            const double w = -order[i].first;
            p.axis = p.axis + feet[e].axis * (w / total);
            const End end = field.ends[e];
            const int n = (int)tubes[end.tube].rings.size() - 1;
            // A chamber's own gas is that of its pipes' ends.
            const double along = held > 0 ? feet[e].along * held / total : 0, place = end.last ? n - along : along;
            const int ring = std::clamp((int)place, 0, n - 1);
            p.holds[i] = {end.tube, ring, (float)(place - ring), (float)(held > 0 ? w / held : i == 0)};
        }
    }
};

} // namespace scene
