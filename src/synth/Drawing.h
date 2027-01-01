// Shared pipe drawing reader and filleted centreline measurements.
#pragma once

#include "../core/Camera.h"
#include "../core/Preset.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <map>
#include <optional>
#include <sstream>
#include <string_view>

namespace syn {

using es::Vec3;
constexpr double kDrawingPi = 3.141592653589793;

struct Drawing {
    struct Stop { Vec3 p; double d = 0, r = 0; };   // bore and fillet radius, m
    struct Path { std::string a, b; std::vector<Stop> stops; };
    struct Wastegate { std::string inlet; Vec3 base; };
    std::map<std::string, Vec3> nodes;
    std::vector<Path> paths;
    std::optional<Vec3> turbo;
    std::optional<Wastegate> wastegate;
    double rollDeg = 0;
    int turboBlades = 0;
    // A pent-roof head, intake then exhaust: valve angle from the bore (deg; 0 = schematic upright valves) and length (m).
    std::array<double, 2> valveAngle{}, valveLength{};
    bool initial = false;
    bool descendingCylinders = false;
    bool twinSpark = false;
    bool Empty() const { return std::none_of(paths.begin(), paths.end(), [](const Path& p) { return !p.stops.empty(); }); }
};

inline std::string LowerCase(std::string s)
{
    for (char& ch : s) ch = (char)std::tolower((unsigned char)ch);
    return s;
}

// Rows the editor wrote: node = <name> x y z and path = <from> <to> | x y z d(mm) r(m) | ... A row that does not
// read is left out (the editor does the same), so a half-typed drawing still shows what is whole.
inline Drawing ParseDrawing(const es::Preset& p, const char* section)
{
    Drawing d;
    for (const auto& row : p.network) {
        if (row.first != section) continue;
        const size_t eq = row.second.find('=');
        if (eq == std::string::npos) continue;
        std::string key;
        std::istringstream(row.second.substr(0, eq)) >> key;
        key = LowerCase(key);
        const std::string value = row.second.substr(eq + 1);
        if (key == "turbo" && std::string_view(section) == "geometry.engine") {
            std::istringstream in(value);
            Vec3 at;
            if (in >> at.x >> at.y >> at.z && at.Finite()) d.turbo = at;
        } else if (key == "cylinderorder" && std::string_view(section) == "geometry.engine") {
            std::string order;
            if (std::istringstream(value) >> order) d.descendingCylinders = LowerCase(order) == "descending";
        } else if (key == "sparkplugs" && std::string_view(section) == "geometry.engine") {
            int count = 0;
            if (std::istringstream(value) >> count) d.twinSpark = count == 2;
        } else if (key == "rolldeg" && std::string_view(section) == "geometry.engine") {
            double angle = 0;
            if (std::istringstream(value) >> angle && std::abs(angle) < 90) d.rollDeg = angle;
        } else if ((key == "valveangle" || key == "valvelength") && std::string_view(section) == "geometry.engine") {
            const bool angle = key == "valveangle";
            std::istringstream in(value);
            double a = 0, b = 0;
            const double most = angle ? 45 : 250;
            if (in >> a >> b && a > 0 && b > 0 && a <= most && b <= most) {
                if (angle) d.valveAngle = {a, b};
                else d.valveLength = {a * 1e-3, b * 1e-3};
            }
        } else if (key == "turboblades" && std::string_view(section) == "geometry.engine") {
            int count = 0;
            if (std::istringstream(value) >> count && count >= 3 && count <= 24) d.turboBlades = count;
        } else if (key == "wastegate" && std::string_view(section) == "geometry.exhaust") {
            Drawing::Wastegate gate;
            std::string extra;
            std::istringstream in(value);
            if (in >> gate.inlet >> gate.base.x >> gate.base.y >> gate.base.z && !(in >> extra) && gate.base.Finite()) {
                gate.inlet = LowerCase(gate.inlet);
                d.wastegate = gate;
            }
        } else if (key == "initial") {
            int initial = 0;
            if (std::istringstream(value) >> initial) d.initial = initial == 1;
        } else if (key == "node") {
            std::istringstream in(value);
            std::string name;
            Vec3 at;
            if (in >> name >> at.x >> at.y >> at.z && at.Finite()) d.nodes[LowerCase(name)] = at;
        } else if (key == "path") {
            Drawing::Path path;
            std::istringstream parts(value);
            std::string part;
            bool ends = false, ok = true;
            while (ok && std::getline(parts, part, '|')) {
                std::istringstream in(part);
                if (!ends) {
                    std::string extra;
                    ok = (in >> path.a >> path.b) && !(in >> extra);
                    ends = true;
                    continue;
                }
                Drawing::Stop stop;
                double mm = 0;
                std::string extra;
                ok = (in >> stop.p.x >> stop.p.y >> stop.p.z >> mm >> stop.r) && !(in >> extra) &&
                    stop.p.Finite() && std::isfinite(mm) && std::isfinite(stop.r) && mm > 0 && stop.r >= 0;
                stop.d = mm * 1e-3;
                path.stops.push_back(stop);
            }
            if (path.a.empty() || path.b.empty()) continue;
            // Keep the ordinal of unreadable paths so later parallel pipes still match.
            if (!ok || path.stops.size() < 2) path.stops.clear();
            path.a = LowerCase(path.a);
            path.b = LowerCase(path.b);
            d.paths.push_back(std::move(path));
        }
    }
    // A pipe ends on its nodes: where a node row moved one, the pipe follows (as in the editor).
    for (Drawing::Path& path : d.paths) {
        if (path.stops.empty()) continue;
        const auto a = d.nodes.find(path.a), b = d.nodes.find(path.b);
        if (a != d.nodes.end()) path.stops.front().p = a->second;
        if (b != d.nodes.end()) path.stops.back().p = b->second;
    }
    return d;
}

// The centreline of a path: straight legs with a fillet of each waypoint's radius at its corner, the two fillets
// of a leg scaled down together where they would not fit on it (the editor's rule, geometry.js measure()).
struct PipeShape {
    struct Bend { double fraction, degrees, ratio, bore; Vec3 position; };
    struct Bore { double fraction, diameter; };
    std::vector<Bend> bends;
    std::vector<Bore> bores;
    std::vector<Drawing::Stop> samples;
    Vec3 tangentA, tangentB;   // pointing out of the pipe at either end
    double length = 0, wallArea = 0;
};

inline PipeShape MeasureDrawing(const std::vector<Drawing::Stop>& stops)
{
    PipeShape shape;
    if (stops.size() < 2) return shape;
    const size_t n = stops.size();
    std::vector<Vec3> dir(n - 1);
    std::vector<double> len(n - 1), angle(n, 0.0), cut(n, 0.0);
    for (size_t i = 0; i + 1 < n; ++i) {
        const Vec3 leg = stops[i + 1].p - stops[i].p;
        len[i] = leg.Norm();
        if (!std::isfinite(len[i])) return {};
        dir[i] = leg * (1 / std::max(len[i], 1e-12));
        if (len[i] > 1e-12) {
            if (shape.tangentA.Norm() == 0) shape.tangentA = dir[i] * -1;
            shape.tangentB = dir[i];
        }
    }
    for (size_t i = 1; i + 1 < n; ++i) {
        if (!(len[i - 1] > 0) || !(len[i] > 0)) continue;
        angle[i] = std::acos(std::clamp(dir[i - 1].Dot(dir[i]), -1.0, 1.0));
        if (angle[i] > 1e-6 && angle[i] < kDrawingPi - 1e-6) cut[i] = stops[i].r * std::tan(angle[i] / 2);
    }
    for (size_t i = 0; i + 1 < n; ++i) {
        const double total = cut[i] + cut[i + 1];
        if (total > len[i]) { cut[i] *= len[i] / total; cut[i + 1] *= len[i] / total; }
    }
    auto& line = shape.samples;
    line.push_back(stops.front());
    shape.bores.push_back({0, stops.front().d});
    for (size_t i = 1; i < n; ++i) {
        const double straight = std::max(0.0, len[i - 1] - cut[i - 1] - cut[i]);
        shape.length += straight;
        shape.wallArea += kDrawingPi * 0.5 * (stops[i - 1].d + stops[i].d) * straight;
        if (!(cut[i] > 0)) {
            line.push_back(stops[i]);
            shape.bores.push_back({shape.length, stops[i].d});
            // An unrounded corner still turns the flow. A zero radius uses the tightest elbow in the loss table.
            if (angle[i] > 1e-6)
                shape.bends.push_back({shape.length, angle[i] * 180 / kDrawingPi, 0, stops[i].d, stops[i].p});
            continue;
        }
        const double radius = cut[i] / std::tan(angle[i] / 2);
        const Vec3 in = dir[i - 1];
        Vec3 axis = in.Cross(dir[i]);
        axis = axis * (1 / axis.Norm());
        const Vec3 radial = in.Cross(axis) * radius;
        const Vec3 centre = stops[i].p - in * cut[i] - radial;
        const double arc = radius * angle[i];
        const double half = 0.5 * angle[i];
        const Vec3 mid = centre + radial * std::cos(half) + axis.Cross(radial) * std::sin(half);
        shape.bends.push_back({shape.length + 0.5 * arc, angle[i] * 180 / kDrawingPi, radius / stops[i].d, stops[i].d, mid});
        shape.bores.push_back({shape.length + 0.5 * arc, stops[i].d});
        shape.length += arc;
        shape.wallArea += kDrawingPi * stops[i].d * arc;
        const int divisions = std::max(1, (int)std::ceil(angle[i] / (kDrawingPi / 12)));
        for (int j = 0; j <= divisions; ++j) {
            const double t = angle[i] * j / divisions;
            // radial is perpendicular to the axis: Rodrigues' rotation without its third term.
            const Vec3 turned = radial * std::cos(t) + axis.Cross(radial) * std::sin(t);
            line.push_back({centre + turned, stops[i].d, 0});
        }
    }
    if (shape.length > 0) {
        for (auto& bend : shape.bends) bend.fraction /= shape.length;
        for (auto& bore : shape.bores) bore.fraction /= shape.length;
    }
    return shape;
}

inline std::vector<Drawing::Stop> Centreline(const std::vector<Drawing::Stop>& stops)
{
    return MeasureDrawing(stops).samples;
}

} // namespace syn
