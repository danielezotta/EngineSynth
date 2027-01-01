#include <charconv>
#include "Network.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <emmintrin.h>
#include <limits>
#include <sstream>

namespace syn {

namespace {
constexpr float kR = 287.0f;

// A step's k: the Bernoulli change of section between the two bores (the gas runs from the area au to the area ad)
// plus the loss. The loss is Borda-Carnot (1 - r)^2 on the upstream head for an expansion and 0.5 (1 - r) on the
// downstream head for a contraction (r = the small area over the large). Equal areas: 0, the joint is transparent.
float StepK(float au, float ad, float rho, float bendK)
{
    if (ad > au) {   // expansion: the gas slows down and the pressure recovers, less the Borda-Carnot loss
        const float r = au / ad;
        return 0.5f * rho * (1.0f / (ad * ad) - 1.0f / (au * au) + (1.0f - r) * (1.0f - r) / (au * au));
    }
    if (ad < au) {   // contraction: the gas speeds up (Bernoulli) and the loss rides on the downstream head
        const float r = ad / au;
        return 0.5f * rho * (1.0f / (ad * ad) - 1.0f / (au * au) + 0.5f * (1.0f - r) / (ad * ad));
    }
    return bendK > 0 ? 0.5f * rho * bendK / (au * au) : 0.0f;
}

template<size_t N>
float Interpolate(float x, const float (&xs)[N], const float (&ys)[N])
{
    const auto hi = std::upper_bound(xs, xs + N, x);
    if (hi == xs) return ys[0];
    if (hi == xs + N) return ys[N - 1];
    const size_t i = hi - xs - 1;
    return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / (xs[i + 1] - xs[i]);
}

float ElbowLoss(float angle, float radiusRatio)
{
    // ASHRAE Principles of HVAC, 9th ed., supplementary fitting 3-1 (Locklin and Idelchik).
    constexpr float radii[] = {0.5f, 0.75f, 1, 1.5f, 2, 2.5f};
    constexpr float loss[] = {0.71f, 0.33f, 0.22f, 0.15f, 0.13f, 0.12f};
    constexpr float angles[] = {0, 20, 30, 45, 60, 75, 90, 110, 130, 150, 180};
    constexpr float factor[] = {0, 0.31f, 0.45f, 0.60f, 0.78f, 0.90f, 1, 1.13f, 1.20f, 1.28f, 1.40f};
    return Interpolate(radiusRatio, radii, loss) *
        (std::floor(angle / 180) * factor[10] + Interpolate(std::fmod(angle, 180.0f), angles, factor));
}

float BendShortening(float length, float bore, float angle, float ratio)
{
    ratio = std::clamp(ratio, 0.5f, 100.0f);
    const float radius = ratio * bore;
    const float arc = std::min(length, radius * angle * (ac::kPi / 180));
    // Long-wave annular-flow estimate: reduced series inertance, unchanged compliance.
    const float k = 0.5f / ratio;
    return arc * (1 - std::sqrt(0.5f * (1 + std::sqrt(1 - k * k))));
}

float BoreAt(const PipeShape& shape, double fraction)
{
    const auto& bores = shape.bores;
    const auto hi = std::upper_bound(bores.begin(), bores.end(), fraction,
        [](double f, const PipeShape::Bore& b) { return f < b.fraction; });
    if (hi == bores.begin()) return (float)hi->diameter;
    const auto lo = hi - 1;
    if (hi == bores.end()) return (float)lo->diameter;
    const double t = (fraction - lo->fraction) / (hi->fraction - lo->fraction);
    return (float)(lo->diameter + t * (hi->diameter - lo->diameter));
}

// Subdivide at bends first. Profile cuts use the same step junctions and share the eight-cell budget.
void ShapeCells(const Pipe& pipe, float endDiameter, const PipeShape& shape, float scale, float minLen,
                bool profile, std::vector<Pipe>& cells, std::vector<float>& losses)
{
    struct Cut { float at, angle, ratio; };
    std::vector<Cut> cuts;
    const int maxCells = std::clamp((int)(pipe.len / minLen), 1, 8);
    if (scale > 0 && maxCells > 1) {
        for (const auto& bend : shape.bends)
            cuts.push_back({std::clamp((float)(bend.fraction * pipe.len), minLen, pipe.len - minLen),
                            (float)bend.degrees, (float)bend.ratio});
        while (cuts.size() > 1) {
            size_t closest = 0;
            for (size_t i = 1; i + 1 < cuts.size(); ++i)
                if (cuts[i + 1].at - cuts[i].at < cuts[closest + 1].at - cuts[closest].at) closest = i;
            Cut& a = cuts[closest];
            const Cut& b = cuts[closest + 1];
            if ((int)cuts.size() < maxCells && b.at - a.at >= minLen) break;
            const float share = b.angle / (a.angle + b.angle);
            a.at += share * (b.at - a.at);
            a.ratio += share * (b.ratio - a.ratio);
            a.angle += b.angle;
            cuts.erase(cuts.begin() + closest + 1);
        }
    }
    if (profile || endDiameter != pipe.diam) {
        double low = std::min(pipe.diam, endDiameter), high = std::max(pipe.diam, endDiameter);
        if (profile) {
            const auto extrema = std::minmax_element(shape.bores.begin(), shape.bores.end(),
                [](const auto& a, const auto& b) { return a.diameter < b.diameter; });
            low = extrema.first->diameter;
            high = extrema.second->diameter;
        }
        const double logArea = 2 * std::log(high / low);
        const int target = 2 + (int)std::ceil(std::min(6.0, 2 * logArea + 2 * pipe.len));
        const int cells = std::min(maxCells, target + (int)cuts.size());
        if (cuts.empty()) {
            for (int i = 1; i < cells; ++i) cuts.push_back({pipe.len * i / cells, 0, 0});
        }
        // With bends already placed, split the longest available cells.
        while ((int)cuts.size() + 1 < cells) {
            size_t split = 0;
            float lo = 0, longest = 0, at = 0;
            for (size_t i = 0; i <= cuts.size(); ++i) {
                const float hi = i == cuts.size() ? pipe.len : cuts[i].at;
                if (hi - lo > longest) { longest = hi - lo; at = lo + longest / 2; split = i; }
                lo = hi;
            }
            if (longest < 2 * minLen) break;
            cuts.insert(cuts.begin() + split, {at, 0, 0});
        }
    }
    cells.assign(cuts.size() + 1, pipe);
    losses.resize(cuts.size());
    float lo = 0;
    for (size_t i = 0; i < cells.size();) {
        // Cells on either side of a bend share a bore. A run of bends samples at the centre of that run.
        size_t last = i;
        while (last < cuts.size() && cuts[last].angle > 0) ++last;
        const float end = last == cuts.size() ? pipe.len : cuts[last].at;
        const float fraction = (lo + end) / (2 * pipe.len);
        const float bore = profile ? BoreAt(shape, fraction) : pipe.diam + fraction * (endDiameter - pipe.diam);
        for (; i <= last; ++i) {
            const float hi = i == cuts.size() ? pipe.len : cuts[i].at;
            Pipe& cell = cells[i];
            cell.len = hi - lo;
            cell.diam = bore;
            cell.area = 0.25f * ac::kPi * bore * bore;
            lo = hi;
        }
    }
    for (size_t i = 0; i < cuts.size(); ++i) {
        const Cut& cut = cuts[i];
        if (cut.angle == 0) continue;
        losses[i] = scale * ElbowLoss(cut.angle, cut.ratio);
        const float length = cells[i].len + cells[i + 1].len;
        const float shorten = std::min(0.05f * length, scale * BendShortening(pipe.len, cells[i].diam, cut.angle, cut.ratio));
        cells[i].bendShortening += cells[i].len / length * shorten;
        cells[i + 1].bendShortening += cells[i + 1].len / length * shorten;
    }
    for (Pipe& cell : cells) cell.bendShortening = std::min(0.05f * cell.len, cell.bendShortening);
}

// m ? a : b, lane by lane.
inline __m128 Pick(__m128 m, __m128 a, __m128 b) { return _mm_or_ps(_mm_and_ps(m, a), _mm_andnot_ps(m, b)); }
inline __m128 Abs(__m128 v) { return _mm_andnot_ps(_mm_set1_ps(-0.0f), v); }

// Velocities u (m/s, > 0: out of the pipe into the node) at four pipe ends where the waves `in` arrive against node
// pressure pn: the end's static pressure exceeds pn by k 1/2 rho u|u| in the flow direction, solved in closed
// form; k = K_exit - 1 out of the pipe (the free jet keeps the node's static pressure and loses its dynamic
// head; a K_exit under 1, pressure recovery, is taken as 0), 1 + K_entry into it (the gas accelerates from
// rest). Passive: |u| never exceeds the lossless (in - out) / (rho c). fall: minus its slope in pn. The wave sent
// back into the pipe is in - rho c u. out, back: the losses by the direction, k 1/2 rho.
inline __m128 EndFlow(__m128 in, __m128 z, __m128 out, __m128 back, __m128 pn, __m128& fall)
{
    const __m128 d = _mm_sub_ps(_mm_add_ps(in, in), pn), size = Abs(d);   // rho c u with no loss
    const __m128 a = Pick(_mm_cmpgt_ps(d, _mm_setzero_ps()), out, back), a2 = _mm_add_ps(a, a);
    // u = (sqrt(z^2 + 4 a |d|) - z) / 2a, rationalised: no cancellation when the loss is small.
    const __m128 root = _mm_sqrt_ps(_mm_add_ps(_mm_mul_ps(z, z), _mm_mul_ps(_mm_add_ps(a2, a2), size)));
    const __m128 u = _mm_div_ps(_mm_add_ps(size, size), _mm_add_ps(z, root));
    fall = _mm_div_ps(_mm_set1_ps(1), _mm_add_ps(z, _mm_mul_ps(a2, u)));
    return _mm_or_ps(u, _mm_and_ps(d, _mm_set1_ps(-0.0f)));
}
}

int Network::NodeId(const std::string& name)
{
    for (size_t i = 0; i < nodes_.size(); ++i)
        if (nodes_[i].name == name) return (int)i;
    Node n;
    n.name = name;
    if (name.rfind("port", 0) == 0 && name.size() > 4) {
        n.kind = NodeKind::Port;
        int port = 0;
        const char* end = name.data() + name.size();
        auto parsed = std::from_chars(name.data() + 4, end, port);
        n.cyl = parsed.ec == std::errc{} && parsed.ptr == end && port > 0 ? port - 1 : -1;
    }
    nodes_.push_back(n);
    return (int)nodes_.size() - 1;
}

namespace {

// A drawing's paths by the nodes they join; parallel pipes take theirs in the order both are written.
class DrawnPaths {
    using Ends = std::pair<std::string, std::string>;
    std::map<Ends, std::vector<const Drawing::Path*>> paths_;
    std::map<Ends, size_t> taken_;

public:
    explicit DrawnPaths(const Drawing* drawing)
    {
        if (drawing && !drawing->initial)
            for (const auto& path : drawing->paths) paths_[{path.a, path.b}].push_back(&path);
    }
    PipeShape Next(const std::string& a, const std::string& b)   // length 0: not drawn
    {
        const auto group = paths_.find({a, b});
        if (group == paths_.end()) return {};
        const size_t index = taken_[{a, b}]++;
        if (index >= group->second.size()) return {};
        const auto& stops = group->second[index]->stops;
        const bool sane = std::all_of(stops.begin(), stops.end(), [](const auto& stop) {
            return stop.d >= 1e-6 && stop.d <= 2 && stop.r <= 1e100 &&
                   std::max({std::abs(stop.p.x), std::abs(stop.p.y), std::abs(stop.p.z)}) <= 100;
        });
        return sane ? MeasureDrawing(stops) : PipeShape{};
    }
};

}

void Network::Place(const Drawing& drawing)
{
    if (!drawnPipes_.empty()) return;
    DrawnPaths paths(&drawing);
    for (const auto& chain : chains_) {
        PipeShape shape = paths.Next(nodes_[chain.a].name, nodes_[chain.b].name);
        if (shape.length > 0) drawnPipes_.push_back({chain.a, chain.b, chain.first, chain.count, std::move(shape)});
    }
}

bool Network::Parse(const std::vector<std::string>& lines, int cylinders, std::string& err, float bendLoss, float fs, const Drawing* drawing, float drawnBendLoss)
{
    nodes_.clear(); pipes_.clear();
    chains_.clear(); drawnPipes_.clear(); pipeChain_.clear(); portVolume_.clear();
    throttle_ = compressor_ = turbine_ = bang_ = blower_ = -1;   // nothing of the last graph carries over
    turbines_.clear(); compressors_.clear();
    bool namedCompressor = false;
    plates_.clear();
    steps_.clear();
    portNode_.clear(); portPipe_.clear();
    tuned_ = false;
    // Elements that name pipes or open ends: resolved once every pipe and end is known.
    struct Pending { std::string key, a, b, raw; float v[3]; };
    std::vector<Pending> later;
    struct DrawingPipe { Pipe pipe; float endMm; const std::string* raw; float angle = 0, ratio = 0; };
    std::vector<DrawingPipe> authored;
    for (const std::string& raw : lines) {
        size_t eq = raw.find('=');
        if (eq == std::string::npos) { err = "network: no '=' in '" + raw + "'"; return false; }
        std::string key = LowerCase(raw.substr(0, eq));
        key.erase(std::remove_if(key.begin(), key.end(), [](char ch) { return std::isspace((unsigned char)ch); }), key.end());
        std::istringstream in(raw.substr(eq + 1));
        std::string a, b;
        // Nothing may follow an element's fields ("0.5x" read as 0.5 before).
        auto done = [&in]() { std::string rest; return !(in >> rest); };
        if (key == "pipe") {
            Pipe p;
            float mm = 0, endMm = 0;
            // Lengths and diameters within reason: a pipe's delay lines are allocated for its length.
            if (!(in >> a >> b >> p.len >> mm) || !(p.len > 0 && p.len <= 50) || !(mm > 0 && mm <= 2000)) {
                err = "network: pipe needs <from> <to> <length m, up to 50> <diameter mm, up to 2000> [<end diameter mm>]: '" + raw + "'"; return false;
            }
            endMm = mm;
            in >> std::ws;
            if (!in.eof() && (!(in >> endMm) || !done() || !(endMm > 0 && endMm <= 2000))) {
                err = "network: invalid pipe end diameter: '" + raw + "'"; return false;
            }
            p.diam = mm * 1e-3f;
            p.area = 0.25f * ac::kPi * p.diam * p.diam;
            p.a = NodeId(LowerCase(a));
            p.b = NodeId(LowerCase(b));
            authored.push_back({p, endMm * 1e-3f, &raw});
        } else if (key == "pipespec") {
            Pending d{key, "", "", raw, {0, 0, 0}};
            auto dimension = [&](float& value, float limit) {
                std::string token;
                if (!(in >> token)) return false;
                if (token == "-") { value = -1; return true; }
                std::istringstream num(token);
                return (num >> value) && num.eof() && value > 0 && value <= limit;
            };
            bool valid = (in >> d.a >> d.b) && dimension(d.v[0], 50) && dimension(d.v[1], 2000);
            if (valid) {
                in >> std::ws;
                if (!in.eof()) valid = dimension(d.v[2], 2000) && done();
            }
            if (!valid || (d.v[0] < 0 && d.v[1] < 0 && d.v[2] <= 0)) {
                err = "network: pipeSpec needs <from> <to> <length m or -> <bore mm or -> [<end bore mm or ->]: '" + raw + "'";
                return false;
            }
            later.push_back(d);
        } else if (key == "volume") {
            float l = 0;
            if (!(in >> a >> l) || !done() || !(l > 0 && l <= 10000)) { err = "network: volume needs <node> <litres, up to 10000>: '" + raw + "'"; return false; }
            Node& n = nodes_[NodeId(LowerCase(a))];
            n.kind = NodeKind::Volume; n.litres = l;
        } else if (key == "open") {
            float x, y, z;
            if (!(in >> a >> x >> y >> z) || !done() || std::fabs(x) > 100 || std::fabs(y) > 100 || std::fabs(z) > 100) {
                err = "network: open needs <node> <x> <y> <z> (m, within 100): '" + raw + "'"; return false;
            }
            Node& n = nodes_[NodeId(LowerCase(a))];
            n.kind = NodeKind::Open; n.x = x; n.y = y; n.z = z;
        } else if (key == "loss") {
            float ke, ki;
            if (!(in >> a >> ke >> ki) || !done() || !(ke >= 0 && ke <= 100) || !(ki >= 0 && ki <= 100)) {
                err = "network: loss needs <node> <exit K> <entry K> (0..100): '" + raw + "'"; return false;
            }
            Node& n = nodes_[NodeId(LowerCase(a))];
            n.kExit = ke; n.kEntry = ki; n.explicitLoss = true;
        } else if (key == "throttle" || key == "compressor" || key == "turbine" || key == "bang") {
            if (!(in >> a) || !done()) { err = "network: " + key + " needs <node>: '" + raw + "'"; return false; }
            const int node = NodeId(LowerCase(a));
            if (key == "throttle") throttle_ = node;
            else if (key == "bang") bang_ = node;
            else {   // one each, or two on a twin-turbo engine
                std::vector<int>& all = key == "turbine" ? turbines_ : compressors_;
                if (std::find(all.begin(), all.end(), node) == all.end()) all.push_back(node);
                if (all.size() > 2) { err = "network: at most two " + key + " nodes"; return false; }
                (key == "turbine" ? turbine_ : compressor_) = all.front();
            }
            if (key == "compressor") namedCompressor = true;
        } else if (key == "blower") {
            if (!(in >> a) || !done()) { err = "network: blower needs <node>: '" + raw + "'"; return false; }
            blower_ = NodeId(LowerCase(a));
        } else if (key == "plate") {
            float boreMm = 0;
            if (!(in >> a)) { err = "network: plate needs <node> [<bore mm>]: '" + raw + "'"; return false; }
            in >> std::ws;
            if (!in.eof() && (!(in >> boreMm) || !done() || !(boreMm > 0 && boreMm <= 2000))) {
                err = "network: invalid plate bore (want over 0..2000 mm): '" + raw + "'"; return false;
            }
            int id = NodeId(LowerCase(a));
            if (std::find(plates_.begin(), plates_.end(), id) != plates_.end()) { err = "network: plate " + LowerCase(a) + " given twice: '" + raw + "'"; return false; }
            plates_.push_back(id);
            float bore = boreMm * 1e-3f;
            nodes_[id].plateBoreArea = 0.25f * ac::kPi * bore * bore;
        } else if (key == "step") {
            if (!(in >> a) || !done()) { err = "network: step needs <node>: '" + raw + "'"; return false; }
            int id = NodeId(LowerCase(a));
            if (std::find(steps_.begin(), steps_.end(), id) != steps_.end()) { err = "network: step " + LowerCase(a) + " given twice: '" + raw + "'"; return false; }
            steps_.push_back(id);
        } else if (key == "bend") {
            Pending d{key, "", "", raw, {0, 0, 0}};
            if (!(in >> d.a >> d.b >> d.v[0] >> d.v[1]) || !done() ||
                !(d.v[0] > 0 && d.v[0] <= 36000) || !(d.v[1] > 0 && std::isfinite(d.v[1]))) {
                err = "network: bend needs <from> <to> <total angle deg> <mean r/D>: '" + raw + "'"; return false;
            }
            later.push_back(d);
        } else if (key == "absorb") {
            Pending d{key, "", "", raw, {0, 0, 0}};
            if (!(in >> d.a >> d.b >> d.v[0]) || !done() || !std::isfinite(d.v[0]) || !(d.v[0] >= 0 && d.v[0] <= 60)) {
                err = "network: absorb needs <nodeA> <nodeB> <high loss dB, 0..60>: '" + raw + "'"; return false;
            }
            later.push_back(d);
        } else if (key == "steepen") {
            Pending d{key, "", "", raw, {0, 0, 0}};
            if (!(in >> d.a >> d.b) || !done()) { err = "network: steepen needs <nodeA> <nodeB>: '" + raw + "'"; return false; }
            later.push_back(d);
        } else if (key == "axis") {
            Pending d{key, "", "", raw, {0, 0, 0}};
            if (!(in >> d.a >> d.v[0] >> d.v[1] >> d.v[2]) || !done() || !std::isfinite(d.v[0] + d.v[1] + d.v[2])) {
                err = "network: axis needs <open node> <forward> <left> <up>: '" + raw + "'"; return false;
            }
            later.push_back(d);
        } else if (key == "closed") {
            if (!(in >> a) || !done()) { err = "network: closed needs <node>: '" + raw + "'"; return false; }
            nodes_[NodeId(LowerCase(a))].kind = NodeKind::Closed;
        } else {
            err = "network: unknown element '" + key + "'";
            return false;
        }
    }
    for (const Pending& d : later) {
        if (d.key != "bend" && d.key != "pipespec") continue;
        DrawingPipe* match = nullptr;
        const auto a = LowerCase(d.a), b = LowerCase(d.b);
        for (auto& item : authored) {
            const auto& x = nodes_[item.pipe.a].name;
            const auto& y = nodes_[item.pipe.b].name;
            if ((x == a && y == b) || (d.key == "bend" && x == b && y == a)) {
                if (match) { err = "network: ambiguous " + d.key + ": '" + d.raw + "'"; return false; }
                match = &item;
            }
        }
        if (!match) { err = "network: missing pipe: '" + d.raw + "'"; return false; }
        if (d.key == "pipespec") {
            Pipe& pipe = match->pipe;
            if (d.v[0] > 0) pipe.len = d.v[0];
            if (d.v[1] > 0) {
                const bool uniform = match->endMm == pipe.diam;
                pipe.diam = d.v[1] * 1e-3f;
                pipe.area = 0.25f * ac::kPi * pipe.diam * pipe.diam;
                if (uniform && d.v[2] == 0) match->endMm = pipe.diam;
            }
            if (d.v[2] > 0) match->endMm = d.v[2] * 1e-3f;
            continue;
        }
        if (match->angle > 0) { err = "network: duplicate bend: '" + d.raw + "'"; return false; }
        match->angle = d.v[0];
        match->ratio = d.v[1];
    }
    // Reserve travel time for hot, convected gas and the wall filter's phase compensation.
    const float minLen = 0.08f * 48000 / fs;
    DrawnPaths paths(drawing);
    const float shapeScale = drawnBendLoss >= 0 ? drawnBendLoss : bendLoss > 0 ? bendLoss : 1;
    for (const auto& item : authored) {
        const Pipe& p = item.pipe;
        PipeShape shape = paths.Next(nodes_[p.a].name, nodes_[p.b].name);
        const bool drawn = shape.length > 0;
        const bool profile = drawn && std::any_of(shape.bores.begin(), shape.bores.end(),
            [&](const auto& b) { return b.diameter != shape.bores.front().diameter; });
        std::vector<Pipe> segments;
        std::vector<float> bendKs;
        if (profile || (drawn && shapeScale > 0 && !shape.bends.empty()))
            ShapeCells(p, item.endMm, shape, shapeScale, minLen, profile, segments, bendKs);
        else {
            const bool cone = item.endMm != p.diam;
            const bool bend = !drawn && bendLoss > 0 && item.angle > 0;
            if ((cone || bend) && p.len < (cone && bend ? 4 : 2) * minLen) {
                err = "network: pipe too short to split at this sample rate: '" + *item.raw + "'"; return false;
            }
            int count = 1;
            if (cone) {
                const float low = std::min(p.diam, item.endMm), high = std::max(p.diam, item.endMm);
                const float logArea = 2 * (std::log(high) - std::log(low));
                const int target = 2 + (int)std::ceil(std::min(bend ? 5.0f : 6.0f, 2 * logArea + 2 * p.len));
                // With at least three cells use half-cells at the ends, retaining the exact boundary bores.
                count = std::min(target, 1 + (int)std::min(7.0f, p.len / (2 * minLen)));
            }
            segments.assign(count, p);
            if (cone) {
                for (int j = 0; j < count; ++j) {
                    Pipe& s = segments[j];
                    s.len = count == 2 ? p.len * 0.5f : p.len / (count - 1);
                    if (count > 2 && (j == 0 || j == count - 1)) s.len *= 0.5f;
                    s.diam = j == count - 1 ? item.endMm : p.diam + (item.endMm - p.diam) * j / (count - 1);
                    s.area = 0.25f * ac::kPi * s.diam * s.diam;
                }
            }
            int bendAfter = -1;
            if (bend) {
                bendAfter = count / 2;
                // Split a middle cell into equal halves to make a same-bore joint.
                segments[bendAfter].len *= 0.5f;
                const Pipe half = segments[bendAfter];
                segments.insert(segments.begin() + bendAfter + 1, half);
                const float shortening = BendShortening(p.len, 0.5f * (p.diam + item.endMm), item.angle, item.ratio);
                bendKs.resize(segments.size() - 1);
                bendKs[bendAfter] = bendLoss * ElbowLoss(item.angle, item.ratio);
                for (Pipe& s : segments) s.bendShortening = s.len / p.len * std::min(0.05f * p.len, bendLoss * shortening);
            }
        }
        if (drawn) drawnPipes_.push_back({p.a, p.b, (int)pipes_.size(), (int)segments.size(), std::move(shape)});
        chains_.push_back({p.a, p.b, (int)pipes_.size(), (int)segments.size()});
        int a = p.a;
        for (size_t j = 0; j < segments.size(); ++j) {
            Pipe& s = segments[j];
            int b = p.b;
            if (j + 1 < segments.size()) {
                b = (int)nodes_.size();
                Node n;
                n.generated = true;
                n.step = true;
                if (j < bendKs.size()) n.bendK = bendKs[j];
                nodes_.push_back(n);
                steps_.push_back(b);
            }
            s.a = a; s.b = b;
            nodes_[a].pipes.push_back((int)pipes_.size());
            nodes_[b].pipes.push_back((int)pipes_.size());
            pipes_.push_back(s);
            pipeChain_.push_back((int)chains_.size() - 1);
            a = b;
        }
    }
    portNode_.assign(cylinders, -1);
    portPipe_.assign(cylinders, -1);
    portVolume_.assign(cylinders, 0);
    for (size_t i = 0; i < nodes_.size(); ++i) {
        Node& n = nodes_[i];
        switch (n.kind) {
        case NodeKind::Port:
            if (n.cyl < 0 || n.cyl >= cylinders) { err = "network: " + n.name + " but the engine has " + std::to_string(cylinders) + " cylinders"; return false; }
            if (n.pipes.size() != 1) { err = "network: " + n.name + " needs exactly one pipe"; return false; }
            portNode_[n.cyl] = (int)i; portPipe_[n.cyl] = n.pipes[0];
            {
                const auto& chain = chains_[pipeChain_[n.pipes[0]]];
                float volume = 0;
                for (int k = chain.first; k < chain.first + chain.count; ++k) volume += pipes_[k].area * pipes_[k].len;
                portVolume_[n.cyl] = volume;
            }
            break;
        case NodeKind::Open:
        case NodeKind::Closed:
            if (n.pipes.size() != 1) { err = "network: end " + n.name + " needs exactly one pipe"; return false; }
            break;
        case NodeKind::Junction:
            if (n.pipes.size() < 2) { err = "network: node " + n.name + " is a loose end (mark it open or closed)"; return false; }
            break;
        case NodeKind::Volume:
            if (n.pipes.empty()) { err = "network: volume " + n.name + " has no pipe"; return false; }
            break;
        }
    }
    // Tangents leave the pipe at either end. For each outlet from a junction, use its straightest
    // approach among the other drawn ends. A right angle or sharper turn has the full sharp-edge loss.
    struct DrawnEnd { int pipe; es::Vec3 tangent; };
    std::vector<std::vector<DrawnEnd>> ends(drawnPipes_.empty() ? 0 : nodes_.size());
    for (const auto& drawn : drawnPipes_) {
        ends[drawn.a].push_back({drawn.first, drawn.shape.tangentA});
        ends[drawn.b].push_back({drawn.first + drawn.count - 1, drawn.shape.tangentB});
    }
    for (Pipe& pipe : pipes_) {
        const Node& a = nodes_[pipe.a];
        const Node& b = nodes_[pipe.b];
        pipe.lossA = {a.kExit, a.kEntry};
        pipe.lossB = {b.kExit, b.kEntry};
    }
    for (size_t i = 0; i < ends.size(); ++i) {
        Node& node = nodes_[i];
        const auto& at = ends[i];
        if (node.kind == NodeKind::Open && !at.empty()) {
            node.hasAxis = true;
            node.ax = (float)at.front().tangent.x;
            node.ay = (float)at.front().tangent.y;
            node.az = (float)at.front().tangent.z;
        }
        if (node.kind != NodeKind::Junction || node.explicitLoss || at.size() < 3) continue;
        for (const auto& end : at) {
            double best = 0;
            for (const auto& other : at)
                if (&other != &end) best = std::max(best, -end.tangent.Dot(other.tangent));
            Pipe& pipe = pipes_[end.pipe];
            (pipe.a == (int)i ? pipe.lossA : pipe.lossB).entry =
                node.kEntry * (float)(std::acos(std::min(best, 1.0)) / (kDrawingPi / 2));
        }
    }
    // Pipes named by their two nodes: exactly one pipe between them.
    for (const Pending& d : later) {
        if (d.key == "bend" || d.key == "pipespec") continue;
        if (d.key == "axis") {
            int node = -1;
            for (size_t i = 0; i < nodes_.size(); ++i) if (nodes_[i].name == LowerCase(d.a)) node = (int)i;
            if (node < 0 || nodes_[node].kind != NodeKind::Open) { err = "network: axis: " + LowerCase(d.a) + " is not an open end: '" + d.raw + "'"; return false; }
            float l = std::sqrt(d.v[0] * d.v[0] + d.v[1] * d.v[1] + d.v[2] * d.v[2]);
            if (!(l > 1e-6f)) { err = "network: axis: zero direction: '" + d.raw + "'"; return false; }
            Node& n = nodes_[node];
            n.hasAxis = true; n.ax = d.v[0] / l; n.ay = d.v[1] / l; n.az = d.v[2] / l;
            continue;
        }
        int found = -1, count = 0;
        const std::string na = LowerCase(d.a), nb = LowerCase(d.b);
        for (size_t k = 0; k < chains_.size(); ++k) {
            const std::string& pa = nodes_[chains_[k].a].name, &pb = nodes_[chains_[k].b].name;
            if ((pa == na && pb == nb) || (pa == nb && pb == na)) { found = (int)k; ++count; }
        }
        if (count != 1) {
            err = "network: " + d.key + ": " + (count ? "more than one pipe" : "no pipe") + " between " + na + " and " + nb + ": '" + d.raw + "'";
            return false;
        }
        const auto& chain = chains_[found];
        float totalLen = 0;
        for (int k = chain.first; k < chain.first + chain.count; ++k) totalLen += pipes_[k].len;
        for (int k = chain.first; k < chain.first + chain.count; ++k) {
            Pipe& p = pipes_[k];
            if (d.key == "absorb") {
                p.absorb = d.v[0] > 0;
                p.absorbShare = p.len / totalLen;
                p.absorbDb = d.v[0] * p.absorbShare;
            } else p.steepen = true;
        }
    }
    for (int node : plates_)
        if (nodes_[node].kind != NodeKind::Junction) { err = "network: plate " + nodes_[node].name + " must be a junction of pipes"; return false; }
    // A step is a plain change of section: two pipes, the gas running straight through. It cannot be a plate, the
    // throttle, the compressor, the turbine or the blower: those are nodes of another kind altogether.
    for (int node : steps_) {
        const Node& n = nodes_[node];
        if (n.kind != NodeKind::Junction || n.pipes.size() != 2) {
            err = "network: step " + n.name + " must be a junction of exactly two pipes"; return false;
        }
        if (std::find(plates_.begin(), plates_.end(), node) != plates_.end()) {
            err = "network: step " + n.name + " is a plate too"; return false;
        }
        if (node == throttle_ || IsTurbine(node) || std::find(compressors_.begin(), compressors_.end(), node) != compressors_.end() || node == blower_) {
            err = "network: step " + n.name + " is the throttle, the compressor, the turbine or the blower too"; return false;
        }
        if (n.explicitLoss) { err = "network: loss on step " + n.name + " conflicts with its change-of-section loss"; return false; }
        nodes_[node].step = true;
    }
    if (blower_ >= 0) {
        if (namedCompressor) { err = "network: blower and compressor in one network (twincharging is not modelled)"; return false; }
        if (nodes_[blower_].kind != NodeKind::Junction) { err = "network: blower " + nodes_[blower_].name + " must be a junction of pipes"; return false; }
        if (std::find(plates_.begin(), plates_.end(), blower_) != plates_.end() || blower_ == throttle_) {
            err = "network: blower " + nodes_[blower_].name + " is a plate or the throttle too"; return false;
        }
        compressor_ = blower_;
        compressors_ = {blower_};
    }
    std::vector<int> named{throttle_, bang_};
    named.insert(named.end(), turbines_.begin(), turbines_.end());
    named.insert(named.end(), compressors_.begin(), compressors_.end());
    for (int node : named)
        if (node >= 0 && nodes_[node].kind != NodeKind::Junction && nodes_[node].kind != NodeKind::Volume) {
            err = "network: throttle, compressor, turbine and bang (" + nodes_[node].name + ") must be a junction or a volume"; return false;
        }
    for (int c = 0; c < cylinders; ++c)
        if (portNode_[c] < 0) { err = "network: port" + std::to_string(c + 1) + " missing"; return false; }

    // Distance from the nearest port (breadth-first over pipe lengths, Dijkstra-light: few nodes), and each
    // pipe turned so that end a is the nearer one.
    std::vector<float> dist(nodes_.size(), 1e9f);
    std::deque<int> todo;
    for (int n : portNode_) { dist[n] = 0; todo.push_back(n); }
    while (!todo.empty()) {
        int n = todo.front(); todo.pop_front();
        for (int k : nodes_[n].pipes) {
            Pipe& p = pipes_[k];
            int o = p.a == n ? p.b : p.a;
            if (dist[n] + p.len < dist[o]) { dist[o] = dist[n] + p.len; todo.push_back(o); }
        }
    }
    for (Pipe& p : pipes_) {
        if (dist[p.b] < dist[p.a]) {
            std::swap(p.a, p.b);
            std::swap(p.lossA, p.lossB);
        }
        p.x0 = dist[p.a];
        if (p.x0 > 1e8f) { err = "network: a pipe is not connected to any port"; return false; }
    }
    return true;
}

void Network::Build(float fs, float cMin, float wallLoss)
{
    fs_ = fs;
    glide = 1.0f - std::exp(-1.0f / (0.005f * fs_));   // ~5 ms
    glide2 = 1.0f - std::exp(-1.0f / (0.0013f * fs_));  // the gas: two poles of ~1.3 ms, a control block each
    for (Pipe& p : pipes_) {
        // An upstream wave at the Mach cap takes L / (c (1 - kMachCap)): twice L / c at 0.5. Plus the interpolation's
        // margin (VarDelay adds its own guard samples).
        int maxD = (int)std::ceil(p.len / (cMin * (1.0f - kMachCap)) * fs) + 8;
        // Set() only moves the target (base); Arrive() glides the read point there, so a retune between
        // render blocks doesn't jump the delay (zipper noise at the block rate).
        p.fwd.Init(maxD, p.len / 340.0f * fs, true, true);
        p.bwd.Init(maxD, p.len / 340.0f * fs, true, true);
        p.lf.Set(p.len, 0.5f * p.diam, wallLoss, fs);
        p.lb.Set(p.len, 0.5f * p.diam, wallLoss, fs);
        p.inA = p.inB = p.outA = p.outB = 0;
        p.qMean.Set(3, fs); p.meanA.Set(3, fs); p.meanB.Set(3, fs);
        p.qMean.y = p.meanA.y = p.meanB.y = 0;
        p.dc.Set(3, fs); p.dc.y = 0;
        p.mach = p.machRaw = p.machSigned = 0;
        p.gF = p.fwd.d; p.gB = p.bwd.d;
        p.nl.Set(fs);
        p.lastAf = p.lastBb = 0;
        if (p.absorb) {
            p.abF.Set(p.absorbDb, fs); p.abB.Set(p.absorbDb, fs); p.abF.lp.y = p.abB.lp.y = 0;
            if (p.absorbShare < 1) p.abF.lo = p.abB.lo = std::pow(0.95f, p.absorbShare);
        }
    }
    walls_.assign((pipes_.size() + 1) / 2, Walls{});
    for (size_t i = 0; i < pipes_.size(); ++i)
        for (int j = 0; j < 4; ++j) {
            Walls& w = walls_[i / 2];
            const size_t lane = 2 * (i % 2);
            const ac::Shelf1 &f = pipes_[i].lf.s[j], &b = pipes_[i].lb.s[j];
            w.b0[j][lane] = f.b0; w.b1[j][lane] = f.b1; w.a1[j][lane] = f.a1;
            w.b0[j][lane + 1] = b.b0; w.b1[j][lane + 1] = b.b1; w.a1[j][lane + 1] = b.a1;
        }
    Layout();
    stepRuns_.clear();
    int steps = 0;
    for (int i = 0; i < (int)nodes_.size(); ++i) {
        const Node& n = nodes_[i];
        if (!n.step) continue;
        if (steps % 4 == 0) stepRuns_.emplace_back();
        StepRun& r = stepRuns_.back();
        const int lane = steps++ % 4;
        const Pipe &p1 = pipes_[n.pipes[0]], &p2 = pipes_[n.pipes[1]];
        r.count = lane + 1;
        r.node[lane] = i; r.pipe1[lane] = n.pipes[0]; r.pipe2[lane] = n.pipes[1];
        r.per1[lane] = 1 / p1.area; r.per2[lane] = 1 / p2.area;
        r.on[lane] = StepK(p1.area, p2.area, 1, n.bendK); r.back[lane] = StepK(p2.area, p1.area, 1, n.bendK);
    }
    for (Node& n : nodes_) {
        n.p = 0; n.q = 0; n.qBal = 0; n.srcMean.Set(3, fs); n.srcMean.y = 0;
        n.meanBehind.Set(3, fs); n.meanAhead.Set(3, fs); n.meanBehind.y = n.meanAhead.y = 0; n.plateQ = n.plateAcFlow = n.plateMassFs = 0;
    }
    tuned_ = false;
}

bool Network::SetupPlates(bool throttleIsPlate, std::string& err)
{
    for (Node& n : nodes_) { n.plate = false; n.behind.clear(); n.ahead.clear(); n.openShare = 1; }
    if (throttle_ >= 0 && !plates_.empty() &&
        std::none_of(nodes_[throttle_].pipes.begin(), nodes_[throttle_].pipes.end(), [&](int k) { return pipes_[k].side == 0; })) {
        err = "network: distinct throttle and plate nodes require separate pressure zones; use one common throttle or runner plates";
        return false;
    }
    std::vector<int> all = plates_;
    if (throttleIsPlate && throttle_ >= 0 && nodes_[throttle_].kind == NodeKind::Junction &&
        std::find(all.begin(), all.end(), throttle_) == all.end())
        all.push_back(throttle_);
    float areaSum = 0;
    for (int i : all) {
        Node& n = nodes_[i];
        for (int k : n.pipes) (pipes_[k].side == 0 ? n.behind : n.ahead).push_back(k);
        if (n.behind.empty() || n.ahead.empty()) {
            // A throttle node marked on a graph without a clean split keeps its old behaviour; an explicit plate is refused.
            if (i == throttle_ && std::find(plates_.begin(), plates_.end(), i) == plates_.end()) {
                n.behind.clear(); n.ahead.clear(); continue;
            }
            err = "network: plate " + n.name + " has no pipe " + (n.behind.empty() ? "behind it (towards the ports)" : "ahead of it");
            return false;
        }
        n.plate = true;
        float a = n.plateBoreArea;
        if (a == 0)
            for (int k : n.behind) a += pipes_[k].area;
        n.openShare = a;
        if (i != throttle_) areaSum += a;
    }
    for (int i : all) {   // individual throttle bodies share the open area by bore area; a common plate takes all of it
        Node& n = nodes_[i];
        if (n.plate) n.openShare = i == throttle_ || areaSum <= 0 ? 1.0f : n.openShare / areaSum;
    }
    if (blower_ >= 0) {   // delivery (side 0 or 1) behind, inlet (side 2: up to the open ends) ahead
        Node& n = nodes_[blower_];
        for (int k : n.pipes) (pipes_[k].side == 2 ? n.ahead : n.behind).push_back(k);
        if (n.behind.empty() || n.ahead.empty()) {
            err = "network: blower " + n.name + " has no pipe " + (n.behind.empty() ? "on its delivery (towards the ports)" : "on its inlet (towards an open end)");
            return false;
        }
        n.plate = true;
        n.openShare = 1;
    }
    Layout();
    return true;
}

void Network::Flood(std::deque<int> todo, std::vector<bool>& seen, int s, std::vector<int> stops)
{
    while (!todo.empty()) {
        int n = todo.front(); todo.pop_front();
        for (int k : nodes_[n].pipes) {
            Pipe& p = pipes_[k];
            if (p.side >= 0) continue;
            p.side = s;
            int o = p.a == n ? p.b : p.a;
            if (std::find(stops.begin(), stops.end(), o) == stops.end() && !seen[o]) { seen[o] = true; todo.push_back(o); }
        }
    }
}

void Network::SplitIntake()
{
    for (Pipe& p : pipes_) p.side = -1;
    std::vector<bool> seen(nodes_.size(), false);
    // Plates stop the floods like the throttle node: marking them seen keeps the flood from going on through them.
    if (throttle_ >= 0 || !plates_.empty()) {
        std::deque<int> todo(portNode_.begin(), portNode_.end());
        for (int n : portNode_) seen[n] = true;
        std::vector<bool> stop(nodes_.size(), false);
        for (int pl : plates_) stop[pl] = true;
        // Flood with the plates as stops: a plate node is reached (its pipe marked) but not gone through.
        while (!todo.empty()) {
            int n = todo.front(); todo.pop_front();
            for (int k : nodes_[n].pipes) {
                Pipe& p = pipes_[k];
                if (p.side >= 0) continue;
                p.side = 0;
                int o = p.a == n ? p.b : p.a;
                if (o != throttle_ && !stop[o] && !seen[o]) { seen[o] = true; todo.push_back(o); }
            }
        }
        for (int pl : plates_) seen[pl] = true;
    } else {
        for (int k : portPipe_) {
            const auto& chain = chains_[pipeChain_[k]];
            for (int j = chain.first; j < chain.first + chain.count; ++j) pipes_[j].side = 0;
        }
    }
    std::deque<int> open;
    for (int i = 0; i < (int)nodes_.size(); ++i)
        if (nodes_[i].kind == NodeKind::Open && !seen[i]) { seen[i] = true; open.push_back(i); }
    std::vector<int> stops = compressors_;
    stops.push_back(throttle_);
    Flood(open, seen, 2, stops);
    for (Pipe& p : pipes_)
        if (p.side < 0) p.side = compressor_ >= 0 ? 1 : 2;
}

void Network::SplitExhaust()
{
    for (Pipe& p : pipes_) p.side = -1;
    std::vector<bool> seen(nodes_.size(), false);
    std::deque<int> todo(portNode_.begin(), portNode_.end());
    for (int n : portNode_) seen[n] = true;
    Flood(todo, seen, 0, turbines_);
    for (Pipe& p : pipes_)
        if (p.side < 0) p.side = 2;
}

float Network::NodeDC(int node, int s) const
{
    float sum = 0;
    int n = 0;
    for (int k : nodes_[node].pipes)
        if (pipes_[k].side == s) { sum += pipes_[k].dc.y; ++n; }
    return n ? sum / n : 0.0f;
}

float Network::NodeDCBeyond(int node, int s) const
{
    float sum = 0;
    int n = 0;
    for (int k : nodes_[node].pipes) {
        if (pipes_[k].side != s) continue;
        const auto& chain = chains_[pipeChain_[k]];
        const bool forward = node == chain.a;
        const int o = forward ? chain.b : chain.a;
        const int terminal = forward ? chain.first + chain.count - 1 : chain.first;
        for (int j : nodes_[o].pipes)
            if (j != terminal) { sum += pipes_[j].dc.y; ++n; }
        if (nodes_[o].pipes.size() == 1) ++n;   // an open or closed end: 0
    }
    return n ? sum / n : 0.0f;
}

void Network::SetGas(float tPort, float tFar, float coolLen, const float pMean[3], float gamma)
{
    for (Pipe& p : pipes_) {
        float xm = p.x0 + 0.5f * p.len;
        float T = tFar + (tPort - tFar) * std::exp(-xm / std::max(coolLen, 0.1f));
        p.cT = std::sqrt(gamma * kR * T);
        p.baseT = pMean[p.side];
        // Its mean gas can't be thinner than sonic at the mass flux it carries, G = rho u = qMean / c: M = G / (rho c)
        // <= 1 needs pm >= G c / gamma. There the pipe is choked: what the waves' mean loses past that (the end losses
        // are incompressible, K 1/2 rho u^2, and grow without bound as rho falls) is not a lower pressure. Without
        // it a restrictor throat at full load ran away to the 0.3 x base guard (C3: M 2.2 on 0.33 kg/m^3).
        const float pSonic = std::fabs(p.qMean.y) / p.cT * p.cT / gamma;
        p.pmT = std::max(std::max(p.baseT + p.dc.y, pSonic), 0.3f * p.baseT);
        p.gamma = gamma;
        p.cross = (3.0f - gamma) / (gamma + 1.0f);
        if (!tuned_) { p.c = p.cG = p.cT; p.base = p.baseG = p.baseT; p.pm = p.pmG = p.pmT; p.rho = p.pmT / (kR * T); }   // the first: at once
        // The waves travel at c + u along a -> b and c - u back (u from the pipe's own mean flow, held within the Mach
        // cap); the loss filters' own delay is part of the pipe.
        const float u = convection_ * p.cT * std::min(std::max(p.machSigned, -kMachCap), kMachCap);
        const float acousticLen = p.len - p.bendShortening;
        p.fwd.Set(acousticLen / (p.cT + u) * fs_ - p.lf.delay);
        p.bwd.Set(acousticLen / (p.cT - u) * fs_ - p.lb.delay);
        if (!tuned_) { p.fwd.d = p.fwd.base; p.bwd.d = p.bwd.base; p.gF = p.fwd.base; p.gB = p.bwd.base; }
        // Finite amplitude: (gamma + 1) / 2 / (gamma p0) per pascal of the wave (NlPair).
        p.nlK = p.steepen ? nlScale_ * 0.5f * (gamma + 1.0f) / (gamma * p.pmT) : 0.0f;
    }
    tuned_ = true;

}

void Network::Arrive()
{
    static_assert(offsetof(Pipe, rho) == offsetof(Pipe, c) + 12 && offsetof(Pipe, spareG) == offsetof(Pipe, cG) + 12 &&
                  offsetof(Pipe, spareT) == offsetof(Pipe, cT) + 12, "Arrive moves these four at a time");
    const __m128 share = _mm_set1_ps(glide2);
    for (Pipe& p : pipes_) {
        // The base glides first (gas temperature, mean flow); a steepened pipe then moves its read point around that
        // glided base by the waves (last sample's, their slow mean taken out), at most 0.9 samples a sample.
        p.gF += std::clamp((p.fwd.base - p.gF) * glide, -0.9f, 0.9f);
        p.gB += std::clamp((p.bwd.base - p.gB) * glide, -0.9f, 0.9f);
        // The gas follows the same way (see Pipe::cT): never in steps.
        __m128 first = _mm_loadu_ps(&p.cG), now = _mm_loadu_ps(&p.c);   // c, base, pm (and rho, worked out below)
        first = _mm_add_ps(first, _mm_mul_ps(_mm_sub_ps(_mm_loadu_ps(&p.cT), first), share));
        now = _mm_add_ps(now, _mm_mul_ps(_mm_sub_ps(first, now), share));
        _mm_storeu_ps(&p.cG, first); _mm_storeu_ps(&p.c, now);
        // SetGas's sonic floor, held every sample: the glided pm may not lag under it (M = |qMean| / (gamma pm) <= 1).
        p.pm = std::max(p.pm, std::fabs(p.qMean.y) / p.gamma);
        p.rho = p.gamma * p.pm / (p.c * p.c);
        if (p.steepen) {
            const float maf = p.nl.mf.Run(p.lastAf), mbb = p.nl.mb.Run(p.lastBb);
            const float xf = (p.lastAf - maf) - p.cross * (p.outB - mbb);
            const float xb = (p.lastBb - mbb) - p.cross * (p.outA - maf);
            const float tf = p.gF * (1.0f - p.nlK * std::min(std::max(xf, -3e4f), 3e4f));
            const float tb = p.gB * (1.0f - p.nlK * std::min(std::max(xb, -3e4f), 3e4f));
            p.fwd.d = p.fwd.Clamp(std::min(std::max(tf, p.fwd.d - 0.9f), p.fwd.d + 0.9f));
            p.bwd.d = p.bwd.Clamp(std::min(std::max(tb, p.bwd.d - 0.9f), p.bwd.d + 0.9f));
        } else {
            p.fwd.d = p.gF;
            p.bwd.d = p.gB;
        }
    }
    // What comes out of the lines, less what the walls take of it.
    for (size_t i = 0; i < walls_.size(); ++i) {
        Walls& w = walls_[i];
        Pipe& p = pipes_[2 * i];
        Pipe* q = 2 * i + 1 < pipes_.size() ? &pipes_[2 * i + 1] : nullptr;
        const Pipe& r = q ? *q : p;
        __m128 x = ac::VarDelay::Tap4(p.fwd, p.bwd, r.fwd, r.bwd, _mm_setr_ps(p.fwd.d, p.bwd.d, r.fwd.d, r.bwd.d));
        float to[4];
        _mm_storeu_ps(to, x);
        p.lastAf = to[0]; p.lastBb = to[1];
        if (q) { q->lastAf = to[2]; q->lastBb = to[3]; }
        for (int j = 0; j < 4; ++j) {
            const __m128 y = _mm_add_ps(_mm_mul_ps(_mm_loadu_ps(w.b0[j]), x), _mm_loadu_ps(w.z[j]));
            _mm_storeu_ps(w.z[j], _mm_sub_ps(_mm_mul_ps(_mm_loadu_ps(w.b1[j]), x), _mm_mul_ps(_mm_loadu_ps(w.a1[j]), y)));
            x = y;
        }
        _mm_storeu_ps(to, x);
        p.inB = to[0]; p.inA = to[1];
        if (q) { q->inB = to[2]; q->inA = to[3]; }
    }
    for (Pipe& p : pipes_)
        if (p.absorb) { p.inB = p.abF.Run(p.inB); p.inA = p.abB.Run(p.inA); }
}

float Network::PortIncoming(int cyl) const
{
    return In(pipes_[portPipe_[cyl]], portNode_[cyl]);
}

void Network::SetPortOut(int cyl, float wave)
{
    Out(pipes_[portPipe_[cyl]], portNode_[cyl], wave);
}

float Network::NodeAdmittance(int node) const
{
    const std::vector<int>& ks = nodes_[node].pipes;
    float sy = 0;
    for (int k : ks) sy += pipes_[k].Y(pipes_[ks[0]].pm);
    return sy;
}

void Network::Layout()
{
    struct Side { int node; const std::vector<int>* pipes; bool ahead; };
    std::vector<Side> all;
    for (int i = 0; i < (int)nodes_.size(); ++i) {
        const Node& n = nodes_[i];
        if ((n.kind != NodeKind::Junction && n.kind != NodeKind::Volume) || n.step) continue;
        if (n.plate) { all.push_back({i, &n.behind, false}); all.push_back({i, &n.ahead, true}); }
        else all.push_back({i, &n.pipes, false});
    }
    // Those with as many pipes go together.
    std::stable_sort(all.begin(), all.end(), [](const Side& a, const Side& b) { return a.pipes->size() > b.pipes->size(); });
    sides_.assign((all.size() + 3) / 4, Sides{});
    places_.assign(nodes_.size(), NodePlaces{});
    for (size_t i = 0; i < all.size(); ++i) {
        Sides& s = sides_[i / 4];
        const int lane = i % 4, node = all[i].node;
        const std::vector<int>& pipes = *all[i].pipes;
        if (lane == 0) { s.ends.resize(pipes.size()); s.now.resize(pipes.size()); }
        s.node[lane] = node;
        (all[i].ahead ? places_[node].ahead : places_[node].all) = {(int)i / 4, lane};
        for (size_t k = 0; k < pipes.size(); ++k) {
            const Pipe& p = pipes_[pipes[k]];
            const auto& loss = p.LossAt(node);
            EndLane& e = s.ends[k];
            e.pipe[lane] = pipes[k]; e.atB[lane] = p.a != node; e.real[lane] = true;
            e.area[lane] = p.area; e.diam[lane] = p.diam;
            e.exit[lane] = loss.exit; e.out[lane] = std::max(loss.exit - 1.0f, 0.0f); e.back[lane] = 1.0f + loss.entry;
        }
    }
}

void Network::Gather(Sides& s) const
{
    float ref[4];
    for (int i = 0; i < 4; ++i) ref[i] = s.node[i] < 0 ? 1.0f : pipes_[nodes_[s.node[i]].pipes[0]].pm;
    const __m128 perRef = _mm_div_ps(_mm_set1_ps(1), _mm_setr_ps(ref[0], ref[1], ref[2], ref[3])), half = _mm_set1_ps(0.5f);
    __m128 sy = _mm_setzero_ps(), syi = sy;
    for (size_t k = 0; k < s.ends.size(); ++k) {
        const EndLane& e = s.ends[k];
        EndNow& now = s.now[k];
        const Pipe &p0 = pipes_[e.pipe[0]], &p1 = pipes_[e.pipe[1]], &p2 = pipes_[e.pipe[2]], &p3 = pipes_[e.pipe[3]];
        __m128 c = _mm_loadu_ps(&p0.c), base = _mm_loadu_ps(&p1.c), pm = _mm_loadu_ps(&p2.c), rho = _mm_loadu_ps(&p3.c);
        _MM_TRANSPOSE4_PS(c, base, pm, rho);
        now.in = _mm_setr_ps(e.atB[0] ? p0.inB : p0.inA, e.atB[1] ? p1.inB : p1.inA, e.atB[2] ? p2.inB : p2.inA, e.atB[3] ? p3.inB : p3.inA);
        now.z = _mm_mul_ps(rho, c); now.half = _mm_mul_ps(half, rho);
        now.w = _mm_mul_ps(_mm_mul_ps(_mm_loadu_ps(e.area), pm), perRef);
        now.lossOut = _mm_mul_ps(now.half, _mm_loadu_ps(e.out)); now.lossIn = _mm_mul_ps(now.half, _mm_loadu_ps(e.back));
        const __m128 y = _mm_div_ps(now.w, now.z);   // Pipe::Y(pRef)
        sy = _mm_add_ps(sy, y); syi = _mm_add_ps(syi, _mm_mul_ps(y, now.in));
    }
    _mm_storeu_ps(s.sy, sy); _mm_storeu_ps(s.syi, syi);
}

void Network::Solve(Sides& s)
{
    const __m128 zero = _mm_setzero_ps(), dry = _mm_loadu_ps(s.dry);
    __m128 sumW = zero, sumU = zero, sumD = zero;
    for (size_t k = 0; k < s.ends.size(); ++k) {
        const EndLane& e = s.ends[k];
        const EndNow& now = s.now[k];
        const __m128 perZ = _mm_div_ps(_mm_set1_ps(1), now.z);
        const __m128 u = _mm_mul_ps(_mm_max_ps(_mm_sub_ps(_mm_add_ps(now.in, now.in), dry), zero), perZ);
        const __m128 dp = _mm_mul_ps(_mm_mul_ps(now.half, _mm_loadu_ps(e.exit)), _mm_mul_ps(u, u));
        const __m128 w = _mm_mul_ps(_mm_mul_ps(_mm_mul_ps(dp, dp), _mm_loadu_ps(e.area)), perZ);
        sumW = _mm_add_ps(sumW, w);
        sumU = _mm_add_ps(sumU, _mm_mul_ps(w, u));
        sumD = _mm_add_ps(sumD, _mm_mul_ps(w, _mm_loadu_ps(e.diam)));
    }

    const __m128 q = _mm_loadu_ps(s.q), alpha = _mm_loadu_ps(s.alpha), before = _mm_loadu_ps(s.before);
    const __m128 most = _mm_set1_ps(std::numeric_limits<float>::max());
    __m128 p = _mm_loadu_ps(s.p), hi = _mm_set1_ps(std::numeric_limits<float>::infinity()), lo = _mm_sub_ps(zero, hi);   // h(lo) < 0 < h(hi)
    __m128 done = _mm_cmplt_ps(_mm_setr_ps((float)s.node[0], (float)s.node[1], (float)s.node[2], (float)s.node[3]), zero);   // the spares
    for (int it = 0; it < 6; ++it) {
        __m128 h = _mm_sub_ps(_mm_mul_ps(alpha, _mm_sub_ps(p, before)), q), dh = alpha;
        for (const EndNow& now : s.now) {
            __m128 fall;
            const __m128 u = EndFlow(now.in, now.z, now.lossOut, now.lossIn, p, fall);
            h = _mm_sub_ps(h, _mm_mul_ps(now.w, u));
            dh = _mm_add_ps(dh, _mm_mul_ps(now.w, fall));
        }
        done = _mm_or_ps(done, _mm_cmpeq_ps(h, zero));
        const __m128 under = _mm_cmplt_ps(h, zero);
        lo = Pick(under, p, lo); hi = Pick(under, hi, p);
        __m128 next = _mm_sub_ps(p, _mm_div_ps(h, dh));
        // Newton left the bracket (then both its ends are known: it heads away from the one it has).
        const __m128 both = _mm_add_ps(lo, hi), inside = _mm_and_ps(_mm_cmpge_ps(next, lo), _mm_cmple_ps(next, hi));
        next = Pick(_mm_andnot_ps(inside, _mm_cmple_ps(Abs(both), most)), _mm_mul_ps(_mm_set1_ps(0.5f), both), next);
        const __m128 near = _mm_cmplt_ps(Abs(_mm_sub_ps(next, p)), _mm_add_ps(_mm_set1_ps(1e-3f), _mm_mul_ps(_mm_set1_ps(1e-6f), Abs(p))));
        p = Pick(done, p, next);
        done = _mm_or_ps(done, near);
        if (_mm_movemask_ps(done) == 15) break;
    }
    _mm_storeu_ps(s.p, p);

    for (size_t k = 0; k < s.ends.size(); ++k) {
        const EndLane& e = s.ends[k];
        const EndNow& now = s.now[k];
        __m128 fall;
        float to[4];
        _mm_storeu_ps(to, _mm_sub_ps(now.in, _mm_mul_ps(now.z, EndFlow(now.in, now.z, now.lossOut, now.lossIn, p, fall))));
        for (int i = 0; i < 4; ++i)
            if (e.real[i]) { Pipe& pipe = pipes_[e.pipe[i]]; (e.atB[i] ? pipe.outB : pipe.outA) = to[i]; }
    }
    float w[4], wu[4], wd[4];
    _mm_storeu_ps(w, sumW); _mm_storeu_ps(wu, sumU); _mm_storeu_ps(wd, sumD);
    for (int i = 0; i < 4; ++i) {
        if (s.node[i] < 0) continue;
        Node& n = nodes_[s.node[i]];
        n.dumpW += w[i]; n.dumpU += wu[i]; n.dumpD += wd[i];
        if (n.kind == NodeKind::Volume) n.p = s.p[i];
    }
}

void Network::BalanceMeans(float dtb, float tau)
{
    const float g = std::min(dtb / tau, 1.0f);
    for (int i = 0; i < (int)nodes_.size(); ++i) {
        Node& n = nodes_[i];
        if (n.kind != NodeKind::Junction && n.kind != NodeKind::Volume) continue;
        const Pipe& p0 = pipes_[n.pipes[0]];
        float m = 0, sw = 0, sm = 0;
        for (int k : n.pipes) {
            const Pipe& p = pipes_[k];
            // qMean is rho c u along a -> b: the mass flow into the node is A / c of it at end b, minus at end a.
            float mk = p.area / p.c;
            m += (p.b == i ? mk : -mk) * p.qMean.y;
            sw += p.Y(p0.pm); sm += mk;
        }
        // The sources' own mean volume comes with the gas of the reference pipe; what is left over is the gas
        // that changed density on the way through (cooled).
        float err = m + p0.rho * n.srcMean.y;
        n.qBal += g * err * sw / sm;
    }
}

void Network::Scatter()
{
    const float dt = 1.0f / fs_;
    for (Sides& s : sides_) Gather(s);
    for (int i = 0; i < (int)nodes_.size(); ++i) {
        Node& n = nodes_[i];
        switch (n.kind) {
        case NodeKind::Port:
            break;   // set by the cylinder
        case NodeKind::Closed: {
            Pipe& p = pipes_[n.pipes[0]];
            Out(p, i, In(p, i));
            break;
        }
        case NodeKind::Open: {
            Pipe& p = pipes_[n.pipes[0]];
            float in = In(p, i);
            n.rad.Set(0.5f * p.diam, p.c, fs_);   // with the glided gas, every sample: retuned per block it clicked
            OutLossy(p, i, n.rad.Run(in));
            // What leaves the end is what the pipe carries: q from the wave actually sent back (the mean flow's
            // loss included), not from the lossless reflection.
            n.q = p.Y() * (in - (p.a == i ? p.outA : p.outB));
            break;
        }
        case NodeKind::Junction: {
            n.dumpW = n.dumpU = n.dumpD = 0;
            if (n.plate) { ScatterPlate(n, i); break; }
            if (n.step) break;   // ScatterSteps
            // Pressure continuity: with no loss p = 2 sum(Y in) / sum(Y) and each pipe gets p - in; with the ends'
            // losses, the p at which the flows still balance (SolveNode). Flows in volume at the first pipe's mean
            // pressure (Pipe::Y(pRef)).
            Sides& s = sides_[places_[i].all.at];
            const int k = places_[i].all.lane;
            s.q[k] = n.qSrc + n.qBal;
            s.dry[k] = 2.0f * s.syi[k] / s.sy[k];
            s.p[k] = (2.0f * s.syi[k] + s.q[k]) / s.sy[k];   // a source q adds p = q / sum(Y)
            n.srcMean.Run(n.qSrc);
            break;
        }
        case NodeKind::Volume: {
            n.dumpW = n.dumpU = n.dumpD = 0;
            // dp/dt = rho c^2 / V * sum(q), q_k = Y_k (2 in_k - p) into the volume; backward Euler (stable for any
            // volume), with the gas of the first pipe.
            const Pipe& p0 = pipes_[n.pipes[0]];
            float K = p0.rho * p0.c * p0.c / (n.litres * 1e-3f) * dt;
            Sides& s = sides_[places_[i].all.at];
            const int k = places_[i].all.lane;
            s.q[k] = n.qSrc + n.qBal;
            s.dry[k] = (n.p + K * 2.0f * s.syi[k]) / (1.0f + K * s.sy[k]);
            s.p[k] = (n.p + K * (2.0f * s.syi[k] + s.q[k])) / (1.0f + K * s.sy[k]);
            s.alpha[k] = 1.0f / K; s.before[k] = n.p;
            n.srcMean.Run(n.qSrc);
            break;
        }
        }
    }
    for (Sides& s : sides_) Solve(s);
    ScatterSteps();
    for (Pipe& p : pipes_) {
        p.fwd.Push(p.outA);
        p.bwd.Push(p.outB);
        p.machSigned = p.qMean.Run(p.outA - p.inA) / (p.rho * p.c * p.c);
        p.machRaw = std::fabs(p.machSigned);
        p.mach = std::min(p.machRaw, 0.5f);   // the open end's mean-flow loss (OutLossy); SetGas takes the signed one
        p.dc.Run(p.outA + p.outB);
    }
}

// A throttle plate between the pipes behind it (L) and ahead (R): a passive series two-port. Each side is its
// Thevenin equivalent: open-circuit pressure 2 sum(Y in) / sum(Y), impedance 1 / sum(Y) (admittances in volume flow at
// the first pipe's mean pressure, as a junction's). The flow through the plate is
//   q' = (DL - DR) / (ZL + ZR) + (xL - xR) / (ZL + ZR + Ra),   D the sides' slow means, x what rides on them:
// the plate's resistance Ra acts on the fluctuation only (its mean drop is the manifold's, already in the sides' base
// pressures). Ra = 0 is the junction (pressure continuity). The node's own sources (throttle jet noise, the mean
// balance) come in behind the plate, where the jet issues; the ends' flow losses are solved per side.
void Network::ScatterPlate(Node& n, int i)
{
    Sides &l = sides_[places_[i].all.at], &r = sides_[places_[i].ahead.at];
    const int kl = places_[i].all.lane, kr = places_[i].ahead.lane;
    const float zL = 1.0f / l.sy[kl], zR = 1.0f / r.sy[kr];
    const float ocL = 2.0f * l.syi[kl] * zL, ocR = 2.0f * r.syi[kr] * zR;
    const float dL = n.meanBehind.Run(ocL), dR = n.meanAhead.Run(ocR);
    const float ra = std::min(std::max(n.plateRa, 0.0f), 50.0f * (zL + zR));
    // Pressure drives both resistance and the air mass in the aperture. Backward Euler
    // integrates M*dq/dt on the acoustic component only; the manifold carries the mean.
    const float drive = (ocL - dL) - (ocR - dR);
    n.plateAcFlow = (drive + n.plateMassFs * n.plateAcFlow) / (zL + zR + ra + n.plateMassFs);
    const float qp = (dL - dR) / (zL + zR) + n.plateAcFlow;
    n.plateQ = qp;
    const float q = n.qSrc + n.qBal, qa = n.qSrcAhead;
    l.q[kl] = q - qp; l.p[kl] = ocL + zL * (q - qp); l.dry[kl] = ocL - zL * qp;
    r.q[kr] = qp + qa; r.p[kr] = ocR + zR * (qp + qa); r.dry[kr] = ocR + zR * qp;
    n.srcMean.Run(n.qSrc);
}

// A step between two pipes of different bore: a plain change of section (a head/manifold joint), the gas flows
// straight through it, so it costs none of the dynamic head a junction costs. Each side is its Thevenin
// equivalent: the open-circuit pressure 2 in (the incident wave doubled at a rigid end) and the impedance
// 1 / Y(pRef). The flow through the joint solves
//   e1 - e2 = q (Z1 + Z2) + k q |q|,
// the way EndFlow solves its own: the Bernoulli change of section plus the loss as k (StepK). The waves leave the
// joint with the same impedance (in - Z f): with the wave-back on the pipe's own rho c / A while the flow solved on
// 1 / Y(pRef) the two sides no longer balance, the two-port pumps, and the network runs away (the intake's head
// joint at a lift, where the manifold's mean pressure runs off the port's).
// Steps touch no pipe end but their own, so they go four at a time.
void Network::ScatterSteps()
{
    for (const StepRun& r : stepRuns_) {
        const Pipe *a[4], *b[4];
        float in1[4], in2[4], qs[4];
        for (int i = 0; i < 4; ++i) {   // a spare lane works out the first one again
            const int from = i < r.count ? i : 0;
            Node& n = nodes_[r.node[from]];
            a[i] = &pipes_[r.pipe1[from]]; b[i] = &pipes_[r.pipe2[from]];
            in1[i] = In(*a[i], r.node[from]); in2[i] = In(*b[i], r.node[from]);
            // The node's own sources (the mean balance, the jet noise) push their volume out into the pipes: half into each.
            qs[i] = n.qSrc + n.qBal;
            if (i < r.count) n.srcMean.Run(n.qSrc);
        }
        __m128 c1 = _mm_loadu_ps(&a[0]->c), base1 = _mm_loadu_ps(&a[1]->c), pm1 = _mm_loadu_ps(&a[2]->c), rho = _mm_loadu_ps(&a[3]->c);
        __m128 c2 = _mm_loadu_ps(&b[0]->c), base2 = _mm_loadu_ps(&b[1]->c), pm2 = _mm_loadu_ps(&b[2]->c), rho2 = _mm_loadu_ps(&b[3]->c);
        _MM_TRANSPOSE4_PS(c1, base1, pm1, rho);
        _MM_TRANSPOSE4_PS(c2, base2, pm2, rho2);
        float out1[4], out2[4];
        const __m128 half = _mm_set1_ps(0.5f), two = _mm_set1_ps(2), four = _mm_set1_ps(4), sign = _mm_set1_ps(-0.0f);
        const __m128 i1 = _mm_setr_ps(in1[0], in1[1], in1[2], in1[3]), i2 = _mm_setr_ps(in2[0], in2[1], in2[2], in2[3]);
        const __m128 qh = _mm_mul_ps(half, _mm_setr_ps(qs[0], qs[1], qs[2], qs[3]));
        // 1 / Y(pRef), pRef the first pipe's mean pressure.
        const __m128 z1 = _mm_mul_ps(_mm_mul_ps(rho, c1), _mm_loadu_ps(r.per1));
        const __m128 z2 = _mm_div_ps(_mm_mul_ps(_mm_mul_ps(_mm_mul_ps(rho2, c2), _mm_loadu_ps(r.per2)), pm1), pm2);
        const __m128 e = _mm_add_ps(_mm_mul_ps(two, _mm_sub_ps(i1, i2)), _mm_mul_ps(qh, _mm_sub_ps(z1, z2))), size = Abs(e), z = _mm_add_ps(z1, z2);
        // The flow runs from the side with the higher open-circuit pressure to the other; k follows that direction.
        const __m128 k = _mm_mul_ps(rho, Pick(_mm_cmpgt_ps(e, _mm_setzero_ps()), _mm_loadu_ps(r.on), _mm_loadu_ps(r.back)));
        // e = q z + k q^2 (q >= 0), solved the way EndFlow solves its own. k is negative for an expansion (the pressure
        // recovers), so the root can go complex: past that limit the linear solution is used.
        const __m128 disc = _mm_add_ps(_mm_mul_ps(z, z), _mm_mul_ps(_mm_mul_ps(four, k), size)), real = _mm_cmpgt_ps(disc, _mm_setzero_ps());
        const __m128 root = Pick(real, _mm_sqrt_ps(_mm_and_ps(real, disc)), z);
        const __m128 q = _mm_or_ps(_mm_div_ps(_mm_mul_ps(two, size), _mm_add_ps(z, root)), _mm_and_ps(e, sign));
        // The volume flow out of each pipe into the node (q is from side 1 to side 2).
        _mm_storeu_ps(out1, _mm_sub_ps(i1, _mm_mul_ps(z1, _mm_sub_ps(q, qh))));
        _mm_storeu_ps(out2, _mm_add_ps(i2, _mm_mul_ps(z2, _mm_add_ps(q, qh))));
        for (int i = 0; i < r.count; ++i) {
            Out(pipes_[r.pipe1[i]], r.node[i], out1[i]);
            Out(pipes_[r.pipe2[i]], r.node[i], out2[i]);
        }
    }
}

}
