// Where the engine's parts are, from a preset: for the app's scene.
#pragma once
#include "../core/Camera.h"
#include "../core/Preset.h"
#include "../core/Valve.h"
#include "../synth/Drawing.h"
#include "../synth/Network.h"

#include <cmath>
#include <string>
#include <vector>

namespace preview {

using es::Vec3;
using syn::Drawing;
using syn::ParseDrawing;
constexpr double kPi = 3.141592653589793;

inline double CycleDegrees(double degrees)
{
    const double phase = std::fmod(degrees, 720.0);
    return phase < 0 ? phase + 720.0 : phase;
}

inline float ValveLift(const es::Preset& p, double age, bool intake)
{
    const float open = intake ? 360.0f - p.ivoDeg : p.evoDeg;
    const float duration = intake ? p.IntakeDuration() : p.ExhaustDuration();
    const float elapsed = static_cast<float>(CycleDegrees(age - open));
    if (elapsed >= duration) return 0;
    const auto& lift = intake ? p.intakeValveLift : p.exhaustValveLift;
    return es::CamLiftAt(elapsed / duration, lift.value_or(p.valveLift), intake ? p.intakeCamLift : p.exhaustCamLift);
}

inline double CrankOffset(const es::Preset& p)
{
    return p.stroke * 0.5 - std::max(p.conrod, p.stroke) - p.bore * 0.17;
}

// A drawn pent-roof head and the piston under it (the editor's pentRoof(), geometry.js): the roof's slopes follow the
// valve angles, and what the compression ratio leaves after the roof and a 1 mm gasket is the piston's dish.
struct HeadShape {
    static constexpr double kValveAcross = 0.23, kPortAcross = 0.265, kPortHeight = 0.155, kDishRadius = 0.36, kGasket = 0.001;
    bool drawn = false;
    double angle[2]{}, length[2]{}, slope[2]{};   // intake, exhaust
    double halfWidth = 0, ridge = 0, dish = 0;

    HeadShape() = default;
    HeadShape(const es::Preset& p, const Drawing& engine)
    {
        if (!(engine.valveAngle[0] > 0)) return;
        drawn = true;
        halfWidth = 0.415 * p.bore;
        for (int i = 0; i < 2; ++i) {
            angle[i] = engine.valveAngle[i] * kPi / 180;
            length[i] = engine.valveLength[i] > 0 ? engine.valveLength[i] : 1.16 * p.bore;
            slope[i] = std::tan(angle[i]);
        }
        ridge = halfWidth * std::min(slope[0], slope[1]);
        double roof = 0;
        const double radius = 0.5 * p.bore, area = kPi * radius * radius;
        constexpr int steps = 100;
        for (int i = 0; i < steps; ++i) {
            const double y = (i + 0.5) / steps * halfWidth;
            roof += (Height(-y) + Height(y)) * 2 * std::sqrt(radius * radius - y * y) * halfWidth / steps;
        }
        const double clearance = area * p.stroke / (std::max(1.5f, p.compressionRatio) - 1);
        const double bowl = kDishRadius * p.bore;
        dish = (clearance - roof - kGasket * area) / (kPi * bowl * bowl);
    }
    double Height(double y) const   // the roof over the deck; y < 0 on the intake side
    {
        return std::abs(y) >= halfWidth ? 0 : std::min(ridge, (halfWidth - std::abs(y)) * slope[y < 0 ? 0 : 1]);
    }
};

inline void ParseNetwork(syn::Network& network, const es::Preset& p, const char* section,
                         float sampleRate, const Drawing& drawing)
{
    std::vector<std::string> lines;
    for (const auto& row : p.network)
        if (row.first == section) lines.push_back(row.second);
    std::string err;
    const float drawnBendLoss = p.bendLossSet ? p.bendLoss : -1;
    if (!network.Parse(lines, p.cylinders(), err, p.bendLoss, sampleRate,
                       p.shape ? &drawing : nullptr, drawnBendLoss)) network = {};
    if (!p.shape) network.Place(drawing);   // where they run, without their effect on the sound
}

enum class BoxerLayout { None, PorscheSix, SubaruFour };

inline double BoxerCrankHeight(BoxerLayout layout)
{
    return layout == BoxerLayout::SubaruFour ? 0.3925 : 0.33;
}

inline double BoxerPortHeight(BoxerLayout layout)
{
    return layout == BoxerLayout::SubaruFour ? 0.0375 : 0.06;
}

inline Vec3 BoxerBoreAxis(BoxerLayout layout, int cylinder)
{
    // Zero-based indices. Subaru 1 and 3 are on the right, Porsche 1–3 are on the left.
    const bool left = layout == BoxerLayout::SubaruFour ? (cylinder % 2) != 0 : cylinder < 3;
    return {0, left ? 1.0 : -1.0, 0};
}

inline Vec3 InlineBoreAxis(Vec3 across, double roll)
{
    return Vec3{0, 0, std::cos(roll)} - across * std::sin(roll);
}

// Fits the bores to the drawing's port nodes. A drawing needs all ports of at least one network.
inline bool CylinderBases(const es::Preset& p, const Drawing& exhaust, const Drawing& intake,
                          const Drawing& engine, BoxerLayout boxer, std::vector<Vec3>& bases)
{
    const int n = p.cylinders();
    bases.assign(n, Vec3{});
    int sides = 0;
    for (int side = 0; side < 2; ++side) {
        const Drawing& d = side ? intake : exhaust;
        std::vector<Vec3> ports;
        for (int i = 0; i < n; ++i) {
            const auto it = d.nodes.find("port" + std::to_string(i + 1));
            if (it == d.nodes.end()) break;
            ports.push_back(it->second);
        }
        if ((int)ports.size() != n) continue;
        ++sides;
        if (boxer != BoxerLayout::None) {
            const double height = (side ? -1 : 1) * BoxerPortHeight(boxer);
            for (int i = 0; i < n; ++i)
                bases[i] = bases[i] + ports[i] + Vec3{0, 0, height};
            continue;
        }
        Vec3 row = ports.back() - ports.front();
        row.z = 0;
        const double length = row.Norm();
        Vec3 across = length > 1e-6 ? Vec3{-row.y / length, row.x / length, 0} : Vec3{0, 1, 0};
        if (engine.descendingCylinders) across = across * -1;
        const double roll = engine.rollDeg * kPi / 180;
        const Vec3 bore = InlineBoreAxis(across, roll);
        const Vec3 deckAcross = across * std::cos(roll) + Vec3{0, 0, std::sin(roll)};
        for (int i = 0; i < n; ++i)
            bases[i] = bases[i] + ports[i] + (engine.valveAngle[0] > 0
                ? deckAcross * ((side ? 1 : -1) * HeadShape::kPortAcross * p.bore) - bore * (p.stroke + HeadShape::kPortHeight * p.bore)
                : deckAcross * ((side ? 0.55 : -0.55) * p.bore) - bore * (p.stroke * 0.78));
    }
    if (sides) for (Vec3& base : bases) base = base * (1.0 / sides);
    if (boxer != BoxerLayout::None) {
        Vec3 crank{p.engineX, 0, BoxerCrankHeight(boxer)};
        if (sides) {
            crank = {};
            for (Vec3 base : bases) crank = crank + base * (1.0 / n);
        }
        for (int i = 0; i < n; ++i) {
            const Vec3 bore = BoxerBoreAxis(boxer, i);
            double x = bases[i].x;
            if (boxer == BoxerLayout::SubaruFour) {
                // The traced EJ20 ports already include the 28 mm bank stagger.
                if (!sides) x = crank.x + (i < 2 ? 0.0565 : -0.0565) - bore.y * 0.014;
            } else {
                if (!sides) x = crank.x + (i % 3 - 1) * p.bore * 1.15;
                x -= bore.y * p.bore * 0.14;
            }
            bases[i] = Vec3{x, crank.y, crank.z} - bore * CrankOffset(p);
        }
    }
    return sides != 0;
}

// A V engine: two banks leaning apart by bankAngle over one crank. The first half of the cylinders is one bank.
struct VeeLayout {
    bool on = false;
    Vec3 axis{1, 0, 0}, bore[2];    // the crank turns from a bore towards bore x axis
    double exhaust[2]{1, 1};        // the exhaust's side of each bank, along bore x axis
    int Bank(int cylinder, int cylinders) const { return cylinder < cylinders / 2 ? 0 : 1; }
};

// The banks run along their ports and meet at the crank; ports of both networks, or of one.
inline VeeLayout PlaceVee(const es::Preset& p, const Drawing& exhaust, const Drawing& intake, std::vector<Vec3>& bases)
{
    VeeLayout vee;
    const int n = p.cylinders(), half = n / 2;
    const double lean = 0.5 * p.bankAngle * kPi / 180;
    if (n < 4 || n % 2 || std::sin(lean) < 0.05) return vee;
    std::vector<Vec3> ports[2];     // exhaust, intake
    for (int side = 0; side < 2; ++side) {
        const Drawing& d = side ? intake : exhaust;
        for (int i = 0; i < n; ++i) {
            const auto it = d.nodes.find("port" + std::to_string(i + 1));
            if (it != d.nodes.end()) ports[side].push_back(it->second);
        }
        if ((int)ports[side].size() != n) ports[side].clear();
    }
    const auto& any = ports[0].empty() ? ports[1] : ports[0];
    if (any.empty()) return vee;
    Vec3 axis = any[half - 1] - any[0], from[2], out;
    axis.z = 0;
    if (axis.Norm() < 1e-6) return vee;
    axis = axis * (1 / axis.Norm());
    for (int i = 0; i < n; ++i) from[i / half] = from[i / half] + any[i] * (1.0 / half);
    out = Vec3{-axis.y, axis.x, 0};                       // from the first bank to the second
    if (out.Dot(from[1] - from[0]) < 0) out = out * -1.0;
    const Vec3 up{0, 0, 1}, middle = (from[0] + from[1]) * 0.5;
    // How far out and how high the ports are, taken to the middle of their bank: the crank is where the banks meet.
    double reach = 0, height = 0, apart[2] = {};
    int sides = 0;
    for (int side = 0; side < 2; ++side) {
        if (ports[side].empty()) continue;
        double z = 0;
        for (int i = 0; i < n; ++i) {
            apart[side] += (i < half ? -1 : 1) * out.Dot(ports[side][i] - middle) / n;
            z += ports[side][i].z / n;
        }
        reach += apart[side]; height += z; ++sides;
    }
    const bool outside = sides < 2 || apart[0] > apart[1];   // the exhaust leaves on the outside of the V, or into it
    if (sides < 2) {
        const double off = (ports[0].empty() ? -0.55 : 0.55) * p.bore;
        reach -= off * std::cos(lean); height += off * std::sin(lean);
    }
    reach /= sides; height /= sides;
    const double crank = height - reach / std::tan(lean);
    vee.on = true;
    for (int b = 0; b < 2; ++b) vee.bore[b] = up * std::cos(lean) + out * ((b ? 1 : -1) * std::sin(lean));
    // Which way it turns: the way that brings the first two facing cylinders to the crankpin they share.
    double best = 1e9;
    for (double sign : {1.0, -1.0}) {
        const Vec3 along = axis * sign;
        const double turn = std::atan2(vee.bore[1].Dot(vee.bore[0].Cross(along)), vee.bore[0].Dot(vee.bore[1])) * 180 / kPi;
        const double off = std::fabs(std::remainder(turn - (p.firingAngles[half] - p.firingAngles[0]), 360.0));
        if (off < best) { best = off; vee.axis = along; }
    }
    bases.assign(n, Vec3{});
    for (int i = 0; i < n; ++i) {
        const int b = i / half;
        double at = 0;
        for (const auto& row : ports) if (!row.empty()) at += axis.Dot(row[i] - middle) / sides;
        Vec3 on = middle + axis * at;
        on.z = crank;
        bases[i] = on - vee.bore[b] * CrankOffset(p);
        vee.exhaust[b] = (vee.bore[b].Cross(vee.axis).Dot(out) > 0) == ((b == 1) == outside) ? 1 : -1;
    }
    return vee;
}

// A preset as things in space: its pipes, its cylinders, its turbo.
struct EngineGeometry {
    es::Preset preset;
    syn::Network intake, exhaust;
    Drawing intakeDrawing, exhaustDrawing;
    std::vector<Vec3> cylinderBases;
    BoxerLayout boxer = BoxerLayout::None;
    VeeLayout vee;
    bool drawn = false, turboPlaced = false, descendingCylinders = false;
    double roll = 0;
    HeadShape head;
    Vec3 turbo;

    EngineGeometry(const es::Preset& p, float sampleRate) : preset(p)
    {
        const std::string name = syn::LowerCase(p.name);
        if (p.cylinders() == 6) {
            if (name == "porsche 911 sc rs" || name == "porsche 911 sc 3.0 group 4" || name == "porsche 911 gt3 rgt" || name == "porsche 911 gt3 rgt (2007)")
                boxer = BoxerLayout::PorscheSix;
        }
        if (p.cylinders() == 4 && name == "subaru impreza gc8 555") boxer = BoxerLayout::SubaruFour;
        intakeDrawing = ParseDrawing(p, "geometry.intake");
        exhaustDrawing = ParseDrawing(p, "geometry.exhaust");
        ParseNetwork(intake, p, "network.intake", sampleRate, intakeDrawing);
        ParseNetwork(exhaust, p, "network.exhaust", sampleRate, exhaustDrawing);
        if (intake.Empty()) intakeDrawing = {};
        if (exhaust.Empty()) exhaustDrawing = {};
        const Drawing engineDrawing = ParseDrawing(p, "geometry.engine");
        descendingCylinders = engineDrawing.descendingCylinders;
        if (boxer == BoxerLayout::None) head = HeadShape(p, engineDrawing);
        roll = engineDrawing.rollDeg * kPi / 180;
        if (const auto at = engineDrawing.turbo) { turbo = *at; turboPlaced = true; }
        if (boxer != BoxerLayout::None || !intakeDrawing.Empty() || !exhaustDrawing.Empty())
            drawn = CylinderBases(p, exhaustDrawing, intakeDrawing, engineDrawing, boxer, cylinderBases);
        if (drawn && boxer == BoxerLayout::None && p.bankAngle > 0) vee = PlaceVee(p, exhaustDrawing, intakeDrawing, cylinderBases);
    }
};

} // namespace preview
