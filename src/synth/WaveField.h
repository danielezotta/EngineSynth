// Sound in the air round the car, simulated: the wave equation on a grid of cubic cells, with the car as a rigid body
// (shell, engine bay, grille, wheel arches, underfloor) standing on the road. Waves bend round the body, leave the bay
// through its openings and bounce off the road by themselves. The engine takes from it how each source is heard in every
// direction (Radiation.h), and the app runs the same simulation in slow motion to show it.
//
// Scheme: the standard leapfrog one at its stability limit, c dt = dx / sqrt(3), with locally reacting walls (Bilbao et
// al., IEEE/ACM TASLP 24(1), 2016). It is accurate up to about c / (8 dx): 700 Hz with 6 cm cells.
#pragma once
#include "../core/Camera.h"
#include "../core/Preset.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace syn {

// The car as a solid, in the vehicle frame (x forward, y left, z up from the road; metres).
struct CarBody {
    double front = 2.175, rear = -1.925, side = 0.9, roof = 1.4;
    double floor = 0.18, wheel = 0.32;
    bool rearEngine = false;            // the bay is behind the cabin
    double frontAxle = kFrontAxle, rearAxle = kRearAxle;
    // A cab-over truck (truckBody): solid blocks instead of a car's outline. The picture draws the same ones.
    struct Block {
        double x0, x1, y0, y1, z0, z1;  // y0 > 0: the same on the other side too, unless only = 1 (left) or -1 (right)
        double rake = 0;                // the front leans back by this much at the top, from the windscreen's foot up
        int only = 0;
    };
    bool truck = false;
    double eye = 1.0;                   // the driver's head above the road
    std::vector<Block> blocks;
    static constexpr double kTruckFront = 1.10, kTruckOverhang = 1.41, kCab = 2.20, kTunnel = 1.55, kCabFloor = 1.20, kGlass = 0.45;
    static constexpr double kFrontAxle = 1.4, kRearAxle = -1.15, kFirewall = 0.85, kRearBulkhead = -0.40, kSkin = 0.07;

    static CarBody Of(const es::Preset& p)
    {
        CarBody b;
        const double middle = 0.5 * (kFrontAxle + kRearAxle);
        b.front = middle + 0.5 * p.bodyLength;
        b.rear = middle - 0.5 * p.bodyLength;
        b.side = 0.5 * p.bodyWidth;
        b.roof = p.bodyHeight;
        b.wheel = std::clamp<double>(p.wheelRadius, 0.25, 0.40);
        b.rearEngine = p.engineX < 0;
        if (p.wheelbase > 0) { b.frontAxle = middle + 0.5 * p.wheelbase; b.rearAxle = middle - 0.5 * p.wheelbase; }
        if (p.truckBody == 1) b.MakeTruck(p);
        return b;
    }
    // The driver sits over the front axle, the engine under and behind the seat: open below, between the chassis rails.
    void MakeTruck(const es::Preset& p)
    {
        truck = true; rearEngine = false;
        front = kTruckFront; rear = front - p.bodyLength;
        frontAxle = front - kTruckOverhang; rearAxle = frontAxle - p.TruckWheelbase();
        floor = 0.35; wheel = p.wheelRadius; eye = p.headHeight;
        const double back = front - kCab, w = side, face = front - 0.25;
        blocks = {{back, front, 0, w, kTunnel, roof, 0.22},                              // the cab
                  {back, front, 0.55, w, kCabFloor, kTunnel},                            // its floor beside the engine
                  {front - 0.12, front, 0, 0.55, kCabFloor, kTunnel},                    // the panel over the grille
                  {face, front, 0, w, floor, 0.65}, {face, front, 0.60, w, 0.65, kCabFloor},   // bumper, and the grille's sides
                  {frontAxle + wheel + 0.12, face, 0.75, w, floor, kCabFloor},           // the steps
                  {rear, face, 0.37, 0.46, 0.75, 1.00},                                  // the rails
                  {rearAxle + wheel + 0.15, back - 0.10, 0.55, w - 0.10, 0.42, 1.02, 0, p.tankSide < 0 ? -1 : 1}};   // the tank
    }
    bool InBlock(const Block& b, es::Vec3 p) const
    {
        const double y = Off(p);
        if (p.x < b.x0 || p.z < b.z0 || p.z > b.z1 || y < b.y0 || y > b.y1 || p.y * b.only < 0) return false;
        return p.x <= Face(b, p.z);
    }
    // Where a block's front is at this height.
    double Face(const Block& b, double z) const
    {
        const double foot = eye - kGlass;
        return b.x1 - (b.rake > 0 && z > foot ? b.rake * (z - foot) / std::max(b.z1 - foot, 0.1) : 0.0);
    }
    double Axle(bool back) const { return back ? rearAxle : frontAxle; }
    // From the body's side to a tyre's inner face: a truck's rear ones are twins.
    double TyreIn(bool back) const { return truck ? back ? 0.62 : 0.35 : 0.25; }
    // The way out for a source in the engine's bay.
    es::Vec3 BayOut(double x) const { return truck && x < front - 0.30 ? es::Vec3{0, 0, -1} : es::Vec3{1, 0, 0}; }
    double Belt() const { return 0.64 * roof; }
    // The body's upper surface along the car: nose, bonnet, windscreen, roof, tail.
    double Top(double x) const
    {
        const double belt = Belt(), nose = 0.76 * belt, tail = rearEngine ? 0.95 * belt : 1.05 * belt;
        const double at[][2] = {{rear, tail}, {rear + (rearEngine ? 0.75 : 0.25), rearEngine ? belt : 1.1 * belt},
                                {rearEngine ? kRearBulkhead - 0.05 : rear + 0.75, roof}, {0.15, roof}, {0.95, belt}, {front, nose}};
        if (x <= at[0][0]) return at[0][1];
        for (int i = 1; i < 6; ++i)
            if (x <= at[i][0]) return at[i - 1][1] + (at[i][1] - at[i - 1][1]) * (x - at[i - 1][0]) / std::max(at[i][0] - at[i - 1][0], 1e-6);
        return at[5][1];
    }
    double BayFront() const { return rearEngine ? kRearBulkhead : front - 0.12; }
    double BayRear() const { return rearEngine ? rear + 0.10 : kFirewall; }
    // Off the middle, nudged so that a limit lying on a cell's middle counts the same on the left and the right.
    static double Off(es::Vec3 p) { return std::fabs(p.y) + 1e-6; }
    bool InBay(es::Vec3 p) const
    {
        if (truck) return p.x > front - kCab - 0.10 && p.x < front - 0.30 && Off(p) < 0.55 && p.z > floor && p.z < kTunnel - 0.02;
        return p.x > BayRear() && p.x < BayFront() && Off(p) < side - 0.34 && p.z > floor + kSkin && p.z < std::min(Top(p.x), Belt()) - kSkin;
    }
    bool Wheel(es::Vec3 p) const
    {
        const double y = Off(p);
        if (y > side - 0.02) return false;
        for (bool back : {false, true}) if (y >= side - TyreIn(back) && std::hypot(p.x - Axle(back), p.z - wheel) < wheel) return true;
        return false;
    }
    bool Solid(es::Vec3 p) const
    {
        if (Wheel(p)) return true;
        if (truck) return std::any_of(blocks.begin(), blocks.end(), [&](const Block& b) { return InBlock(b, p); });
        if (p.x < rear || p.x > front || Off(p) > side || p.z < floor) return false;
        const double top = Top(p.x), belt = Belt(), y = Off(p);
        if (p.z > top) return false;
        if (p.z > belt && y > side - 0.10 - 0.25 * (p.z - belt) / std::max(roof - belt, 0.1)) return false;   // the cabin leans in
        for (double axle : {frontAxle, rearAxle})
            if (y > side - 0.30 && std::hypot(p.x - axle, p.z - wheel) < wheel + 0.08) return false;   // the arches
        if (InBay(p)) return false;
        // The bay's openings: past the wheels, under the car, the grille, and the lid's vents.
        const double axle = rearEngine ? rearAxle : frontAxle, bay0 = BayRear(), bay1 = BayFront();
        const bool alongBay = p.x > bay0 && p.x < bay1;
        if (alongBay && y >= side - 0.34 && std::fabs(p.x - axle) < 0.16 && p.z < wheel + 0.24) return false;
        if (p.z <= floor + kSkin && y < 0.45 && (rearEngine ? alongBay : p.x > bay0 && p.x < bay0 + 0.38)) return false;   // a guard under a front engine
        if (rearEngine ? p.x <= bay0 && y < 0.55 && p.z > 0.55 * belt && p.z < 0.80 * belt
                       : p.x >= bay1 && y < 0.50 && p.z > 0.32 && p.z < 0.32 + 0.26 * belt) return false;
        if (alongBay && p.z >= std::min(top, belt) - kSkin && p.z <= belt + 0.02) {
            const double vent = rearEngine ? -1.0 : 1.35;
            if (std::fabs(p.x - vent) < 0.13 && y < 0.45 && y > (rearEngine ? 0.0 : 0.15)) return false;
        }
        return true;
    }
};

class WaveField {
public:
    static constexpr double kC = 343.0;

    // The box from lo to hi (z from the road up), with a car in it or none. absorption: the road's, 0 rigid to 1 none back.
    void Build(es::Vec3 lo, es::Vec3 hi, double cell, const CarBody* car, float road = 0.02f)
    {
        dx_ = cell; lo_ = lo; road_ = road;
        nx_ = (int)std::ceil((hi.x - lo.x) / cell) + 2;
        ny_ = (int)std::ceil((hi.y - lo.y) / cell) + 2;
        nz_ = (int)std::ceil(hi.z / cell) + 2;
        lo_.z = 0;
        solid_.assign((size_t)nx_ * ny_ * nz_, 0);
        for (int k = 0; k < nz_; ++k) for (int j = 0; j < ny_; ++j) for (int i = 0; i < nx_; ++i) {
            const bool edge = i == 0 || j == 0 || k == 0 || i == nx_ - 1 || j == ny_ - 1 || k == nz_ - 1;
            solid_[Index(i, j, k)] = edge ? 2 : car && car->Solid(Center(i, j, k)) ? 1 : 0;
        }
        car_ = car != nullptr;
        if (car) body_ = *car;
        ready_ = false;
    }
    // Makes sure a source can be heard: the cells between it and the open air are cleared, along `out`.
    void Open(es::Vec3 at, es::Vec3 out)
    {
        const double n = out.Norm();
        if (n < 1e-9) return;
        int last = -1;
        for (int i = 0; i < 2000; ++i) {
            const es::Vec3 p = at + out * (0.5 * i * dx_ / n);
            const int c = Cell(p);
            if (c < 0) return;
            if (c == last) continue;
            last = c;
            if (car_ && i && !solid_[c] && !body_.InBay(p) && !(p.z > body_.floor && Enclosed(c))) return;
            if (solid_[c] == 1) { solid_[c] = 0; ready_ = false; }
        }
    }
    void Clear()
    {
        if (!ready_) Prepare();
        std::fill(p_.begin(), p_.end(), 0.0f);
        std::fill(q_.begin(), q_.end(), 0.0f);
    }
    double Dt() const { return dx_ / (kC * std::sqrt(3.0)); }
    int Nx() const { return nx_; }
    int Ny() const { return ny_; }
    int Nz() const { return nz_; }
    double CellSize() const { return dx_; }
    size_t Cells() const { return solid_.size(); }
    es::Vec3 Center(int i, int j, int k) const { return {lo_.x + (i - 0.5) * dx_, lo_.y + (j - 0.5) * dx_, (k - 0.5) * dx_}; }
    size_t Index(int i, int j, int k) const { return ((size_t)k * ny_ + j) * nx_ + i; }
    bool Solid(int i, int j, int k) const { return solid_[Index(i, j, k)] == 1; }
    // The cell a point lies in, -1 outside the box.
    int Cell(es::Vec3 p) const
    {
        const int i = (int)std::floor((p.x - lo_.x) / dx_) + 1, j = (int)std::floor((p.y - lo_.y) / dx_) + 1, k = (int)std::floor(p.z / dx_) + 1;
        return i < 1 || j < 1 || k < 1 || i > nx_ - 2 || j > ny_ - 2 || k > nz_ - 2 ? -1 : (int)Index(i, j, k);
    }
    // Eight cells round a point and their weights, so that a point need not sit on a cell's middle. False in a wall.
    struct Point { int cell[8]; float w[8]; };
    bool At(es::Vec3 p, Point& out) const
    {
        const double x = (p.x - lo_.x) / dx_ + 0.5, y = (p.y - lo_.y) / dx_ + 0.5, z = std::max(p.z / dx_ + 0.5, 1.0);
        const int i = (int)std::floor(x), j = (int)std::floor(y), k = (int)std::floor(z);
        if (i < 1 || j < 1 || k < 1 || i + 1 > nx_ - 2 || j + 1 > ny_ - 2 || k + 1 > nz_ - 2) return false;
        float sum = 0;
        for (int n = 0; n < 8; ++n) {
            const int a = n & 1, b = n >> 1 & 1, c = n >> 2;
            const size_t cell = Index(i + a, j + b, k + c);
            float w = (float)((a ? x - i : 1 - x + i) * (b ? y - j : 1 - y + j) * (c ? z - k : 1 - z + k));
            if (solid_[cell]) w = 0;
            out.cell[n] = (int)cell; out.w[n] = w; sum += w;
        }
        if (sum < 1e-3f) return false;
        for (float& w : out.w) w /= sum;
        return true;
    }
    // For the next step: Pa m at that step's time.
    void Drive(const Point& s, float pascalMetres)
    {
        const float a = (float)(4 * 3.14159265358979 / (3 * dx_)) * pascalMetres;
        for (int n = 0; n < 8; ++n) if (s.w[n] > 0) drive_.push_back({s.cell[n], a * s.w[n]});
    }
    void Step()
    {
        for (int k = 1; k < nz_ - 1; ++k) Slice(k, p_.data(), q_.data(), true);
        drive_.clear();
        p_.swap(q_);
    }
    // Many steps, what was driven going into the first. Several steps go through the box behind one another, slice by
    // slice, which keeps the work in the processor's cache: about twice as fast as step after step.
    // hear(step, k, pressure) is told of every finished slice.
    template <class Hear> void March(int steps, Hear&& hear)
    {
        constexpr int kTogether = 8;
        for (int first = 0; first < steps; first += kTogether) {
            const int n = std::min(kTogether, steps - first);
            for (int front = 1; front < nz_ - 1 + 2 * (n - 1); ++front)
                for (int s = 0; s < n; ++s) {
                    const int k = front - 2 * s;   // two behind the step before: it has done with this slice's neighbours
                    if (k < 1 || k > nz_ - 2) continue;
                    float* to = (s & 1 ? p_ : q_).data();
                    Slice(k, (s & 1 ? q_ : p_).data(), to, first + s == 0);
                    hear(first + s, k, (const float*)to);
                }
            if (n & 1) p_.swap(q_);
        }
        drive_.clear();
    }
    float Read(const Point& s) const { float y = 0; for (int n = 0; n < 8; ++n) y += s.w[n] * p_[s.cell[n]]; return y; }
    const float* Pressure() const { return p_.data(); }

private:
    struct Edge { int cell; float a, b, c; };
    struct Driven { int cell; float p; };
    double dx_ = 0.06;
    float road_ = 0.02f;
    es::Vec3 lo_;
    int nx_ = 0, ny_ = 0, nz_ = 0;
    bool car_ = false, ready_ = false;
    CarBody body_;
    std::vector<uint8_t> solid_;         // 1 the car, 2 outside the box
    std::vector<float> p_, q_, edgeNext_;
    std::vector<Edge> edge_;             // air cells beside a wall, the road or the box's open sides, slice by slice
    std::vector<int> zero_;              // wall cells beside air, likewise
    std::vector<int> edgeOf_, zeroOf_;   // where each slice's begin
    std::vector<Driven> drive_;

    // One horizontal slice from the pressure now (from) and a step ago (in to) to a step on (in to).
    void Slice(int k, const float* from, float* to, bool drive)
    {
        const int sx = nx_, sxy = nx_ * ny_, n = nx_ - 1;
        for (int e = edgeOf_[k]; e < edgeOf_[k + 1]; ++e) {
            const Edge& at = edge_[e];
            const float* c = from + at.cell;
            edgeNext_[e] = at.a * c[0] + at.b * (c[-1] + c[1] + c[-sx] + c[sx] + c[-sxy] + c[sxy]) - at.c * to[at.cell];
        }
        constexpr float third = 1.0f / 3;
        for (int j = 1; j < ny_ - 1; ++j) {
            const float* __restrict c = from + Index(0, j, k);
            float* __restrict y = to + Index(0, j, k);
            for (int i = 1; i < n; ++i)
                y[i] = third * (c[i - 1] + c[i + 1] + c[i - sx] + c[i + sx] + c[i - sxy] + c[i + sxy]) - y[i];
        }
        for (int z = zeroOf_[k]; z < zeroOf_[k + 1]; ++z) to[zero_[z]] = 0;
        for (int e = edgeOf_[k]; e < edgeOf_[k + 1]; ++e) to[edge_[e].cell] = edgeNext_[e];
        if (drive) for (const Driven& d : drive_) if (d.cell / sxy == k) to[d.cell] += d.p;
    }
    // Under a roof of car: straight up from here there is a wall.
    bool Enclosed(int cell) const
    {
        const int sxy = nx_ * ny_;
        for (int c = cell + sxy; c < (int)solid_.size(); c += sxy) if (solid_[c] == 1) return true;
        return false;
    }
    void Prepare()
    {
        edge_.clear(); zero_.clear();
        edgeOf_.assign(nz_ + 1, 0); zeroOf_.assign(nz_ + 1, 0);
        p_.assign(solid_.size(), 0.0f); q_.assign(solid_.size(), 0.0f);
        const int step[6] = {-1, 1, -nx_, nx_, -nx_ * ny_, nx_ * ny_};
        const float lambda = (float)(1 / std::sqrt(3.0));
        for (int k = 0; k < nz_; ++k) for (int j = 0; j < ny_; ++j) for (int i = 0; i < nx_; ++i) {
            const int c = (int)Index(i, j, k);
            if (!i && !j) { edgeOf_[k] = (int)edge_.size(); zeroOf_[k] = (int)zero_.size(); }
            if (solid_[c]) {
                if (solid_[c] == 1) for (int s : step) if (!solid_[c + s]) { zero_.push_back(c); break; }
                continue;
            }
            int open = 0;
            float loss = 0;   // sum of the walls' admittances (rho c / Z)
            for (int s = 0; s < 6; ++s) {
                const uint8_t what = solid_[c + step[s]];
                if (!what) { ++open; continue; }
                if (what == 1) loss += car_ && body_.InBay(Center(i, j, k)) ? 0.12f : 0.03f;   // the bay is full of parts and lined
                else loss += s == 4 ? road_ : 1.0f;
            }
            if (open == 6) continue;
            const float g = 0.5f * lambda * loss;
            edge_.push_back({c, (2 - open / 3.0f) / (1 + g), 1 / (3 * (1 + g)), (1 - g) / (1 + g)});
        }
        edgeOf_[nz_] = (int)edge_.size(); zeroOf_[nz_] = (int)zero_.size();
        edgeNext_.assign(edge_.size(), 0.0f);
        ready_ = true;
    }
};

} // namespace syn
