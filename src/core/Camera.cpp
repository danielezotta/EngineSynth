#include "Camera.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>

namespace es {

const char* RoleName(ListenerRole r)
{
    switch (r) {
    case ListenerRole::Driver: return "driver";
    case ListenerRole::Backseat: return "backseat";
    case ListenerRole::Bonnet: return "bonnet";
    case ListenerRole::Bumper: return "bumper";
    case ListenerRole::Exterior: return "exterior";
    default: return "unknown";
    }
}

bool ParseRole(const std::string& s, ListenerRole& r)
{
    static const ListenerRole all[] = {ListenerRole::Unknown, ListenerRole::Driver, ListenerRole::Backseat,
                                       ListenerRole::Bonnet, ListenerRole::Bumper, ListenerRole::Exterior};
    for (ListenerRole x : all)
        if (s == RoleName(x)) { r = x; return true; }
    return false;
}

Quat Quat::Normalized() const
{
    double n = Norm();
    if (!(n > 0) || !std::isfinite(n)) return Quat();
    return {x / n, y / n, z / n, w / n};
}

Quat Quat::operator*(const Quat& o) const
{
    return {w * o.x + x * o.w + y * o.z - z * o.y,
            w * o.y - x * o.z + y * o.w + z * o.x,
            w * o.z + x * o.y - y * o.x + z * o.w,
            w * o.w - x * o.x - y * o.y - z * o.z};
}

Vec3 Quat::Rotate(const Vec3& v) const
{
    // v + 2 q x (q x v + w v)
    Vec3 u(x, y, z);
    Vec3 t = u.Cross(v) * 2.0;
    return v + t * w + u.Cross(t);
}

Quat Quat::FromAxes(const Vec3& f, const Vec3& l, const Vec3& u)
{
    // Rotation matrix with columns f, l, u (local x, y, z in world).
    const double m00 = f.x, m01 = l.x, m02 = u.x, m10 = f.y, m11 = l.y, m12 = u.y, m20 = f.z, m21 = l.z, m22 = u.z;
    Quat q;
    double tr = m00 + m11 + m22;
    if (tr > 0) {
        double s = std::sqrt(tr + 1.0) * 2;
        q.w = 0.25 * s; q.x = (m21 - m12) / s; q.y = (m02 - m20) / s; q.z = (m10 - m01) / s;
    } else if (m00 > m11 && m00 > m22) {
        double s = std::sqrt(1.0 + m00 - m11 - m22) * 2;
        q.w = (m21 - m12) / s; q.x = 0.25 * s; q.y = (m01 + m10) / s; q.z = (m02 + m20) / s;
    } else if (m11 > m22) {
        double s = std::sqrt(1.0 + m11 - m00 - m22) * 2;
        q.w = (m02 - m20) / s; q.x = (m01 + m10) / s; q.y = 0.25 * s; q.z = (m12 + m21) / s;
    } else {
        double s = std::sqrt(1.0 + m22 - m00 - m11) * 2;
        q.w = (m10 - m01) / s; q.x = (m02 + m20) / s; q.y = (m12 + m21) / s; q.z = 0.25 * s;
    }
    return q.Normalized();
}

Quat Slerp(Quat a, Quat b, double t)
{
    double d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0) { b = {-b.x, -b.y, -b.z, -b.w}; d = -d; }
    if (d > 0.9995) {   // nearly the same: normalized lerp
        Quat q{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t};
        return q.Normalized();
    }
    double th = std::acos(std::min(d, 1.0)), s = std::sin(th);
    double ka = std::sin((1 - t) * th) / s, kb = std::sin(t * th) / s;
    return Quat{a.x * ka + b.x * kb, a.y * ka + b.y * kb, a.z * ka + b.z * kb, a.w * ka + b.w * kb}.Normalized();
}

Pose Lerp(const Pose& a, const Pose& b, double t)
{
    Pose r;
    r.p = a.p + (b.p - a.p) * t;
    r.q = Slerp(a.q, b.q, t);
    return r;
}

ListenerRole RoleForCameraType(int type)
{
    switch (type) {
    case -1: return ListenerRole::Unknown;
    case 5: return ListenerRole::Driver;
    case 6: return ListenerRole::Backseat;
    case 3: return ListenerRole::Bumper;
    case 4: return ListenerRole::Bonnet;
    default: return type >= 0 && type < 64 ? ListenerRole::Exterior : ListenerRole::Unknown;
    }
}

ListenerRole ReplayCameraRole::Update(double now, int type, bool replay, const Pose& car, const Pose* mic)
{
    const ListenerRole base = RoleForCameraType(type);
    if (!replay || type != 1) {
        *this = ReplayCameraRole();
        return base;
    }

    constexpr double confirmS = 0.1, exitS = 0.04, holdS = 0.1, maxDriftM = 0.25;
    if (now - lastPoseAt_ > holdS) {
        helmet_ = false;
        candidateSince_ = -1;
    }
    if (!mic) {
        candidateSince_ = -1;
        return helmet_ ? ListenerRole::Driver : base;
    }
    lastPoseAt_ = now;
    const Vec3 local = car.ToLocal(mic->p);
    const double side = std::fabs(local.y);  // Left- and right-hand drive.
    const bool nearHead = local.x >= -1.15 && local.x <= 0.45 && side >= 0.15 && side <= 0.75 &&
                          local.z >= 0.8 && local.z <= 1.55;
    const bool followsHead = nearHead && (local - candidate_).Norm() <= maxDriftM;
    if (helmet_) {
        // The game can update the car and camera on different polls. Ignore brief mismatches in their relative pose.
        if (followsHead) outsideSince_ = -1;
        else if (outsideSince_ < 0) outsideSince_ = now;
        if (outsideSince_ < 0 || now - outsideSince_ < exitS) return ListenerRole::Driver;
        helmet_ = false;
    }
    if (!followsHead) {
        candidateSince_ = -1;
    }
    if (!nearHead) return base;
    if (mic->q.Forward().Dot(car.q.Forward()) < 0.65) {
        candidateSince_ = -1;
        return base;
    }

    // A passing trackside camera can briefly enter the cabin envelope. A helmet stays put in car coordinates.
    if (candidateSince_ < 0) {
        candidate_ = local;
        candidateSince_ = now;
    }
    helmet_ = now - candidateSince_ >= confirmS;
    outsideSince_ = -1;
    return helmet_ ? ListenerRole::Driver : base;
}

bool PoseFromRows(const float rows[9], RowAxis fwd, RowAxis left, RowAxis up, Quat& q, std::string* why, float tol)
{
    auto fail = [&](const char* w) { if (why) *why = w; return false; };
    for (int i = 0; i < 9; ++i)
        if (!std::isfinite(rows[i])) return fail("non-finite rotation");
    auto axis = [&](RowAxis a) {
        const float* r = rows + 3 * a.row;
        return Vec3(r[0], r[1], r[2]) * a.sign;
    };
    Vec3 f = axis(fwd), l = axis(left), u = axis(up);
    for (const Vec3* v : {&f, &l, &u})
        if (std::fabs(v->Norm() - 1.0) > tol) return fail("a row is not unit length");
    f = f * (1.0 / f.Norm()); l = l * (1.0 / l.Norm()); u = u * (1.0 / u.Norm());
    if (std::fabs(f.Dot(l)) > tol || std::fabs(f.Dot(u)) > tol || std::fabs(l.Dot(u)) > tol) return fail("rows not orthogonal");
    if (f.Cross(l).Dot(u) < 1.0 - 2 * tol) return fail("left-handed (forward x left is not up)");
    // Re-orthonormalize (Gram-Schmidt from forward and up) before building the quaternion.
    Vec3 l2 = u.Cross(f);
    l2 = l2 * (1.0 / l2.Norm());
    Vec3 u2 = f.Cross(l2);
    q = Quat::FromAxes(f, l2, u2);
    if (why) *why = "ok";
    return true;
}

bool OrientationFromLook(const Vec3& look, const Vec3& referenceUp, Quat& q)
{
    double n = look.Norm();
    if (!look.Finite() || !referenceUp.Finite() || std::fabs(n - 1.0) > 0.1) return false;
    Vec3 f = look * (1.0 / n);
    Vec3 l = referenceUp.Cross(f);
    double ln = l.Norm();
    if (ln < 1e-3) return false;   // looking straight up or down: no horizontal left
    l = l * (1.0 / ln);
    q = Quat::FromAxes(f, l, f.Cross(l));
    return true;
}

bool CameraOrientationFromLook(ListenerRole role, const Vec3& look, const Vec3& carUp, Quat& q)
{
    return OrientationFromLook(look, role == ListenerRole::Exterior ? Vec3(0, 0, 1) : carUp, q);
}

bool CutDetector::Update(double now, int type, bool valid, const Pose& mic, Pose& out, ListenerRole role)
{
    if (!valid || !mic.p.Finite() || !mic.q.Finite()) {
        if (have_ && now - at_ <= holdS) { out = last_; reason_ = "held (missing read)"; return true; }
        if (have_) { have_ = false; reason_ = "lost (no read past the hold)"; }
        return false;
    }
    bool cut = false;
    if (!have_) { cut = true; reason_ = "first pose"; }
    else if (type != type_) { cut = true; reason_ = "camera type changed"; }
    else if (role != role_) { cut = true; reason_ = "camera role changed"; }
    else {
        double dt = std::max(now - at_, 0.0);
        Vec3 predicted = last_.p + vel_ * dt;
        double err = (mic.p - predicted).Norm();
        if (err > jumpM + kSpeedShare * vel_.Norm() * dt) { cut = true; reason_ = "camera jumped"; }
    }
    if (cut) {
        ++gen_;
        vel_ = Vec3();
    } else {
        double dt = now - at_;
        if (dt > 1e-4) {
            Vec3 v = (mic.p - last_.p) * (1.0 / dt);
            double k = std::min(1.0, dt / 0.05);
            vel_ = vel_ + (v - vel_) * k;
        }
    }
    have_ = true; type_ = type; role_ = role; at_ = now; last_ = mic; out = mic;
    return true;
}

// ---- CameraTrack ------------------------------------------------------------------------------------------------

namespace {
std::string Trim(std::string s)
{
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}
std::vector<std::string> SplitCsv(const std::string& line)
{
    std::vector<std::string> out;
    std::string cur;
    for (char ch : line) {
        if (ch == ',') { out.push_back(Trim(cur)); cur.clear(); }
        else cur += ch;
    }
    out.push_back(Trim(cur));
    return out;
}
}

bool CameraTrack::Parse(const std::string& text, std::string& err)
{
    rows_.clear();
    text_ = text;
    static const char* req[] = {"audio_s", "sim_s", "role", "car_x", "car_y", "car_z", "car_qx", "car_qy", "car_qz", "car_qw",
                                "mic_x", "mic_y", "mic_z", "mic_qx", "mic_qy", "mic_qz", "mic_qw", "cut_id", "seek_id"};
    std::istringstream in(text);
    std::string line;
    std::map<std::string, int> col;
    int lineNo = 0;
    bool header = false;
    while (std::getline(in, line)) {
        ++lineNo;
        std::string t = Trim(line);
        if (t.empty() || t[0] == '#') continue;
        std::vector<std::string> f = SplitCsv(t);
        if (!header) {
            for (size_t i = 0; i < f.size(); ++i) col[f[i]] = (int)i;
            for (const char* r : req)
                if (!col.count(r)) { err = "camera track line " + std::to_string(lineNo) + ": missing column '" + r + "'"; return false; }
            header = true;
            continue;
        }
        auto num = [&](const char* name, double& v) {
            auto it = col.find(name);
            if (it == col.end() || it->second >= (int)f.size()) {
                err = "camera track line " + std::to_string(lineNo) + ": no value for '" + name + "'";
                return false;
            }
            char* end = nullptr;
            const std::string& s = f[it->second];
            v = std::strtod(s.c_str(), &end);
            if (s.empty() || *end || !std::isfinite(v)) {
                err = "camera track line " + std::to_string(lineNo) + ": '" + name + "' is not a finite number ('" + s + "')";
                return false;
            }
            return true;
        };
        CameraTrackRow r;
        double cut = 0, seek = 0;
        Quat cq, mq;
        if (!num("audio_s", r.audio) || !num("sim_s", r.sim) || !num("car_x", r.car.p.x) || !num("car_y", r.car.p.y) ||
            !num("car_z", r.car.p.z) || !num("car_qx", cq.x) || !num("car_qy", cq.y) || !num("car_qz", cq.z) ||
            !num("car_qw", cq.w) || !num("mic_x", r.mic.p.x) || !num("mic_y", r.mic.p.y) || !num("mic_z", r.mic.p.z) ||
            !num("mic_qx", mq.x) || !num("mic_qy", mq.y) || !num("mic_qz", mq.z) || !num("mic_qw", mq.w) ||
            !num("cut_id", cut) || !num("seek_id", seek))
            return false;
        int rc = col["role"];
        if (rc >= (int)f.size() || !ParseRole(f[rc], r.role)) {
            err = "camera track line " + std::to_string(lineNo) + ": role must be driver, backseat, bonnet, bumper, exterior or unknown ('" +
                  (rc < (int)f.size() ? f[rc] : std::string()) + "')";
            return false;
        }
        for (const Quat* q : {&cq, &mq})
            if (std::fabs(q->Norm() - 1.0) > 1e-3) {
                err = "camera track line " + std::to_string(lineNo) + ": " + (q == &cq ? "car" : "mic") + " rotation is not a unit quaternion";
                return false;
            }
        if (cut < 0 || seek < 0 || cut != std::floor(cut) || seek != std::floor(seek)) {
            err = "camera track line " + std::to_string(lineNo) + ": cut_id and seek_id must be non-negative integers";
            return false;
        }
        if (!rows_.empty() && r.audio < rows_.back().audio) {
            err = "camera track line " + std::to_string(lineNo) + ": audio_s decreases (" + std::to_string(r.audio) + " after " +
                  std::to_string(rows_.back().audio) + ")";
            return false;
        }
        r.car.q = cq.Normalized(); r.mic.q = mq.Normalized();
        r.cut = (uint32_t)cut; r.seek = (uint32_t)seek;
        if (col.count("paused")) {
            double value;
            if (!num("paused", value)) return false;
            if (value != 0 && value != 1) {
                err = "camera track line " + std::to_string(lineNo) + ": paused must be 0 or 1";
                return false;
            }
            r.recordedPause = (int)value;
        }
        auto g = col.find("ground_z");
        if (g != col.end() && g->second < (int)f.size() && !f[g->second].empty()) {
            if (!num("ground_z", r.groundZ)) return false;
            r.ground = true;
        }
        auto mm = col.find("mic_from_mount");
        if (mm != col.end() && mm->second < (int)f.size() && !f[mm->second].empty()) {
            double v = 0;
            if (!num("mic_from_mount", v)) return false;
            r.micFromMount = v != 0;
        }
        auto roll = col.find("roll_valid");
        if (roll != col.end() && roll->second < (int)f.size() && !f[roll->second].empty()) {
            double value;
            if (!num("roll_valid", value)) return false;
            r.rollValid = value != 0;
        }
        rows_.push_back(r);
    }
    if (!header) { err = "camera track: no header"; return false; }
    if (rows_.empty()) { err = "camera track: no rows"; return false; }
    return true;
}

bool CameraTrack::Load(const std::wstring& path, std::string& err)
{
    std::ifstream f{std::filesystem::path(path)};
    if (!f) { err = "cannot open camera track"; return false; }
    std::stringstream ss;
    ss << f.rdbuf();
    return Parse(ss.str(), err);
}

CameraFrame CameraTrack::At(double t, uint32_t* seekId, int* recordedPause) const
{
    CameraFrame f;
    if (recordedPause) *recordedPause = -1;
    if (rows_.empty()) return f;
    // Last row at or before t.
    size_t j = 0;
    auto it = std::upper_bound(rows_.begin(), rows_.end(), t, [](double v, const CameraTrackRow& r) { return v < r.audio; });
    j = it == rows_.begin() ? 0 : (size_t)(it - rows_.begin()) - 1;
    const CameraTrackRow& a = rows_[j];
    f.valid = true;
    f.audioTime = t;
    f.captureTime = t;
    f.role = a.role;
    f.cutId = a.cut;
    f.groundValid = a.ground;
    f.groundZ = a.groundZ;
    f.micFromMount = a.micFromMount;
    f.rollValid = a.rollValid;
    f.car = a.car;
    f.mic = a.mic;
    f.simTime = a.sim;
    if (seekId) *seekId = a.seek;
    if (recordedPause) *recordedPause = a.recordedPause;
    if (t >= a.audio && j + 1 < rows_.size()) {
        const CameraTrackRow& b = rows_[j + 1];
        double span = b.audio - a.audio;
        double u = span > 0 ? std::min(std::max((t - a.audio) / span, 0.0), 1.0) : 0.0;
        // The car moves on across a cut (its pose is continuous), never across a seek; the mic only within a cut.
        if (b.seek == a.seek) {
            f.car = Lerp(a.car, b.car, u);
            if (b.cut == a.cut && b.role == a.role && b.micFromMount == a.micFromMount) f.mic = Lerp(a.mic, b.mic, u);
            if (a.sim >= 0 && b.sim >= a.sim) f.simTime = a.sim + (b.sim - a.sim) * u;
        }
    }
    return f;
}

double CameraTrack::NextEvent(double t0, double t1) const
{
    auto it = std::upper_bound(rows_.begin(), rows_.end(), t0,
                               [](double t, const CameraTrackRow& row) { return t < row.audio; });
    if (it == rows_.begin() && it != rows_.end()) ++it;
    for (; it != rows_.end() && it->audio <= t1; ++it) {
        const CameraTrackRow& a = *(it - 1);
        const CameraTrackRow& b = *it;
        if (b.role != a.role || b.cut != a.cut || b.seek != a.seek || b.recordedPause != a.recordedPause) return b.audio;
    }
    return -1;
}

// ---- PoseHistory ------------------------------------------------------------------------------------------------

void PoseHistory::Push(const CameraFrame& f)
{
    if (buf_.empty()) Init(2048);
    while (count_ > 0 && At(count_ - 1).audioTime > f.audioTime) --count_;   // a late correction replaces what came after
    if (count_ > 0 && At(count_ - 1).audioTime == f.audioTime && At(count_ - 1).cutId == f.cutId && At(count_ - 1).role == f.role) {
        At(count_ - 1) = f;
        return;
    }
    if (count_ == (int)buf_.size()) { head_ = (head_ + 1) % (int)buf_.size(); --count_; }
    At(count_) = f;
    ++count_;
}

int PoseHistory::Find(double t) const
{
    int lo = 0, hi = count_ - 1, ans = -1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (At(mid).audioTime <= t) { ans = mid; lo = mid + 1; }
        else hi = mid - 1;
    }
    return ans;
}

Pose PoseHistory::Car(double t) const
{
    if (count_ == 0) return Pose();
    int i = Find(t);
    if (i < 0) return At(0).car;
    if (i == count_ - 1) return At(i).car;
    const CameraFrame& a = At(i);
    const CameraFrame& b = At(i + 1);
    double span = b.audioTime - a.audioTime;
    return span > 0 ? Lerp(a.car, b.car, (t - a.audioTime) / span) : a.car;
}

Pose PoseHistory::Mic(double t, ListenerRole* role, uint32_t* cut, bool* fromMount) const
{
    if (fromMount) *fromMount = false;
    if (count_ == 0) { if (role) *role = ListenerRole::Unknown; if (cut) *cut = 0; return Pose(); }
    int i = std::max(Find(t), 0);
    const CameraFrame& a = At(i);
    if (fromMount) *fromMount = a.micFromMount;
    if (role) *role = a.role;
    if (cut) *cut = a.cutId;
    if (i + 1 < count_) {
        const CameraFrame& b = At(i + 1);
        double span = b.audioTime - a.audioTime;
        if (span > 0 && b.cutId == a.cutId && b.role == a.role && b.micFromMount == a.micFromMount && t >= a.audioTime)
            return Lerp(a.mic, b.mic, std::min((t - a.audioTime) / span, 1.0));
    }
    return a.mic;
}

void PoseHistory::Forget(double t)
{
    int i = Find(t);
    if (i <= 0) return;
    head_ = (head_ + i) % (int)buf_.size();
    count_ -= i;
}

// ---- ReplayFrameClock -------------------------------------------------------------------------------------------

double ReplayFrameClock::Stamp(double now, double simTime)
{
    double s = now;
    const double step = simTime - sim_;
    if (!have_ || !std::isfinite(simTime) || step < 0) {
        rate_ = 1;
        changedAt_ = now;
    } else if (step == 0) {
        if (now - changedAt_ <= kStillS) return stamp_;   // the same frame again
        rate_ = 1;
    } else {
        const double due = stamp_ + rate_ * step, err = now - due;
        if (std::fabs(err) > kLostS) rate_ = std::clamp((now - changedAt_) / step, 0.1, 10.0);   // a hitch, or slow motion
        else {
            s = due + kPhase * err;
            rate_ = std::clamp(rate_ + kRate * err / step, 0.1, 10.0);
        }
        changedAt_ = now;
    }
    have_ = std::isfinite(simTime);
    if (have_) sim_ = simTime;
    return stamp_ = std::max(s, stamp_ + 1e-4);
}

// ---- ReplayEstimator --------------------------------------------------------------------------------------------

void ReplayEstimator::Reset()
{
    uint32_t seek = est_.seekId;
    est_ = ReplayEstimate();
    est_.seekId = seek + 1;
    have_ = false;
    rpmRate_ = accel_ = thr_ = brk_ = clu_ = 0;
    for (float& r : wheelRatio_) r = 0;
    for (int i = 0; i < 4; ++i) { seen_[i] = moved_[i] = false; first_[i] = 0; }
    slot_ = -1;
}

void ReplayEstimator::Seek(const char* why)
{
    ++est_.seekId;
    est_.discontinuity = why;
    have_ = false;
    rpmRate_ = accel_ = brk_ = clu_ = 0;
    for (int i = 0; i < 4; ++i) { seen_[i] = moved_[i] = false; first_[i] = 0; }
}

// The replay speedometer follows the wheels. During lockup it can read zero while the
// car is still doing 100 km/h. Average body travel over several frames on the replay clock.
float ReplayEstimator::GroundSpeed(const ReplayRaw& raw, bool firstFrame)
{
    const bool positioned = raw.haveCarPosition && raw.carPosition.Finite() && raw.simTime >= 0;
    if (firstFrame || !positioned || (!speedHistory_.empty() && raw.simTime - speedHistory_.back().time > 0.3f))
        speedHistory_.clear();
    if (!positioned) return raw.speedKph;
    while (speedHistory_.size() > 1 && raw.simTime - speedHistory_[1].time >= 0.1f)
        speedHistory_.pop_front();
    if (speedHistory_.empty() || raw.simTime - speedHistory_.back().time >= 0.005f)
        speedHistory_.push_back({raw.simTime, raw.carPosition});
    const auto& first = speedHistory_.front();
    const auto& last = speedHistory_.back();
    const float elapsed = last.time - first.time;
    if (elapsed < 0.05f) return raw.speedKph;
    const double kph = (last.position - first.position).Norm() * 3.6 / elapsed;
    if (kph < 400) return (float)kph;
    speedHistory_.clear();  // repositioned on the road
    return raw.speedKph;
}

const ReplayEstimate& ReplayEstimator::Update(const ReplayRaw& raw)
{
    if (raw.carSlot != slot_) {
        if (slot_ != -1 || have_) Seek("car changed");
        slot_ = raw.carSlot;
    }
    if (have_) {
        if (raw.simTime < sim_ - 1e-4f) Seek("replay clock went back (seek)");
        else {
            double wall = raw.wall - changedAt_;
            if (raw.simTime - sim_ > 2.0 * wall + 0.5) Seek("replay clock jumped forward");
        }
    }
    const bool initFrame = !have_;   // after the seeks above: a seek makes this frame the first again
    const bool distinct = !have_ || raw.simTime != sim_ || raw.rpm != rpm_ || raw.speedKph != speed_;
    const float groundKph = GroundSpeed(raw, initFrame);
    float simDt = 0;   // replay time this frame moved on: the throttle smoothing runs on it, not on how often we polled
    if (!have_) {
        // The first frame after a load or a seek initialises: no derivatives, no gear edge, no inferred events.
        sim_ = raw.simTime; rpm_ = raw.rpm; speed_ = raw.speedKph;
        changedAt_ = raw.wall;
        thr_ = 0;
        have_ = true;
        est_.branch = "init";
    } else if (distinct) {
        float dt = raw.simTime - sim_;
        simDt = std::min(std::max(dt, 0.0f), 0.1f);
        if (dt > 1e-4f && dt < 0.5f) {
            float k = std::min(1.0f, dt / 0.1f);
            rpmRate_ += ((raw.rpm - rpm_) / dt - rpmRate_) * k;
            accel_ += ((groundKph - est_.speedKph) / 3.6f / dt - accel_) * k;
        } else if (dt >= 0.5f) {
            rpmRate_ = accel_ = 0;
        }
        // dt == 0 with changed values: the game moved the values without the clock (same frame time); no derivative
        sim_ = raw.simTime; rpm_ = raw.rpm; speed_ = raw.speedKph;
        changedAt_ = raw.wall;
    }
    const float stillFor = (float)(raw.wall - changedAt_);
    est_.paused = stillFor > pauseS;
    est_.fresh = stillFor < freshS;

    // Pedal evidence, per channel: established once it has moved since the reset.
    const float ped[4] = {raw.throttle, raw.clutch, raw.handbrake, raw.brake};
    for (int c = 0; c < 4 && raw.pedalsRead; ++c) {
        if (!(ped[c] >= 0 && ped[c] <= 1)) continue;
        if (!seen_[c]) { seen_[c] = true; first_[c] = ped[c]; }
        else if (ped[c] != first_[c]) moved_[c] = true;
    }

    // Throttle from the motion when the recorded pedal isn't established: coupled driving (engine speed matches the
    // road speed through the gear), clutch slip (engine well above it), neutral, and standing with the revs held.
    const float ms = groundKph / 3.6f;
    float coupledRpm = 0;
    if (raw.gear >= 2 && (size_t)(raw.gear - 2) < dt_.ratios.size())
        coupledRpm = ms / (2.0f * 3.14159265f * std::max(dt_.wheelRadius, 0.05f)) * 60.0f * dt_.ratios[raw.gear - 2] * dt_.finalDrive;
    const float rev = std::min(std::max(rpmRate_ / 3000.0f, 0.0f), 1.0f);
    const float held = std::min(std::max((raw.rpm - dt_.idleRpm * 1.25f) / 2500.0f, 0.0f), 1.0f);
    float target, conf;
    if (raw.gear == 1) { target = std::max(rev, held); conf = 0.4f; est_.branch = "neutral"; }
    else if (ms < 1.0f) { target = std::max(rev, held); conf = 0.4f; est_.branch = "standing"; }
    else if (coupledRpm > 0 && raw.rpm > 1.2f * coupledRpm + 300.0f) {
        target = std::max(rev, 0.6f); conf = 0.3f; est_.branch = "slip";
    } else {
        const float coast = 0.4f + 0.0005f * ms * ms;
        target = std::max({rev, std::min(std::max((accel_ + coast) / 2.5f, 0.0f), 1.0f), raw.rpm > dt_.limiterRpm - 150 ? 1.0f : 0.0f});
        conf = coupledRpm > 0 ? 0.6f : 0.4f;
        est_.branch = coupledRpm > 0 ? "coupled" : "estimated";
    }
    if (initFrame) { conf = 0; est_.branch = "init"; }   // the chain above always names a branch: this has to come after it
    if (distinct && simDt > 0)
        thr_ += (target - thr_) * std::min(1.0f, simDt / (target > thr_ ? 0.05f : 0.12f));
    // The brake pedal from the motion when it isn't recorded: deceleration beyond what coasting (engine braking, drag,
    // rolling) gives, off the throttle; a rough estimate, so its confidence stays low.
    if (distinct && simDt > 0) {
        const float coastDecel = 1.5f + 0.0006f * ms * ms;
        const float want = ms > 1.0f && thr_ < 0.3f ? std::min(std::max((-accel_ - coastDecel) / 8.0f, 0.0f), 1.0f) : 0.0f;
        brk_ += (want - brk_) * std::min(1.0f, simDt / 0.08f);
    }
    // RBR replays often leave the clutch channel at 0 throughout a stage. Infer disengagement when:
    //  (1) standing in gear with stationary wheels while the engine runs well above idle (launch / staging),
    //  (2) wheels locked while the body moves and the engine stays near/above idle instead of stalling, or
    //  (3) engine speed jumps well above the coupled wheel speed in that gear (clutch kick / H-pattern shift).
    if (!moved_[1] && !initFrame) {
        const float wheelMs = raw.speedKph / 3.6f;
        const int g = raw.gear - 2;
        float refWheelRpm = coupledRpm;
        if (g >= 0 && g < 10) {
            const float curThr = moved_[0] ? raw.throttle : thr_;
            const float curBrk = moved_[3] ? raw.brake : brk_;
            if (distinct && simDt > 0 && wheelMs > 7.0f && curThr > 0.15f && curBrk < 0.05f && std::fabs(rpmRate_) < 2000.0f && raw.rpm > 500.0f) {
                const float r = raw.rpm / wheelMs;
                wheelRatio_[g] = wheelRatio_[g] <= 0 ? r : std::min(r, wheelRatio_[g] * (1.0f + 0.01f * simDt));
            }
            if (wheelRatio_[g] > 0) refWheelRpm = wheelMs * wheelRatio_[g];
            else if ((size_t)g < dt_.ratios.size())
                refWheelRpm = wheelMs / (2.0f * 3.14159265f * std::max(dt_.wheelRadius, 0.05f)) * 60.0f * dt_.ratios[g] * dt_.finalDrive;
        }
        const bool standingRev = raw.gear >= 2 && raw.speedKph < 2.5f && groundKph < 2.5f && raw.rpm > dt_.idleRpm * 1.35f;
        const bool lockedIdling = raw.gear >= 2 && groundKph > 15.0f && raw.speedKph < 3.0f && raw.rpm > dt_.idleRpm * 0.55f;
        const float slipMargin = (g >= 0 && g < 10 && wheelRatio_[g] > 0) ? 1.25f : 1.35f;
        const bool slipping = raw.gear >= 2 && refWheelRpm > 200.0f && raw.rpm > slipMargin * refWheelRpm + 350.0f;
        const float wantClu = (standingRev || lockedIdling || slipping) ? 1.0f : 0.0f;
        if (distinct && simDt > 0)
            clu_ += (wantClu - clu_) * std::min(1.0f, simDt / (wantClu > clu_ ? 0.025f : 0.060f));
    } else {
        clu_ = 0.0f;
    }

    est_.rpm = raw.rpm;
    est_.speedKph = groundKph;
    est_.gear = raw.gear;
    if (raw.coolantC > -40 && raw.coolantC < 160) est_.coolantC = raw.coolantC;
    est_.throttle = moved_[0] ? raw.throttle : thr_;
    est_.throttleConf = moved_[0] ? 1.0f : conf;
    if (moved_[0]) est_.branch = "recorded";
    const bool useInferredClutch = !moved_[1] && !initFrame && clu_ >= 0.05f;
    est_.clutch = moved_[1] ? raw.clutch : (useInferredClutch ? clu_ : 0.0f);
    est_.clutchConf = moved_[1] ? 1.0f : (useInferredClutch ? 0.4f : 0.0f);
    est_.handbrake = moved_[2] ? raw.handbrake : 0.0f;
    est_.handbrakeConf = moved_[2] ? 1.0f : 0.0f;
    est_.brake = moved_[3] ? raw.brake : (initFrame ? 0.0f : brk_);
    est_.brakeConf = moved_[3] ? 1.0f : (initFrame ? 0.0f : 0.3f);
    return est_;
}

}
