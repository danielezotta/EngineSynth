// Camera and replay input of the synth: who is listening, from where, and what the engine is doing during a replay.
// Pure code (no Win32, no game memory): the plugin reads RBR's memory and hands the raw numbers in here, the tester
// reads its camera fixtures here, and src\test\CameraTest.cpp checks both against synthetic frames.
//
// Frames: right-handed, Z-up world (RBR's), metres. An orientation is a unit quaternion (x, y, z, w) that maps the local
// forward / left / up axes into the world. The car's local frame is the synth's vehicle frame (x forward, y left,
// z up), its origin on the centre line at the driver's longitudinal station, z = 0 the nominal road under it.
#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace es {

// Who is listening. The cockpit is the driver's ears, backseat / bonnet / bumper are microphones on the car, and every
// other camera (chase, orbit, bird's eye, roadside, trackside replay cameras) is an exterior receiver whose pose
// decides what it hears. Unknown: no camera information; the caller's interior mix decides.
enum class ListenerRole : int { Unknown = 0, Driver, Backseat, Bonnet, Bumper, Exterior };
const char* RoleName(ListenerRole r);
bool ParseRole(const std::string& s, ListenerRole& r);
inline bool IsCabinRole(ListenerRole r) { return r == ListenerRole::Driver || r == ListenerRole::Backseat; }

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
    double Dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 Cross(const Vec3& o) const { return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x}; }
    double Norm() const { return std::sqrt(Dot(*this)); }
    bool Finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z); }
};

struct Quat {
    double x = 0, y = 0, z = 0, w = 1;
    double Norm() const { return std::sqrt(x * x + y * y + z * z + w * w); }
    bool Finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(w); }
    Quat Normalized() const;
    Quat Conj() const { return {-x, -y, -z, w}; }
    Quat operator*(const Quat& o) const;
    Vec3 Rotate(const Vec3& v) const;          // local -> world
    Vec3 Unrotate(const Vec3& v) const { return Conj().Rotate(v); }   // world -> local
    Vec3 Forward() const { return Rotate({1, 0, 0}); }
    Vec3 Left() const { return Rotate({0, 1, 0}); }
    Vec3 Up() const { return Rotate({0, 0, 1}); }
    // From the local axes' world directions (orthonormal, right-handed: forward x left = up).
    static Quat FromAxes(const Vec3& fwd, const Vec3& left, const Vec3& up);
    static Quat Yaw(double rad) { return {0, 0, std::sin(0.5 * rad), std::cos(0.5 * rad)}; }
};
// Shortest-arc spherical interpolation, t in 0..1.
Quat Slerp(Quat a, Quat b, double t);

struct Pose {
    Vec3 p;
    Quat q;
    Vec3 ToWorld(const Vec3& local) const { return p + q.Rotate(local); }
    Vec3 ToLocal(const Vec3& world) const { return q.Unrotate(world - p); }
};
Pose Lerp(const Pose& a, const Pose& b, double t);

// One camera observation. An absent frame (valid false) keeps the caller-compatible listener (EngineInput's listener*
// fields and the interior mix).
struct CameraFrame {
    bool valid = false;
    double audioTime = -1;      // s on the synth's audio clock (sample 0 of the playback segment = 0); < 0: the engine
                                // bridges captureTime to its clock at the first frame of a segment
    double captureTime = 0;     // s, the caller's monotonic clock when the pose was read
    double simTime = -1;        // replay clock, may repeat or jump; < 0 unknown
    ListenerRole role = ListenerRole::Unknown;
    Pose car, mic;              // world poses of the car's frame and of the receiver
    bool rollValid = true;      // false: the mic orientation was rebuilt from its look axis and a reference up direction
    bool micFromMount = false;  // the receiver is the preset's mount for the role (driver's head, backseat / bonnet /
                                // bumper mic, the chase mount for Exterior), riding with the car: mic pose ignored
    uint32_t cutId = 0;         // camera cut generation: a change is a cut, even to the same place
    bool groundValid = false;   // a validated road plane at z = groundZ (world) under the car
    double groundZ = 0;
};

// Gear numbering as RBR's (0 reverse, 1 neutral, 2.. = 1st..): a flat upshift is a forward change between driving gears.
inline bool IsForwardUpshift(int oldGear, int newGear) { return oldGear >= 2 && newGear > oldGear; }

// ---- RBR camera acquisition, pure part -------------------------------------------------------------------------

// RBR camera type -> listener role. 5 cockpit (driver's ears), 6 backseat, 3 bumper, 4 bonnet; every other valid id
// (chase 1/2/11, roadside 7, bird's eye 9, spin 10, replay trackside cameras) hears from its own pose. -1 (none) is
// Unknown. Type 1 can be a trackside camera in a replay: no distance is inferred from the id.
ListenerRole RoleForCameraType(int type);

// RSF can leave type 1 selected when switching between trackside and helmet views in a replay.
class ReplayCameraRole {
public:
    ListenerRole Update(double now, int type, bool replay, const Pose& car, const Pose* mic);

private:
    Vec3 candidate_;
    double candidateSince_ = -1;
    double outsideSince_ = -1;
    double lastPoseAt_ = -1;
    bool helmet_ = false;
};

// A 3x3 rotation as RBR keeps it (rows of three floats) and which row (and sign) is which local axis.
struct RowAxis { int row; float sign; };
// Validates rows as a rotation (finite, unit length within tol, pairwise orthogonal within tol, right-handed: fwd x left
// along up) and builds the quaternion. why: what failed.
bool PoseFromRows(const float rows[9], RowAxis fwd, RowAxis left, RowAxis up, Quat& q, std::string* why = nullptr, float tol = 0.05f);
// A camera whose up / left rows are not verified: its orientation from the look axis and a reference up direction (roll unknown).
// False when look is not a unit vector or is parallel to up.
bool OrientationFromLook(const Vec3& look, const Vec3& referenceUp, Quat& q);
// Fallback while only the camera look row is verified. Exterior cameras are independent of car bank.
bool CameraOrientationFromLook(ListenerRole role, const Vec3& look, const Vec3& carUp, Quat& q);

// Camera cuts from what the worker polls: a change of camera type or role, or a jump of the camera's world position that its
// recent motion does not explain. A single missing read holds the last pose up to holdS; after that the receiver goes
// to the fallback (Update returns false). The cut generation increments on every confirmed cut.
class CutDetector {
public:
    double holdS = 0.1;
    double jumpM = 3.0;         // displacement over the prediction that counts as a cut (plus kSpeedShare of the speed x dt)
    void Reset() { *this = CutDetector(); }
    // valid: this poll read a pose. Returns whether a pose is available (fresh or held); out: the pose to use.
    bool Update(double now, int cameraType, bool valid, const Pose& mic, Pose& out,
                ListenerRole role = ListenerRole::Unknown);
    uint32_t Generation() const { return gen_; }
    const char* LastReason() const { return reason_; }

private:
    static constexpr double kSpeedShare = 0.5;
    bool have_ = false;
    int type_ = -1000;
    ListenerRole role_ = ListenerRole::Unknown;
    double at_ = 0;
    Pose last_;
    Vec3 vel_;
    uint32_t gen_ = 0;
    const char* reason_ = "none";
};

// ---- Camera fixtures (tester --camera-track) --------------------------------------------------------------------

// CSV with the header
//   audio_s,sim_s,role,car_x,car_y,car_z,car_qx,car_qy,car_qz,car_qw,mic_x,mic_y,mic_z,mic_qx,mic_qy,mic_qz,mic_qw,cut_id,seek_id
// (any column order; extra columns ignored; optional ground_z and mic_from_mount: 1 = the preset's mount for the role,
// the mic pose ignored). audio_s must not decrease; sim_s may repeat or jump.
// Poses interpolate between rows; role, cut and seek take effect at their row's time and nothing interpolates across
// a cut (mic) or a seek (car and mic).
struct CameraTrackRow {
    int recordedPause = -1;    // -1 when the recording predates the paused column
    double audio = 0, sim = -1;
    ListenerRole role = ListenerRole::Unknown;
    Pose car, mic;
    uint32_t cut = 0, seek = 0;
    bool ground = false;
    double groundZ = 0;
    bool micFromMount = false;
    bool rollValid = true;
};

class CameraTrack {
public:
    // False with err naming the row (1 = the header) and the problem.
    bool Parse(const std::string& text, std::string& err);
    bool Load(const std::wstring& path, std::string& err);
    const std::vector<CameraTrackRow>& Rows() const { return rows_; }
    bool Empty() const { return rows_.empty(); }
    // The frame at audio time t (s); seekId: the seek generation in force.
    CameraFrame At(double t, uint32_t* seekId = nullptr, int* recordedPause = nullptr) const;
    // The first event (role, cut or seek change) strictly after t0 and at or before t1, or -1.
    double NextEvent(double t0, double t1) const;
    // The text the track was parsed from.
    const std::string& Source() const { return text_; }

private:
    std::vector<CameraTrackRow> rows_;
    std::string text_;
};

// ---- Bounded pose history (the engine's) --------------------------------------------------------------------------

// Timestamped frames on the audio clock, oldest first, fixed capacity (no allocation after Init). Car poses
// interpolate across cuts (the car did not jump), never across a seek (Clear on a seek). The mic interpolates only
// within one cut generation and role.
class PoseHistory {
public:
    void Init(int capacity) { buf_.assign(capacity > 1 ? capacity : 2, CameraFrame()); Clear(); }
    void Clear() { head_ = 0; count_ = 0; }
    int Count() const { return count_; }
    bool Empty() const { return count_ == 0; }
    // Appends f (audioTime >= the last one's, else it replaces the newer entries: a late correction). The same time
    // and cut again is the same game frame read again: it replaces the entry (the game may have finished it since).
    void Push(const CameraFrame& f);
    const CameraFrame& Newest() const { return At(count_ - 1); }
    const CameraFrame& Oldest() const { return At(0); }
    // Interpolated car pose at t (held at the ends).
    Pose Car(double t) const;
    // Receiver at t: interpolated within the cut segment in force at t; role / cut of that segment.
    Pose Mic(double t, ListenerRole* role = nullptr, uint32_t* cut = nullptr, bool* fromMount = nullptr) const;
    // Drops frames older than t, keeping one at or before it.
    void Forget(double t);

private:
    const CameraFrame& At(int i) const { return buf_[(head_ + i) % buf_.size()]; }
    CameraFrame& At(int i) { return buf_[(head_ + i) % buf_.size()]; }
    int Find(double t) const;   // last index with audioTime <= t, -1 if none
    std::vector<CameraFrame> buf_;
    int head_ = 0, count_ = 0;
};

// ---- Replay input estimation ------------------------------------------------------------------------------------

// What the plugin reads from RBR's memory in a replay, once per worker poll (raw: the same game frame may come twice).
struct ReplayRaw {
    Vec3 carPosition;           // world metres at the replay frame
    bool haveCarPosition = false;
    double wall = 0;            // s, monotonic wall clock of the poll
    float simTime = 0;          // the replay's race clock
    float rpm = 0, speedKph = 0, coolantC = 85;
    int gear = 1;
    bool pedalsRead = false;    // the pedal block below was readable and in range
    float throttle = 0, brake = 0, handbrake = 0, clutch = 0;
    int carSlot = -1;
};

// Drivetrain the estimator needs to tell coupled driving from slip and neutral (from the preset).
struct Drivetrain {
    std::vector<float> ratios = {2.92f, 2.05f, 1.60f, 1.30f, 1.08f};   // per forward gear
    float finalDrive = 4.5f, wheelRadius = 0.32f, idleRpm = 1000, limiterRpm = 7500;
};

struct ReplayEstimate {
    float rpm = 0, speedKph = 0, coolantC = 85;
    int gear = 1;
    float throttle = 0, clutch = 0, handbrake = 0, brake = 0;
    float throttleConf = 0, clutchConf = 0, handbrakeConf = 0, brakeConf = 0;   // 1 recorded, < 1 estimated, 0 unknown
    bool fresh = false;         // a new replay frame within freshS of wall time
    bool paused = false;        // the replay clock stands still
    uint32_t seekId = 0;        // increments on a seek or a discontinuity
    const char* branch = "init";   // which estimator branch made the throttle: recorded, coupled, slip, neutral, standing
    const char* discontinuity = "none";
};

// One raw frame at a time; derivatives only from distinct replay timestamps (the same game frame polled ten times
// is one sample). A backwards replay clock is a seek; a forward jump much larger than the wall time that passed is a
// discontinuity (also a new seek generation). A replay clock that stands still for pauseS of wall time is a pause.
// Pedal channels are taken once each has been seen to move since the last reset (load, car change, seek); a held value
// is fine after that; an untouched one stays unknown and the throttle falls back to the coast / acceleration estimate.
// RBR's game modes that decide the engine's input.
constexpr int kGameModePaused = 2, kGameModeReplay = 8;
// Whether the replay's own car state should drive the engine this poll. Telemetry freshness has no say on purpose: the
// last live NGP packet can still look fresh in replay mode and must not supply the previous drive's rpm or pedals. A
// replay paused from the game's pause menu stays the replay; a drive paused the same way stays live.
inline bool ReplayInputWanted(int gameMode, bool replayInputNow)
{
    return gameMode == kGameModeReplay || (replayInputNow && gameMode == kGameModePaused);
}

// When a replay's reading happened, on the caller's clock. The game draws a replay at its frame rate (60 Hz with VSync)
// and the worker reads it ~180 times a second: stamped with the reading's own time, each frame came as a hold and then
// a ramp within one read, so rpm climbed in stairs and the car's position (Doppler) moved in jerks. The replay clock
// says how far apart two frames really are: a frame is placed that much after the last one, held to the wall clock by a
// slow correction that also follows a slow-motion replay. The same frame read again keeps its stamp. A clock that
// stands still (pause: the camera may still move), a seek or a hitch falls back to the reading's time. Never goes back.
class ReplayFrameClock {
public:
    void Reset() { have_ = false; }                       // the next frame starts from its reading; stamps stay in order
    double Stamp(double now, double simTime);

private:
    static constexpr double kStillS = 0.05, kLostS = 0.06, kPhase = 0.1, kRate = 0.005;
    bool have_ = false;
    double sim_ = 0, stamp_ = -1, changedAt_ = 0, rate_ = 1;   // rate_: s of wall per s of replay
};

class ReplayEstimator {
public:
    double freshS = 0.25, pauseS = 0.25;
    void Reset();               // replay loaded or car changed: no evidence, no history
    void SetDrivetrain(const Drivetrain& d) { dt_ = d; }
    const ReplayEstimate& Update(const ReplayRaw& raw);
    const ReplayEstimate& Last() const { return est_; }

private:
    void Seek(const char* why);
    float GroundSpeed(const ReplayRaw& raw, bool firstFrame);
    struct PositionSample { float time; Vec3 position; };
    std::deque<PositionSample> speedHistory_;
    Drivetrain dt_;
    ReplayEstimate est_;
    bool have_ = false;         // a frame since the last reset / seek
    float sim_ = 0, rpm_ = 0, speed_ = 0;
    double changedAt_ = 0;
    float rpmRate_ = 0, accel_ = 0, thr_ = 0, brk_ = 0, clu_ = 0;
    float wheelRatio_[10] = {}; // learned rpm per m/s of wheel speed per forward gear (RBR setups can vary final drive)
    bool seen_[4] = {}, moved_[4] = {};   // throttle, clutch, handbrake, brake
    float first_[4] = {};
    int slot_ = -1;
};

}
