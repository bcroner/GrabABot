#include "grababot_kernel.hpp"
#include <algorithm>
#include <cmath>

namespace grababot {

namespace {
constexpr double kPi = 3.14159265358979323846;

double wrap(double a) { return std::remainder(a, 2.0 * kPi); }
bool finite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
bool finite(const Joints& q) { return std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); }); }

Mat3 mul(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k) r[i][j] += a[i][k] * b[k][j];
    return r;
}
Mat3 transpose(const Mat3& a) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r[i][j] = a[j][i];
    return r;
}
Mat3 rot_x(double a) { const double c = std::cos(a), s = std::sin(a); return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}}; }
Mat3 rot_z(double a) { const double c = std::cos(a), s = std::sin(a); return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}}; }
Mat3 rot_up(double a) { const double c = std::cos(a), s = std::sin(a); return {{{c, 0, -s}, {0, 1, 0}, {s, 0, c}}}; }  // lifts +x toward +z

double distance(const Vec3& a, const Vec3& b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
} // namespace

SafetyWatchdog::SafetyWatchdog(double max_reach_m, double max_force_n, double floor_z)
    : max_reach_m_(max_reach_m), max_force_n_(max_force_n), floor_z_(floor_z) {}

bool SafetyWatchdog::validate_target(const Vec3& target, double requested_force_n) const {
    if (estopped_ || !finite(target) || !std::isfinite(requested_force_n)) return false;
    return std::hypot(target.x, target.y, target.z) <= max_reach_m_ && target.z >= floor_z_ &&
           requested_force_n >= 0.0 && requested_force_n <= max_force_n_;
}

void SafetyWatchdog::trigger_estop() { estopped_ = true; }
void SafetyWatchdog::reset_estop() { estopped_ = false; }
bool SafetyWatchdog::is_estopped() const noexcept { return estopped_; }

KinematicsEngine::KinematicsEngine(const Joints& l, const ArmLimits& limits)
    : base_(l[0]), upper_(l[1]), forearm_(l[2] + l[3]), tool_(l[4] + l[5]), limits_(limits) {}

bool KinematicsEngine::within_limits(const Joints& q) const {
    for (std::size_t i = 0; i < kJoints; ++i)
        if (!(q[i] >= limits_.min_rad[i] && q[i] <= limits_.max_rad[i])) return false;
    return true;
}

Vec3 KinematicsEngine::elbow(const Joints& q) const {
    const double r = upper_ * std::cos(q[1]);
    return {r * std::cos(q[0]), r * std::sin(q[0]), base_ + upper_ * std::sin(q[1])};
}

Vec3 KinematicsEngine::wrist(const Joints& q) const {
    const double r = upper_ * std::cos(q[1]) + forearm_ * std::cos(q[1] + q[2]);
    return {r * std::cos(q[0]), r * std::sin(q[0]),
            base_ + upper_ * std::sin(q[1]) + forearm_ * std::sin(q[1] + q[2])};
}

Mat3 KinematicsEngine::rotation(const Joints& q) const {
    return mul(mul(rot_z(q[0]), rot_up(q[1] + q[2])), mul(mul(rot_x(q[3]), rot_up(q[4])), rot_x(q[5])));
}

Pose KinematicsEngine::tool_pose(const Joints& q) const {
    const Vec3 w = wrist(q);
    const Mat3 m = rotation(q);
    Pose p;
    p.position = {w.x + tool_ * m[0][0], w.y + tool_ * m[1][0], w.z + tool_ * m[2][0]};
    p.pitch = std::atan2(m[2][0], std::hypot(m[0][0], m[1][0]));
    if (std::hypot(m[0][0], m[1][0]) > 1e-9) {
        p.yaw = std::atan2(m[1][0], m[0][0]);
        p.roll = std::atan2(m[2][1], m[2][2]);
    } else {                                   // straight up or down: only yaw and roll together mean anything
        p.yaw = std::atan2(-m[0][1], m[1][1]);
    }
    return p;
}

bool KinematicsEngine::pose_is_clear(const Joints& q) const {
    const Vec3 e = elbow(q), w = wrist(q), t = tool_pose(q).position;
    for (const Vec3& p : {e, w, t})
        if (!(p.z >= limits_.floor_z) || std::hypot(p.x, p.y, p.z) > limits_.max_reach_m) return false;
    // Points along the forearm and tool, against the column the arm stands on.
    for (int i = 0; i <= 8; ++i) {
        const double f = i / 8.0;
        const Vec3 a{e.x + f * (w.x - e.x), e.y + f * (w.y - e.y), e.z + f * (w.z - e.z)};
        const Vec3 b{w.x + f * (t.x - w.x), w.y + f * (t.y - w.y), w.z + f * (t.z - w.z)};
        for (const Vec3& p : {a, b})
            if (p.z < base_ && std::hypot(p.x, p.y) < limits_.column_radius) return false;
    }
    return true;
}

bool KinematicsEngine::solve_ik(const Vec3& target, JointState& state) const {
    if (!finite(target)) return false;
    return solve_ik(Pose{target, std::atan2(target.y, target.x), 0.0, 0.0}, state);
}

bool KinematicsEngine::solve_ik(const Pose& target, JointState& state) const {
    const Vec3& p = target.position;
    if (!finite(p) || !std::isfinite(target.yaw) || !std::isfinite(target.pitch) || !std::isfinite(target.roll) ||
        !finite(state.angles_rad))
        return false;

    const Mat3 want = mul(mul(rot_z(target.yaw), rot_up(target.pitch)), rot_x(target.roll));
    const Vec3 w{p.x - tool_ * want[0][0], p.y - tool_ * want[1][0], p.z - tool_ * want[2][0]};
    const double r = std::hypot(w.x, w.y), z = w.z - base_, d = std::hypot(r, z);
    if (d > upper_ + forearm_ || d < std::abs(upper_ - forearm_) || d < 1e-9) return false;

    const double yaw = r > 1e-6 ? std::atan2(w.y, w.x) : state.angles_rad[0];
    const double bend = std::acos(std::clamp((d * d - upper_ * upper_ - forearm_ * forearm_) / (2.0 * upper_ * forearm_), -1.0, 1.0));

    bool found = false;
    double best = 0.0;
    Joints best_q{};
    for (int shape = 0; shape < 4; ++shape) {
        const double q2 = shape & 1 ? bend : -bend;          // elbow above or below
        const bool over = shape & 2;                         // facing away and reaching back over the shoulder
        Joints q{};
        q[0] = over ? wrap(yaw + kPi) : yaw;
        q[2] = q2;
        q[1] = wrap(std::atan2(z, over ? -r : r) - std::atan2(forearm_ * std::sin(q2), upper_ + forearm_ * std::cos(q2)));
        const Mat3 m = mul(transpose(mul(rot_z(q[0]), rot_up(q[1] + q[2]))), want);   // = rot_x(q3) rot_up(q4) rot_x(q5)
        const double s4 = std::hypot(m[1][0], m[2][0]);
        for (const double sign : {1.0, -1.0}) {              // wrist flipped or not
            q[4] = std::atan2(sign * s4, m[0][0]);
            if (s4 > 1e-7) {
                q[3] = std::atan2(-sign * m[1][0], sign * m[2][0]);
                q[5] = std::atan2(-sign * m[0][1], -sign * m[0][2]);
            } else {                                         // forearm and tool in line: any split of the roll works
                q[3] = 0.0;
                q[5] = std::atan2(m[2][1], m[1][1]);
            }
            if (!within_limits(q) || !pose_is_clear(q)) continue;
            double cost = 0.0;
            for (std::size_t i = 0; i < kJoints; ++i)
                cost = std::max(cost, std::abs(q[i] - state.angles_rad[i]) / limits_.max_vel[i]);
            if (!found || cost < best) { found = true; best = cost; best_q = q; }
        }
    }
    if (found) state.angles_rad = best_q;
    return found;
}

Trajectory::Result Trajectory::plan(const KinematicsEngine& arm, const Joints& from, const Joints& to, double max_tool_speed) {
    if (!finite(from) || !finite(to) || !(max_tool_speed > 0.0) || !std::isfinite(max_tool_speed)) return Result::BadInput;
    if (!arm.within_limits(to)) return Result::OutsideLimits;
    const ArmLimits& lim = arm.limits();
    const double tool_speed = std::min(max_tool_speed, lim.max_tool_speed);

    Joints delta{};
    double biggest = 0.0, v = 1e9, a = 1e9;
    for (std::size_t i = 0; i < kJoints; ++i) {
        delta[i] = to[i] - from[i];
        const double m = std::abs(delta[i]);
        biggest = std::max(biggest, m);
        if (m > 1e-9) { v = std::min(v, lim.max_vel[i] / m); a = std::min(a, lim.max_acc[i] / m); }
    }
    if (biggest < 1e-9) { from_ = to; delta_ = {}; s_ = 1.0; v_ = 0.0; return Result::Ok; }

    // Check about every 1.5 degrees, and cap the speed of the fastest point on the arm.
    const int n = std::max(16, static_cast<int>(std::ceil(biggest / 0.025)));
    Vec3 pe = arm.elbow(from), pw = arm.wrist(from), pt = arm.tool_pose(from).position;
    for (int k = 1; k <= n; ++k) {
        Joints q{};
        for (std::size_t i = 0; i < kJoints; ++i) q[i] = from[i] + delta[i] * k / n;
        if (!arm.pose_is_clear(q)) return Result::PathBlocked;
        const Vec3 e = arm.elbow(q), w = arm.wrist(q), t = arm.tool_pose(q).position;
        const double fastest = std::max({distance(e, pe), distance(w, pw), distance(t, pt)}) * n;   // metres per unit of s
        if (fastest > 1e-9) v = std::min(v, tool_speed / fastest);
        pe = e; pw = w; pt = t;
    }
    from_ = from; delta_ = delta; vmax_ = v; acc_ = a; s_ = 0.0; v_ = 0.0;
    return Result::Ok;
}

void Trajectory::advance(double dt, bool stopping) {
    if (s_ >= 1.0 || !(dt > 0.0)) return;
    double next = v_ + acc_ * dt;
    if (stopping) next = v_ - acc_ * dt;
    else {
        // Fastest speed from which it can still stop exactly at the end.
        const double left = 1.0 - s_;
        const double room = dt * dt / 4.0 - v_ * dt / acc_ + 2.0 * left / acc_;
        next = std::min({next, vmax_, acc_ * (std::sqrt(std::max(0.0, room)) - dt / 2.0)});
    }
    next = std::max(0.0, next);
    s_ += 0.5 * (v_ + next) * dt;
    v_ = next;
    if (!stopping && 1.0 - s_ < 1e-10) { s_ = 1.0; v_ = 0.0; }
    if (s_ > 1.0) { s_ = 1.0; v_ = 0.0; }
}

double Trajectory::duration_s() const noexcept {
    if (acc_ <= 0.0) return 0.0;
    const double ramp = vmax_ / acc_;
    return vmax_ * ramp >= 1.0 ? 2.0 * std::sqrt(1.0 / acc_) : ramp + 1.0 / vmax_;
}

Joints Trajectory::position() const noexcept {
    Joints q{};
    for (std::size_t i = 0; i < kJoints; ++i) q[i] = from_[i] + delta_[i] * s_;
    return q;
}

Joints Trajectory::velocity() const noexcept {
    Joints q{};
    for (std::size_t i = 0; i < kJoints; ++i) q[i] = delta_[i] * v_;
    return q;
}

} // namespace grababot
