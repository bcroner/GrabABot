#pragma once
// Arm model, safety limits and motion planning. No I/O and no allocation in the control path.
//
// Joints: 0 base yaw, 1 shoulder, 2 elbow, 3 forearm roll, 4 wrist pitch, 5 tool roll.
// Angles are radians. Shoulder, elbow and wrist pitch are positive upward.
// Positions are metres from the centre of the base at floor level, and refer to the TOOL TIP.

#include <array>
#include <cstdint>

namespace grababot {

constexpr std::size_t kJoints = 6;
using Joints = std::array<double, kJoints>;
using Mat3 = std::array<std::array<double, 3>, 3>;

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// Tool direction: yaw about vertical, pitch up from level (-pi/2 points straight down), roll about the tool.
struct Pose {
    Vec3 position{};
    double yaw{0.0};
    double pitch{0.0};
    double roll{0.0};
};

struct JointState {
    Joints angles_rad{};
    Joints velocities_rad_s{};
};

// Placeholders until a real arm is chosen and a hazard analysis sets them.
struct ArmLimits {
    Joints min_rad{-2.97, -0.80, -2.62, -3.15, -2.10, -3.15};
    Joints max_rad{2.97, 2.70, 2.62, 3.15, 2.10, 3.15};
    Joints max_vel{1.0, 0.8, 1.0, 2.0, 2.0, 2.5};
    Joints max_acc{2.0, 1.6, 2.0, 5.0, 5.0, 6.0};
    double max_reach_m{1.80};
    double max_force_n{120.0};
    double max_tool_speed{0.50};   // m/s
    double floor_z{-0.15};         // no part of the arm goes below this
    double column_radius{0.14};    // the wrist and tool stay out of the robot's own column
};

class SafetyWatchdog {
public:
    explicit SafetyWatchdog(double max_reach_m = 1.80, double max_force_n = 120.0, double floor_z = -0.15);
    // False for anything that is not a finite number, not only for values out of range.
    bool validate_target(const Vec3& target, double requested_force_n) const;
    void trigger_estop();
    void reset_estop();
    bool is_estopped() const noexcept;

private:
    double max_reach_m_;
    double max_force_n_;
    double floor_z_;
    bool estopped_{false};
};

class KinematicsEngine {
public:
    explicit KinematicsEngine(const Joints& link_lengths_m, const ArmLimits& limits = {});
    // Full position and orientation. Of the arm shapes that reach the pose inside the joint
    // limits, picks the one quickest to reach from `state`. Leaves `state` alone on failure.
    bool solve_ik(const Pose& target, JointState& state) const;
    // Position only: tool level, pointing away from the base.
    bool solve_ik(const Vec3& target, JointState& state) const;
    Vec3 forward_kinematics(const JointState& state) const { return tool_pose(state.angles_rad).position; }
    Pose tool_pose(const Joints& q) const;
    Vec3 elbow(const Joints& q) const;
    Vec3 wrist(const Joints& q) const;
    bool within_limits(const Joints& q) const;
    // Floor, own column and reach, for every point along the arm.
    bool pose_is_clear(const Joints& q) const;
    const ArmLimits& limits() const noexcept { return limits_; }

private:
    Mat3 rotation(const Joints& q) const;
    double base_, upper_, forearm_, tool_;
    ArmLimits limits_;
};

// Moves every joint along a straight line in joint space, starting and finishing together,
// with a trapezoidal speed profile. The whole path is checked before it is accepted.
class Trajectory {
public:
    enum class Result { Ok, BadInput, OutsideLimits, PathBlocked };
    Result plan(const KinematicsEngine& arm, const Joints& from, const Joints& to, double max_tool_speed);
    // Advances by dt seconds. `stopping` brakes along the same path, so it never leaves checked space.
    void advance(double dt, bool stopping);
    bool finished() const noexcept { return s_ >= 1.0; }
    bool at_rest() const noexcept { return v_ <= 0.0; }
    double progress() const noexcept { return s_; }
    double duration_s() const noexcept;
    Joints position() const noexcept;
    Joints velocity() const noexcept;

private:
    Joints from_{}, delta_{};
    double s_{1.0}, v_{0.0}, vmax_{0.0}, acc_{0.0};
};

} // namespace grababot
