#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace grababot {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct JointState {
    std::array<double, 6> angles_rad{};
    std::array<double, 6> velocities_rad_s{};
    double gripper_force_n{0.0};
    bool estop_active{false};
};

struct LaborTask {
    uint32_t task_id{0};
    std::string domain;
    Vec3 target_position;
    double max_force_n{25.0};
    uint32_t timeout_ms{5000};
};

class SafetyWatchdog {
public:
    explicit SafetyWatchdog(double max_reach_m = 1.85, double max_force_n = 150.0);
    bool validate_target(const Vec3& target, double requested_force_n) const;
    void trigger_estop();
    void reset_estop();
    bool is_estopped() const noexcept;

private:
    double max_reach_m_;
    double max_force_n_;
    bool estopped_{false};
};

class KinematicsEngine {
public:
    explicit KinematicsEngine(const std::array<double, 6>& link_lengths_m);
    bool solve_ik(const Vec3& target, JointState& out_state) const;
    Vec3 forward_kinematics(const JointState& state) const;

private:
    std::array<double, 6> links_;
};

} // namespace grababot
