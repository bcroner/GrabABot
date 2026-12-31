#include "grababot_kernel.hpp"
#include <algorithm>
#include <cmath>

namespace grababot {

SafetyWatchdog::SafetyWatchdog(double max_reach_m, double max_force_n)
    : max_reach_m_(max_reach_m), max_force_n_(max_force_n) {}

bool SafetyWatchdog::validate_target(const Vec3& target, double requested_force_n) const {
    if (estopped_) return false;
    const double dist = std::sqrt(target.x * target.x + target.y * target.y + target.z * target.z);
    if (dist > max_reach_m_ || target.z < -0.15) return false;
    if (requested_force_n < 0.0 || requested_force_n > max_force_n_) return false;
    return true;
}

void SafetyWatchdog::trigger_estop() { estopped_ = true; }
void SafetyWatchdog::reset_estop() { estopped_ = false; }
bool SafetyWatchdog::is_estopped() const noexcept { return estopped_; }

KinematicsEngine::KinematicsEngine(const std::array<double, 6>& link_lengths_m)
    : links_(link_lengths_m) {}

bool KinematicsEngine::solve_ik(const Vec3& target, JointState& out_state) const {
    const double r_xy = std::hypot(target.x, target.y);
    const double l1 = links_[1];
    const double l2 = links_[2] + links_[3];
    const double z_adj = target.z - links_[0];
    const double d = std::hypot(r_xy, z_adj);

    if (d > (l1 + l2) || d < std::abs(l1 - l2)) {
        return false;
    }

    out_state.angles_rad[0] = std::atan2(target.y, target.x);
    const double cos_q2 = std::clamp((d * d - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -1.0, 1.0);
    out_state.angles_rad[2] = std::acos(cos_q2);
    const double k1 = l1 + l2 * std::cos(out_state.angles_rad[2]);
    const double k2 = l2 * std::sin(out_state.angles_rad[2]);
    out_state.angles_rad[1] = std::atan2(z_adj, r_xy) - std::atan2(k2, k1);
    out_state.angles_rad[3] = 0.0;
    out_state.angles_rad[4] = -(out_state.angles_rad[1] + out_state.angles_rad[2]);
    out_state.angles_rad[5] = out_state.angles_rad[0];
    return true;
}

Vec3 KinematicsEngine::forward_kinematics(const JointState& state) const {
    const double l1 = links_[1];
    const double l2 = links_[2] + links_[3];
    const double r = l1 * std::cos(state.angles_rad[1]) +
                     l2 * std::cos(state.angles_rad[1] + state.angles_rad[2]);
    const double z = links_[0] + l1 * std::sin(state.angles_rad[1]) +
                     l2 * std::sin(state.angles_rad[1] + state.angles_rad[2]);
    return Vec3{r * std::cos(state.angles_rad[0]), r * std::sin(state.angles_rad[0]), z};
}

} // namespace grababot
