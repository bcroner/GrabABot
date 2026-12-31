#include "grababot_trajectory.hpp"
#include <algorithm>
#include <cmath>

namespace grababot {

namespace {
// C2-continuous minimum-jerk quintic polynomial s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
double quintic_pos(double tau) noexcept {
    const double t2 = tau * tau;
    const double t3 = t2 * tau;
    return t3 * (10.0 + tau * (-15.0 + 6.0 * tau));
}

// Derivative ds/dtau = 30*tau^2 - 60*tau^3 + 30*tau^4
double quintic_vel(double tau) noexcept {
    const double t2 = tau * tau;
    return 30.0 * t2 * (1.0 - 2.0 * tau + t2);
}
} // namespace

SCurveProfiler::SCurveProfiler(double max_vel_rad_s, double max_acc_rad_s2)
    : max_vel_(max_vel_rad_s), max_acc_(max_acc_rad_s2) {}

std::vector<TrajectoryWaypoint> SCurveProfiler::generate_joint_trajectory(
    const JointState& start,
    const JointState& goal,
    double dt_s) const {
    double max_delta = 0.0;
    for (std::size_t i = 0; i < 6; ++i) {
        max_delta = std::max(max_delta, std::abs(goal.angles_rad[i] - start.angles_rad[i]));
    }

    if (max_delta < 1e-6 || dt_s <= 0.0) {
        return {TrajectoryWaypoint{0.0, goal}};
    }

    // Peak velocity of quintic profile is 1.875 * delta / T; peak accel is 5.7735 * delta / T^2
    const double t_vel = (1.875 * max_delta) / max_vel_;
    const double t_acc = std::sqrt((5.7735 * max_delta) / max_acc_);
    const double duration = std::max({t_vel, t_acc, dt_s});

    const std::size_t steps = static_cast<std::size_t>(std::ceil(duration / dt_s));
    std::vector<TrajectoryWaypoint> path;
    path.reserve(steps + 1);

    for (std::size_t k = 0; k <= steps; ++k) {
        const double t = std::min(static_cast<double>(k) * dt_s, duration);
        const double tau = t / duration;
        const double s = quintic_pos(tau);
        const double ds = quintic_vel(tau) / duration;

        TrajectoryWaypoint wp{};
        wp.time_s = t;
        wp.state.gripper_force_n = start.gripper_force_n + s * (goal.gripper_force_n - start.gripper_force_n);
        wp.state.estop_active = goal.estop_active;

        for (std::size_t j = 0; j < 6; ++j) {
            const double delta = goal.angles_rad[j] - start.angles_rad[j];
            wp.state.angles_rad[j] = start.angles_rad[j] + s * delta;
            wp.state.velocities_rad_s[j] = ds * delta;
        }
        path.push_back(wp);
    }
    return path;
}

} // namespace grababot
