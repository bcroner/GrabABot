#pragma once

#include "grababot_kernel.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace grababot {

struct TrajectoryWaypoint {
    double time_s{0.0};
    JointState state{};
};

class SCurveProfiler {
public:
    explicit SCurveProfiler(double max_vel_rad_s = 1.8, double max_acc_rad_s2 = 4.5);

    std::vector<TrajectoryWaypoint> generate_joint_trajectory(
        const JointState& start,
        const JointState& goal,
        double dt_s = 0.01) const;

private:
    double max_vel_;
    double max_acc_;
};

} // namespace grababot
