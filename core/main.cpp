#include "grababot_kernel.hpp"
#include <iomanip>
#include <iostream>

int main() {
    grababot::SafetyWatchdog watchdog(1.80, 120.0);
    grababot::KinematicsEngine ik({0.25, 0.65, 0.55, 0.20, 0.10, 0.08});

    grababot::LaborTask task{1001, "precision_assembly", {0.75, 0.35, 0.60}, 18.5, 2500};

    if (!watchdog.validate_target(task.target_position, task.max_force_n)) {
        std::cerr << "[SAFETY] Target rejected by hardware envelope.\n";
        return 1;
    }

    grababot::JointState solved{};
    if (!ik.solve_ik(task.target_position, solved)) {
        std::cerr << "[IK] Unreachable workspace coordinate.\n";
        return 1;
    }

    const auto verified = ik.forward_kinematics(solved);
    std::cout << "[GrabABot Kernel] Task #" << task.task_id << " (" << task.domain << ") solved.\n"
              << std::fixed << std::setprecision(4)
              << "  Joints (rad): [" << solved.angles_rad[0] << ", " << solved.angles_rad[1]
              << ", " << solved.angles_rad[2] << "]\n"
              << "  FK Check (m): (" << verified.x << ", " << verified.y << ", " << verified.z << ")\n";
    return 0;
}
