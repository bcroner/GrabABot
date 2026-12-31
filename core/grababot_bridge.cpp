#include "grababot_bridge.hpp"

#include <arpa/inet.h>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace grababot {

namespace {
uint64_t now_ns() noexcept {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
}
} // namespace

uint32_t compute_crc32(const void* data, std::size_t length) noexcept {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

UdpKernelBridge::UdpKernelBridge(
    SafetyWatchdog& watchdog,
    KinematicsEngine& kinematics,
    ActuatorBus& actuator_bus,
    SCurveProfiler& profiler,
    std::string archive_dir)
    : watchdog_(watchdog),
      kinematics_(kinematics),
      actuator_bus_(actuator_bus),
      profiler_(profiler),
      archive_dir_(std::move(archive_dir)) {
    std::error_code ec;
    std::filesystem::create_directories(archive_dir_, ec);
}

UdpKernelBridge::~UdpKernelBridge() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

std::string UdpKernelBridge::archive_path_for(uint32_t task_id) const {
    return archive_dir_ + "/routine_" + std::to_string(task_id) + ".bdb";
}

bool UdpKernelBridge::bind_port(uint16_t port) {
    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) return false;

    int reuse = 1;
    ::setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);

    if (::bind(sock_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
        return false;
    }

    socklen_t len = sizeof(addr);
    if (::getsockname(sock_fd_, reinterpret_cast<sockaddr*>(&addr), &len) == 0) {
        bound_port_ = ntohs(addr.sin_port);
    }
    return true;
}

TelemetryFrame UdpKernelBridge::process_command(const CommandFrame& cmd) {
    TelemetryFrame rsp{};
    rsp.seq = cmd.seq;
    rsp.task_id = cmd.task_id;
    rsp.kernel_timestamp_ns = now_ns();

    const uint32_t expected_crc = compute_crc32(&cmd, sizeof(CommandFrame) - sizeof(uint32_t));
    if (cmd.magic != kWireMagic || cmd.version != kWireVersion || cmd.crc32 != expected_crc) {
        rsp.status_flags = static_cast<uint32_t>(StatusFlag::InvalidPacket);
        rsp.crc32 = compute_crc32(&rsp, sizeof(TelemetryFrame) - sizeof(uint32_t));
        return rsp;
    }

    const auto op = static_cast<CommandOp>(cmd.op);
    if (op == CommandOp::TriggerEstop) {
        watchdog_.trigger_estop();
        current_state_.estop_active = true;
        actuator_bus_.broadcast_joint_state(current_state_);
    } else if (op == CommandOp::ResetEstop) {
        watchdog_.reset_estop();
        current_state_.estop_active = false;
        actuator_bus_.broadcast_joint_state(current_state_);
    } else if (op == CommandOp::Shutdown) {
        running_ = false;
    } else if (op == CommandOp::ReplayArchive) {
        uint32_t archived_id = 0;
        std::vector<TrajectoryWaypoint> replayed;
        if (watchdog_.is_estopped() ||
            !BdbMotionArchive::load_trajectory(archive_path_for(cmd.task_id), archived_id, replayed) ||
            replayed.empty()) {
            rsp.status_flags |= static_cast<uint32_t>(StatusFlag::ArchiveError);
        } else {
            for (const auto& wp : replayed) {
                current_state_ = wp.state;
                actuator_bus_.broadcast_joint_state(current_state_);
            }
        }
    } else if (op == CommandOp::MoveTarget) {
        const Vec3 target{cmd.target_x, cmd.target_y, cmd.target_z};
        if (!watchdog_.validate_target(target, cmd.max_force_n)) {
            rsp.status_flags |= static_cast<uint32_t>(StatusFlag::SafetyRejected);
        } else {
            JointState goal = current_state_;
            if (!kinematics_.solve_ik(target, goal)) {
                rsp.status_flags |= static_cast<uint32_t>(StatusFlag::IkUnreachable);
            } else {
                goal.gripper_force_n = cmd.max_force_n;
                const auto trajectory = profiler_.generate_joint_trajectory(current_state_, goal, 0.02);
                for (const auto& wp : trajectory) {
                    current_state_ = wp.state;
                    actuator_bus_.broadcast_joint_state(current_state_);
                }
                BdbMotionArchive::save_trajectory(archive_path_for(cmd.task_id), cmd.task_id, trajectory);
            }
        }
    }

    if (watchdog_.is_estopped()) {
        rsp.status_flags |= static_cast<uint32_t>(StatusFlag::EstopLatched);
    }

    for (std::size_t i = 0; i < 6; ++i) {
        rsp.joints_rad[i] = current_state_.angles_rad[i];
    }
    const Vec3 fk = kinematics_.forward_kinematics(current_state_);
    rsp.fk_x = fk.x;
    rsp.fk_y = fk.y;
    rsp.fk_z = fk.z;
    rsp.crc32 = compute_crc32(&rsp, sizeof(TelemetryFrame) - sizeof(uint32_t));
    return rsp;
}

bool UdpKernelBridge::step_once(int timeout_ms) {
    if (sock_fd_ < 0) return false;

    pollfd pfd{};
    pfd.fd = sock_fd_;
    pfd.events = POLLIN;
    const int ready = ::poll(&pfd, 1, timeout_ms);
    if (ready <= 0 || !(pfd.revents & POLLIN)) {
        return false;
    }

    CommandFrame cmd{};
    sockaddr_in peer{};
    socklen_t peer_len = sizeof(peer);
    const ssize_t n = ::recvfrom(
        sock_fd_, &cmd, sizeof(cmd), 0, reinterpret_cast<sockaddr*>(&peer), &peer_len);
    if (n != static_cast<ssize_t>(sizeof(CommandFrame))) {
        return false;
    }

    const TelemetryFrame rsp = process_command(cmd);
    ::sendto(sock_fd_, &rsp, sizeof(rsp), 0, reinterpret_cast<const sockaddr*>(&peer), peer_len);
    return true;
}

void UdpKernelBridge::run_loop() {
    running_ = true;
    std::cout << "[GrabABot Bridge] Listening on UDP port " << bound_port_
              << " | 6-DOF Actuator Bus active (" << actuator_bus_.node_count() << " nodes)\n";
    while (running_) {
        step_once(50);
    }
    std::cout << "[GrabABot Bridge] Clean shutdown complete.\n";
}

} // namespace grababot
