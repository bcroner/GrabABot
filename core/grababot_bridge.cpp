#include "grababot_bridge.hpp"

#include <arpa/inet.h>
#include <bit>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace grababot {

static_assert(std::endian::native == std::endian::little, "frames are sent as they sit in memory");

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
    if (sock_fd_ >= 0) ::close(sock_fd_);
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
    addr.sin_port = htons(port);
    if (sock_fd_ >= 0 || ::inet_pton(AF_INET, address.c_str(), &addr.sin_addr) != 1) return false;
    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) return false;
    // No SO_REUSEADDR: on UDP it would let a second program share the port and take commands.
    socklen_t len = sizeof(addr);
    if (::bind(sock_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::getsockname(sock_fd_, reinterpret_cast<sockaddr*>(&addr), &len) != 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
        return false;
    }
    bound_port_ = ntohs(addr.sin_port);
    return true;
}

TelemetryFrame UdpKernelBridge::process_command(const CommandFrame& cmd) {
    const auto op = static_cast<CommandOp>(cmd.op);
    uint32_t refused = 0;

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
            case CommandOp::Grip: refused = arm_.grip(cmd.task_id, cmd.force_n); break;
            case CommandOp::Open: refused = arm_.open_gripper(cmd.task_id); break;
            case CommandOp::Stop: refused = arm_.stop(); break;
            case CommandOp::ResetEstop: refused = arm_.reset(); break;
            case CommandOp::Shutdown: running_ = 0; break;
            default: refused = kBadRequest;
        }
    }

    TelemetryFrame t{};
    t.op = cmd.op;
    t.session = session_;
    t.seq = cmd.seq;
    t.last_seq = last_seq_;
    t.task_id = arm_.task_id();
    t.status_flags = arm_.status() | refused;
    for (std::size_t i = 0; i < kJoints; ++i) t.joints_rad[i] = arm_.measured()[i];
    const Pose p = kinematics_.tool_pose(arm_.measured());
    t.tool[0] = p.position.x; t.tool[1] = p.position.y; t.tool[2] = p.position.z;
    t.yaw = p.yaw; t.pitch = p.pitch; t.roll = p.roll;
    t.grip_force_n = arm_.grip_force_n();
    t.jaw_opening_m = arm_.jaw_opening_m();
    t.contact_n = arm_.contact_n();
    t.hottest_c = arm_.hottest_c();
    t.progress = arm_.progress();
    t.kernel_timestamp_ns = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch() / std::chrono::nanoseconds(1));
    key_.tag(&t, sizeof(t) - 16, t.tag);
    return t;
}

void UdpKernelBridge::answer_waiting_packets() {
    uint8_t buf[256];                       // larger than a frame, so an oversized datagram is not mistaken for one
    for (int n = 0; n < 32; ++n) {          // bounded, so a flood cannot hold up the control loop
        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        const ssize_t got = ::recvfrom(sock_fd_, buf, sizeof(buf), MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (got < 0) return;
        CommandFrame cmd;
        if (got != static_cast<ssize_t>(sizeof(cmd))) continue;
        std::memcpy(&cmd, buf, sizeof(cmd));
        // Silence for anything unsigned: a stranger learns nothing and cannot use the kernel to flood others.
        if (cmd.magic != kWireMagic || cmd.version != kWireVersion || !key_.check(&cmd, sizeof(cmd) - 16, cmd.tag)) continue;
        const TelemetryFrame rsp = process_command(cmd);
        (void)::sendto(sock_fd_, &rsp, sizeof(rsp), 0, reinterpret_cast<const sockaddr*>(&peer), peer_len);
    }
}

void UdpKernelBridge::run_loop(double period_s) {
    running_ = true;
    using clock = std::chrono::steady_clock;
    std::cout << "[GrabABot Bridge] Listening on UDP port " << bound_port_
              << " | 6-DOF Actuator Bus active (" << actuator_bus_.node_count() << " nodes)\n";
    const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(period_s));
    auto last = clock::now();
    auto next = last + period;
    while (running_) {
        const auto wait = std::chrono::ceil<std::chrono::milliseconds>(next - clock::now()).count();
        pollfd pfd{sock_fd_, POLLIN, 0};
        if (wait > 0 && ::poll(&pfd, 1, static_cast<int>(wait)) > 0) answer_waiting_packets();
        const auto now = clock::now();
        if (now < next) continue;
        arm_.tick(std::chrono::duration<double>(now - last).count());
        last = now;
        next = std::max(next + period, now);
    }
    arm_.brake_now();
    std::cout << "[GrabABot] Brakes on, stopped." << std::endl;
}

} // namespace grababot
