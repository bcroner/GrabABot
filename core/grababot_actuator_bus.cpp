#include "grababot_actuator_bus.hpp"
#include "grababot_bridge.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace grababot {

ActuatorBus::ActuatorBus() {
    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
}

ActuatorBus::~ActuatorBus() {
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
}

void ActuatorBus::register_node(ActuatorEndpoint endpoint) {
    nodes_.push_back(std::move(endpoint));
}

void ActuatorBus::register_default_6dof_fleet(const std::string& ipv4, uint16_t base_port) {
    nodes_.clear();
    for (uint16_t i = 0; i < 6; ++i) {
        nodes_.push_back(ActuatorEndpoint{i, ipv4, static_cast<uint16_t>(base_port + i), 30.0f});
    }
}

std::size_t ActuatorBus::broadcast_joint_state(const JointState& state) {
    if (sock_fd_ < 0 || nodes_.empty()) return 0;

    ++seq_;
    std::size_t sent_count = 0;

    for (const auto& node : nodes_) {
        if (node.node_id >= state.angles_rad.size()) continue;

        ActuatorCommandFrame frame{};
        frame.node_id = node.node_id;
        frame.flags = state.estop_active ? 0x0001u : 0x0002u;
        frame.seq = seq_;
        frame.target_angle_rad = state.estop_active ? 0.0f : static_cast<float>(state.angles_rad[node.node_id]);
        frame.target_velocity_rad_s = state.estop_active ? 0.0f : static_cast<float>(state.velocities_rad_s[node.node_id]);
        frame.max_torque_nm = node.max_torque_nm;
        frame.crc32 = compute_crc32(&frame, sizeof(ActuatorCommandFrame) - sizeof(uint32_t));

        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_port = htons(node.port);
        if (::inet_pton(AF_INET, node.ipv4.c_str(), &dst.sin_addr) != 1) continue;

        const ssize_t sent = ::sendto(
            sock_fd_, &frame, sizeof(frame), 0, reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
        if (sent == static_cast<ssize_t>(sizeof(ActuatorCommandFrame))) {
            ++sent_count;
        }
    }
    return sent_count;
}

} // namespace grababot
