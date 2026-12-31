#pragma once

#include "grababot_kernel.hpp"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace grababot {

constexpr uint32_t kActuatorMagic = 0x47424143; // "GBAC"
constexpr uint16_t kDefaultActuatorBasePort = 5600;

#pragma pack(push, 1)
struct ActuatorCommandFrame {
    uint32_t magic{kActuatorMagic};
    uint16_t node_id{0};
    uint16_t flags{0}; // bit 0: estop, bit 1: hold_position
    uint32_t seq{0};
    float target_angle_rad{0.0f};
    float target_velocity_rad_s{0.0f};
    float max_torque_nm{0.0f};
    uint32_t crc32{0};
};
#pragma pack(pop)

static_assert(sizeof(ActuatorCommandFrame) == 28, "ActuatorCommandFrame must be 28 bytes");

struct ActuatorEndpoint {
    uint16_t node_id{0};
    std::string ipv4{"127.0.0.1"};
    uint16_t port{kDefaultActuatorBasePort};
    float max_torque_nm{25.0f};
};

class ActuatorBus {
public:
    ActuatorBus();
    ~ActuatorBus();

    ActuatorBus(const ActuatorBus&) = delete;
    ActuatorBus& operator=(const ActuatorBus&) = delete;

    void register_node(ActuatorEndpoint endpoint);
    void register_default_6dof_fleet(const std::string& ipv4 = "127.0.0.1", uint16_t base_port = kDefaultActuatorBasePort);
    std::size_t broadcast_joint_state(const JointState& state);
    std::size_t node_count() const noexcept { return nodes_.size(); }

private:
    int sock_fd_{-1};
    uint32_t seq_{0};
    std::vector<ActuatorEndpoint> nodes_;
};

} // namespace grababot
