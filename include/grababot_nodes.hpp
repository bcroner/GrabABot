#pragma once
// How the kernel reaches its seven nodes (six joints and a gripper): simulated in-process, or over UDP.

#include "../firmware/actuator_node.hpp"
#include "grababot_auth.hpp"
#include "grababot_kernel.hpp"

#include <array>
#include <cstdint>
#include <netinet/in.h>
#include <string>
#include <vector>

namespace grababot {

constexpr std::size_t kNodes = kJoints + 1;
constexpr std::size_t kGripper = kJoints;
constexpr uint16_t kDefaultNodePort = 5600;
constexpr double kJawOpen = 0.10;       // m
using Setpoints = std::array<firmware::SetpointFrame, kNodes>;

firmware::NodeConfig node_config(std::size_t node, const ArmLimits& limits = {});
uint32_t random_u32();

class NodeBus {
public:
    virtual ~NodeBus() = default;
    // Sends one setpoint to every node and collects whatever feedback has arrived. dt is the time since the last call.
    virtual void exchange(const Setpoints& out, double dt) = 0;
    const firmware::FeedbackFrame& feedback(std::size_t node) const { return fb_[node]; }
    double age_s(std::size_t node) const { return age_[node]; }

protected:
    std::array<firmware::FeedbackFrame, kNodes> fb_{};
    std::array<double, kNodes> age_{1e9, 1e9, 1e9, 1e9, 1e9, 1e9, 1e9};
};

// A motor, its load and its sensors. Invented numbers: it exercises the software, it does not predict a real arm.
class SimMotor {
public:
    void configure(std::size_t node, double start);
    void step(const firmware::Output& out, double dt);
    firmware::Sensors sensors() const;
    // Fault injection
    double object_width{0.05};          // gripper: size of whatever is between the jaws, 0 for nothing
    double contact_n{0.0};
    double temperature_c{30.0};
    bool encoder_ok{true};
    bool jammed{false};

private:
    bool gripper_{false};
    double pos_{0}, vel_{0}, force_{0}, sag_{0}, load_{0};
};

class SimBus : public NodeBus {
public:
    explicit SimBus(const Joints& start);
    void exchange(const Setpoints& out, double dt) override;
    std::array<SimMotor, kNodes> motor;
    std::array<bool, kNodes> connected;
    void reboot(std::size_t node);

private:
    std::vector<firmware::ActuatorNode> node_;
};

// Node i listens on base_port + i. Every datagram is a 48-byte frame and a 16-byte tag.
class UdpNodeBus : public NodeBus {
public:
    UdpNodeBus(const std::string& host, uint16_t base_port, HmacKey key);
    ~UdpNodeBus() override;
    UdpNodeBus(const UdpNodeBus&) = delete;
    UdpNodeBus& operator=(const UdpNodeBus&) = delete;
    bool ok() const noexcept { return fd_ >= 0; }
    void exchange(const Setpoints& out, double dt) override;

private:
    HmacKey key_;
    int fd_{-1};
    std::array<sockaddr_in, kNodes> addr_{};
};

} // namespace grababot
