#pragma once
// One motor or gripper node. Portable C++ with no operating system, heap or exceptions, so the same
// file runs on an ESP32 or RISC-V board and in the simulator. A board supplies only three things:
// the sensor readings, a PWM output with a brake, and a way to pass 48-byte frames (CAN-FD or UDP).

#include <cstddef>
#include <cstdint>

namespace grababot::firmware {

constexpr uint32_t kNodeMagic = 0x47424E44;  // "GBND"
constexpr uint8_t kNodeVersion = 1;

enum class Mode : uint8_t { Brake = 0, Position = 1, Grip = 2, Open = 3 };

enum Fault : uint32_t {
    kFaultNone = 0,
    kFaultOverheat = 1u << 0,
    kFaultEncoder = 1u << 1,
    kFaultOverload = 1u << 2,
    kFaultLimit = 1u << 3,
    kFaultJump = 1u << 4,      // told to jump somewhere far from where the joint is
};

#pragma pack(push, 1)
struct SetpointFrame {         // kernel to node
    uint32_t magic{kNodeMagic};
    uint8_t version{kNodeVersion};
    uint8_t node{0};
    uint8_t mode{0};
    uint8_t clear_faults{0};
    uint32_t boot_id{0};       // must match the node's own, so frames recorded before a restart do nothing
    uint64_t seq{0};           // must rise
    float position{0};         // rad
    float velocity{0};         // rad/s
    float force{0};            // N, grip mode only
    uint32_t reserved[3]{};
    uint32_t crc{0};
};
struct FeedbackFrame {         // node to kernel
    uint32_t magic{kNodeMagic};
    uint8_t version{kNodeVersion};
    uint8_t node{0};
    uint8_t mode{0};           // what the node is really doing: Brake if it stopped itself
    uint8_t reserved{0};
    uint32_t boot_id{0};
    uint64_t seq{0};           // last setpoint accepted
    float position{0};         // rad, or jaw opening in metres
    float velocity{0};
    float load{0};             // N m, or grip force in N
    float contact{0};          // N at the tool, gripper node only
    float temperature_c{0};
    uint32_t faults{0};
    uint32_t crc{0};
};
#pragma pack(pop)
static_assert(sizeof(SetpointFrame) == 48 && sizeof(FeedbackFrame) == 48, "both must be a legal CAN-FD length");

uint32_t crc32(const void* data, std::size_t length) noexcept;
void seal(SetpointFrame& f) noexcept;
void seal(FeedbackFrame& f) noexcept;
bool intact(const SetpointFrame& f) noexcept;
bool intact(const FeedbackFrame& f) noexcept;

struct PidState {
    float kp{20.0f};
    float ki{40.0f};
    float kd{1.0f};
    float integral{0.0f};
};

// PWM from position error, measured velocity and planned velocity. Output is -1..1.
// The integral only grows while the output is not saturated, and new targets cause no derivative kick.
float step_pid(PidState& pid, float target, float measured, float target_vel, float measured_vel, float feedforward, float dt_s, float max_pwm);

struct NodeConfig {
    uint8_t id{0};
    bool gripper{false};
    float min_pos{-3.2f}, max_pos{3.2f};
    float max_load{200.0f};            // N m, or N for the gripper
    float max_temp_c{75.0f};
    float max_jump{0.20f};             // rad between a setpoint and the measured position
    float setpoint_timeout_s{0.10f};
    float velocity_feedforward{0.10f};
    float grip_full_scale_n{150.0f};   // force at full PWM
    float max_pwm{1.0f};
};

struct Sensors {
    float position{0}, velocity{0}, load{0}, contact{0}, temperature_c{25};
    bool encoder_ok{true};
};
struct Output { float pwm{0}; bool brake{true}; };

class ActuatorNode {
public:
    ActuatorNode(const NodeConfig& cfg, uint32_t boot_id) : cfg_(cfg), boot_id_(boot_id) {}
    bool on_setpoint(const SetpointFrame& f) noexcept;    // false: frame ignored
    Output step(const Sensors& s, float dt_s) noexcept;   // call at 1 kHz
    FeedbackFrame feedback() const noexcept;

private:
    NodeConfig cfg_;
    uint32_t boot_id_;
    SetpointFrame sp_{};
    Sensors last_{};
    PidState pid_{};
    float since_setpoint_{1e9f}, grip_integral_{0.0f};
    uint32_t faults_{0};
    uint64_t seq_{0};
    Mode doing_{Mode::Brake};
};

} // namespace grababot::firmware
