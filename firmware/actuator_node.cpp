#include "actuator_node.hpp"

#include <algorithm>
#include <cmath>

namespace grababot::firmware {

constexpr uint32_t kActuatorMagic = 0x47424143; // "GBAC"

#pragma pack(push, 1)
struct ActuatorCommandFrame {
    uint32_t magic;
    uint16_t node_id;
    uint16_t flags;
    uint32_t seq;
    float target_angle_rad;
    float target_velocity_rad_s;
    float max_torque_nm;
    uint32_t crc32;
};
#pragma pack(pop)

struct PidState {
    float kp{1.8f};
    float ki{0.05f};
    float kd{0.12f};
    float integral{0.0f};
    float prev_error{0.0f};
};

uint32_t crc32(const void* data, std::size_t length) noexcept {
    const auto* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    while (length--) {
        crc ^= *p++;
        for (int bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
    }
    return ~crc;
}

namespace {
template <class F> void seal_frame(F& f) noexcept { f.crc = crc32(&f, sizeof(F) - 4); }
template <class F> bool frame_ok(const F& f) noexcept {
    return f.magic == kNodeMagic && f.version == kNodeVersion && f.crc == crc32(&f, sizeof(F) - 4);
}
} // namespace
void seal(SetpointFrame& f) noexcept { seal_frame(f); }
void seal(FeedbackFrame& f) noexcept { seal_frame(f); }
bool intact(const SetpointFrame& f) noexcept { return frame_ok(f); }
bool intact(const FeedbackFrame& f) noexcept { return frame_ok(f); }

float step_pid(PidState& pid, float target, float measured, float target_vel, float measured_vel, float feedforward, float dt_s, float max_pwm) {
    const float error = target - measured;
    const float base = pid.kp * error + pid.kd * (target_vel - measured_vel) + feedforward;
    const float grown = pid.integral + pid.ki * error * dt_s;
    const float out = base + grown;
    if (std::fabs(out) < max_pwm || std::fabs(grown) < std::fabs(pid.integral)) pid.integral = std::clamp(grown, -max_pwm, max_pwm);
    return std::clamp(base + pid.integral, -max_pwm, max_pwm);
}

bool ActuatorNode::on_setpoint(const SetpointFrame& f) noexcept {
    if (!intact(f) || f.node != cfg_.id || f.boot_id != boot_id_ || f.seq <= seq_) return false;
    const auto mode = static_cast<Mode>(f.mode);
    const bool allowed = mode == Mode::Brake || (cfg_.gripper ? mode == Mode::Grip || mode == Mode::Open : mode == Mode::Position);
    if (!allowed || !std::isfinite(f.position) || !std::isfinite(f.velocity) || !std::isfinite(f.force) || f.force < 0.0f) return false;
    sp_ = f;
    seq_ = f.seq;
    since_setpoint_ = 0.0f;
    if (f.clear_faults) faults_ = 0;           // step() raises it again at once if the cause is still there
    return true;
}

Output ActuatorNode::step(const Sensors& s, float dt_s) noexcept {
    last_ = s;
    since_setpoint_ += dt_s;

    const bool readable = s.encoder_ok && std::isfinite(s.position) && std::isfinite(s.velocity) && std::isfinite(s.load) && std::isfinite(s.contact);
    if (!readable) faults_ |= kFaultEncoder;
    if (!(s.temperature_c < cfg_.max_temp_c)) faults_ |= kFaultOverheat;    // also true for a dead sensor reading NaN
    if (readable && std::fabs(s.load) > cfg_.max_load) faults_ |= kFaultOverload;
    const auto mode = static_cast<Mode>(sp_.mode);
    if (readable && mode == Mode::Position) {
        if (sp_.position < cfg_.min_pos || sp_.position > cfg_.max_pos) faults_ |= kFaultLimit;
        if (std::fabs(sp_.position - s.position) > cfg_.max_jump) faults_ |= kFaultJump;
    }

    // A gripper keeps its last grip if the kernel goes quiet, because letting go would drop the load.
    // It stops on a fault like any other node, and its brake holds the jaw where it is.
    const bool quiet = since_setpoint_ > cfg_.setpoint_timeout_s && !(cfg_.gripper && mode == Mode::Grip);
    if (faults_ || quiet || mode == Mode::Brake) {
        doing_ = Mode::Brake;
        pid_.integral = grip_integral_ = 0.0f;
        return {0.0f, true};
    }

    doing_ = mode;
    if (mode == Mode::Position) {
        return {step_pid(pid_, sp_.position, s.position, sp_.velocity, s.velocity, cfg_.velocity_feedforward * sp_.velocity, dt_s, cfg_.max_pwm), false};
    }
    if (mode == Mode::Open) {
        grip_integral_ = 0.0f;
        return {s.position < cfg_.max_pos ? -0.5f * cfg_.max_pwm : 0.0f, false};
    }
    // Grip: closing at the PWM that gives the wanted force, so a light grip also closes gently.
    const float wanted = sp_.force / cfg_.grip_full_scale_n;
    if (s.load > 0.2f) grip_integral_ = std::clamp(grip_integral_ + 2.0f * (sp_.force - s.load) / cfg_.grip_full_scale_n * dt_s, -0.3f * wanted, 0.3f * wanted);
    else grip_integral_ = 0.0f;
    return {std::clamp(wanted + grip_integral_, 0.0f, cfg_.max_pwm), false};
}

FeedbackFrame ActuatorNode::feedback() const noexcept {
    FeedbackFrame f;
    f.node = cfg_.id;
    f.mode = static_cast<uint8_t>(doing_);
    f.boot_id = boot_id_;
    f.seq = seq_;
    f.position = last_.position;
    f.velocity = last_.velocity;
    f.load = last_.load;
    f.contact = last_.contact;
    f.temperature_c = last_.temperature_c;
    f.faults = faults_;
    seal(f);
    return f;
}

float execute_actuator_frame(PidState& pid, const ActuatorCommandFrame& frame, float measured_rad, float dt_s) {
    if (frame.magic != kActuatorMagic || (frame.flags & 0x0001u) != 0) {
        pid.integral = 0.0f;
        return 0.0f;
    }
    return step_pid(pid, frame.target_angle_rad, measured_rad, dt_s, frame.max_torque_nm);
}

} // namespace grababot::firmware
