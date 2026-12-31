#include <algorithm>
#include <cstdint>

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

float step_pid(PidState& pid, float setpoint, float measured, float dt_s, float max_pwm) {
    const float error = setpoint - measured;
    pid.integral = std::clamp(pid.integral + error * dt_s, -10.0f, 10.0f);
    const float derivative = (dt_s > 0.0f) ? (error - pid.prev_error) / dt_s : 0.0f;
    pid.prev_error = error;
    const float out = pid.kp * error + pid.ki * pid.integral + pid.kd * derivative;
    return std::clamp(out, -max_pwm, max_pwm);
}

float execute_actuator_frame(PidState& pid, const ActuatorCommandFrame& frame, float measured_rad, float dt_s) {
    if (frame.magic != kActuatorMagic || (frame.flags & 0x0001u) != 0) {
        pid.integral = 0.0f;
        return 0.0f;
    }
    return step_pid(pid, frame.target_angle_rad, measured_rad, dt_s, frame.max_torque_nm);
}

} // namespace grababot::firmware
