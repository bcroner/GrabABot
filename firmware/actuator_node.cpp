#include <algorithm>
#include <cstdint>

namespace grababot::firmware {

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

} // namespace grababot::firmware
