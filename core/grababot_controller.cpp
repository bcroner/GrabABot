#include "grababot_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace grababot {

using firmware::Mode;

ArmController::ArmController(SafetyWatchdog& watchdog, const KinematicsEngine& arm, NodeBus& bus, ControllerConfig cfg)
    : watchdog_(watchdog), arm_(arm), bus_(bus), cfg_(cfg), contact_limit_(cfg.default_contact_n) {}

double ArmController::hottest_c() const {
    double t = -1e9;
    for (std::size_t i = 0; i < kNodes; ++i) t = std::max(t, static_cast<double>(bus_.feedback(i).temperature_c));
    return t;
}

uint32_t ArmController::status() const {
    uint32_t f = stops_;
    if (watchdog_.is_estopped()) f |= kEstopLatched;
    if (!ready_ || clearing_) f |= kNotReady;
    if (moving_) f |= kMoving;
    if (jaw_ == Mode::Grip && jaw_opening_m() > 0.002 && grip_force_n() >= 0.8 * grip_n_) f |= kGripping;
    return f;
}

uint32_t ArmController::refuse_if_not_free() const {
    if (stops_ || watchdog_.is_estopped()) return kSafetyRejected;
    if (!ready_ || clearing_) return kNotReady;
    return moving_ ? static_cast<uint32_t>(kBusy) : 0u;
}

uint32_t ArmController::check(const Pose& target, double contact_limit_n, double tool_speed) const {
    if (!watchdog_.validate_target(target.position, contact_limit_n) || !(contact_limit_n > 0.0) || !(tool_speed > 0.0) || !std::isfinite(tool_speed))
        return kSafetyRejected;
    JointState goal;
    goal.angles_rad = hold_;
    return arm_.solve_ik(target, goal) ? 0u : static_cast<uint32_t>(kIkUnreachable);
}

uint32_t ArmController::move(uint32_t task_id, const Pose& target, double contact_limit_n, double tool_speed) {
    if (const uint32_t no = refuse_if_not_free()) return no;
    if (const uint32_t no = check(target, contact_limit_n, tool_speed)) return no;
    JointState goal;
    goal.angles_rad = hold_;
    arm_.solve_ik(target, goal);
    Trajectory t;
    if (t.plan(arm_, hold_, goal.angles_rad, tool_speed) != Trajectory::Result::Ok) return kPathBlocked;
    path_ = t;
    contact_limit_ = contact_limit_n;
    task_id_ = task_id;
    moving_ = true;
    stopping_ = false;
    link_age_ = 0.0;
    return 0;
}

uint32_t ArmController::grip(uint32_t task_id, double force_n) {
    if (const uint32_t no = refuse_if_not_free()) return no;
    if (!std::isfinite(force_n) || !(force_n > 0.0) || force_n > arm_.limits().max_force_n) return kSafetyRejected;
    grip_n_ = force_n;
    jaw_ = Mode::Grip;
    task_id_ = task_id;
    return 0;
}

uint32_t ArmController::open_gripper(uint32_t task_id) {
    if (const uint32_t no = refuse_if_not_free()) return no;
    jaw_ = Mode::Open;
    task_id_ = task_id;
    return 0;
}

uint32_t ArmController::stop() {
    if (moving_) stopping_ = true;
    return 0;
}

void ArmController::latch(uint32_t why) {
    stops_ |= why;
    braked_ = true;
    moving_ = stopping_ = false;
}

void ArmController::estop() {
    watchdog_.trigger_estop();
    latch(kEstopLatched);
}

uint32_t ArmController::reset() {
    if (moving_) return kBusy;
    watchdog_.reset_estop();
    stops_ = 0;
    // Brakes stay on while the nodes are asked to clear. A fault whose cause is still there comes straight back.
    braked_ = true;
    clearing_ = 20;
    link_age_ = 0.0;
    return 0;
}

void ArmController::brake_now() {
    latch(0);
    send(0.001);
}

void ArmController::tick(double dt) {
    // A pause in this program must slow the arm down, never make it jump.
    dt = std::clamp(dt, 0.0, 0.02);
    link_age_ += dt;

    bool all_fresh = true;
    uint32_t faults = 0;
    for (std::size_t i = 0; i < kNodes; ++i) {
        all_fresh = all_fresh && bus_.age_s(i) <= cfg_.node_timeout_s;
        faults |= bus_.feedback(i).faults;
        if (i < kJoints) measured_[i] = bus_.feedback(i).position;
    }

    if (!ready_ || clearing_) {
        if (clearing_ > 0) --clearing_;
        if (all_fresh && clearing_ == 0) {
            if (faults) latch(kNodeFault);
            else if (contact_n() > cfg_.default_contact_n) latch(kContactStop);
            else if (!stops_ && !watchdog_.is_estopped()) { hold_ = measured_; braked_ = false; contact_limit_ = cfg_.default_contact_n; }
            ready_ = true;
        } else if (ready_ && clearing_ == 0) {
            latch(kNodeLost);
        }
    } else if (!braked_) {
        if (!all_fresh) latch(kNodeLost);
        if (faults) latch(kNodeFault);
        if (!(contact_n() <= contact_limit_)) latch(kContactStop);
    }

    if (!braked_ && moving_) {
        if (link_age_ > cfg_.link_timeout_s) { stops_ |= kLinkLost; stopping_ = true; }
        path_.advance(dt, stopping_);
        hold_ = path_.position();
        if (path_.finished() || (stopping_ && path_.at_rest())) moving_ = stopping_ = false;
    }
    if (!braked_)
        for (std::size_t i = 0; i < kJoints; ++i)
            if (!(std::abs(hold_[i] - measured_[i]) <= cfg_.following_error_rad)) { latch(kFollowingError); break; }

    send(dt);
}

void ArmController::send(double dt) {
    // Rises across restarts too, so nodes never see an old number from a new kernel.
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    seq_ = std::max<uint64_t>(seq_ + 1, static_cast<uint64_t>(wall));
    const Joints v = moving_ ? path_.velocity() : Joints{};
    Setpoints out{};
    for (std::size_t i = 0; i < kNodes; ++i) {
        auto& f = out[i];
        f.node = static_cast<uint8_t>(i);
        f.boot_id = bus_.feedback(i).boot_id;
        f.seq = seq_;
        f.clear_faults = clearing_ > 0;
        if (i < kJoints) {
            f.mode = static_cast<uint8_t>(braked_ ? Mode::Brake : Mode::Position);
            f.position = static_cast<float>(hold_[i]);
            f.velocity = static_cast<float>(v[i]);
        } else {
            f.mode = static_cast<uint8_t>(braked_ ? Mode::Brake : jaw_);
            f.force = static_cast<float>(grip_n_);
        }
        firmware::seal(f);
    }
    bus_.exchange(out, dt);
}

} // namespace grababot
