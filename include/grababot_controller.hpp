#pragma once
// The control loop: turns one checked target into 200 setpoints a second and stops when anything is wrong.
// It has no idea who is asking. Every command passes the same checks.

#include "grababot_kernel.hpp"
#include "grababot_nodes.hpp"

namespace grababot {

enum StatusFlag : uint32_t {
    kOk = 0,
    // Why a command was refused
    kSafetyRejected = 1u << 0,      // not a number, or outside reach, force or speed limits
    kIkUnreachable = 1u << 1,       // no arm shape reaches it inside the joint limits
    kPathBlocked = 1u << 2,         // it is reachable, but the way there is not clear
    kBusy = 1u << 3,
    kNotReady = 1u << 4,            // waiting for the nodes
    kStaleSession = 1u << 5,        // wrong session or old sequence number: use the ones in this reply
    kBadRequest = 1u << 6,
    // Stops. All of these stay until a person resets them.
    kEstopLatched = 1u << 8,
    kLinkLost = 1u << 9,            // the planner went quiet during a move
    kNodeLost = 1u << 10,
    kNodeFault = 1u << 11,
    kContactStop = 1u << 12,
    kFollowingError = 1u << 13,     // the arm is not where it was told to be
    // What it is doing
    kMoving = 1u << 16,
    kGripping = 1u << 17,           // something is in the jaws and the grip force is there
};
constexpr uint32_t kStopMask = 0x0000FF00u;
constexpr uint32_t kRefusedMask = 0x000000FFu;

struct ControllerConfig {
    double link_timeout_s{0.5};
    double node_timeout_s{0.2};
    double following_error_rad{0.15};
    double default_contact_n{40.0};
};

class ArmController {
public:
    ArmController(SafetyWatchdog& watchdog, const KinematicsEngine& arm, NodeBus& bus, ControllerConfig cfg = {});

    void tick(double dt);

    // Each returns 0, or the reasons it was refused.
    uint32_t move(uint32_t task_id, const Pose& target, double contact_limit_n, double tool_speed);
    uint32_t check(const Pose& target, double contact_limit_n, double tool_speed) const;   // move(), without moving
    uint32_t grip(uint32_t task_id, double force_n);
    uint32_t open_gripper(uint32_t task_id);
    uint32_t stop();                // smooth stop along the planned path. Not latched.
    void estop();
    uint32_t reset();
    void heard_from_planner() { link_age_ = 0.0; }
    void brake_now();               // for shutdown: brakes on and one last frame to every node

    uint32_t status() const;
    uint32_t task_id() const noexcept { return task_id_; }
    double progress() const noexcept { return moving_ ? path_.progress() : 1.0; }
    const Joints& measured() const noexcept { return measured_; }
    double grip_force_n() const { return bus_.feedback(kGripper).load; }
    double jaw_opening_m() const { return bus_.feedback(kGripper).position; }
    double contact_n() const { return bus_.feedback(kGripper).contact; }
    double hottest_c() const;

private:
    uint32_t refuse_if_not_free() const;
    void latch(uint32_t why);
    void send(double dt);

    SafetyWatchdog& watchdog_;
    const KinematicsEngine& arm_;
    NodeBus& bus_;
    ControllerConfig cfg_;
    Trajectory path_;
    Joints hold_{}, measured_{};
    bool ready_{false}, moving_{false}, stopping_{false}, braked_{true};
    uint32_t stops_{0}, task_id_{0};
    int clearing_{0};
    double link_age_{0.0}, contact_limit_{0.0}, grip_n_{0.0};
    firmware::Mode jaw_{firmware::Mode::Brake};
    uint64_t seq_{0};
};

} // namespace grababot
