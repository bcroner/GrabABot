// Kinematics, trajectories, frame authentication, actuator nodes and the control loop with injected faults.
#include "grababot_bridge.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

using namespace grababot;
static int fails = 0, checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { if (++fails < 30) std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " #x "\n"; } } while (0)

static const double NaN = std::numeric_limits<double>::quiet_NaN(), INF = std::numeric_limits<double>::infinity();
static const double DOWN = -1.5707963267948966;
static const Joints LINKS{0.25, 0.65, 0.55, 0.20, 0.10, 0.08}, HOME{0.0, 2.0, -2.2, 0.0, 0.2, 0.0};
static double gap(const Vec3& a, const Vec3& b) { return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z); }
static double turn(double a, double b) { return std::abs(std::remainder(a - b, 2 * 3.14159265358979323846)); }
static std::string hex(const Sha256::Digest& d) { std::string s; char b[3]; for (auto v : d) { std::snprintf(b, 3, "%02x", v); s += b; } return s; }

static void auth() {
    Sha256 a; a.update("abc", 3);
    CHECK(hex(a.finish()) == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(hex(Sha256{}.finish()) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    const std::string m = "what do ya want for nothing?";                                    // RFC 4231, cases 2 and 6
    CHECK(hex(HmacKey("Jefe").sign(m.data(), m.size())) == "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    const std::string m6 = "Test Using Larger Than Block-Size Key - Hash Key First";
    CHECK(hex(HmacKey(std::string(131, '\xaa')).sign(m6.data(), m6.size())) == "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54");
    uint8_t tag[16]; const HmacKey k("k"); k.tag("x", 1, tag);
    CHECK(k.check("x", 1, tag) && !k.check("y", 1, tag) && !HmacKey("j").check("x", 1, tag));
}

static void watchdog() {
    SafetyWatchdog w;
    CHECK(w.validate_target({0.5, 0, 0.5}, 10));
    for (double bad : {NaN, INF, -INF}) {
        CHECK(!w.validate_target({bad, 0, 0.5}, 10)); CHECK(!w.validate_target({0.5, bad, 0.5}, 10));
        CHECK(!w.validate_target({0.5, 0, bad}, 10)); CHECK(!w.validate_target({0.5, 0, 0.5}, bad));
    }
    CHECK(!w.validate_target({0.5, 0, 0.5}, -1) && !w.validate_target({0.5, 0, 0.5}, 121) && !w.validate_target({1.9, 0, 0.5}, 1) && !w.validate_target({0.5, 0, -0.2}, 1));
    w.trigger_estop(); CHECK(!w.validate_target({0.5, 0, 0.5}, 10)); w.reset_estop(); CHECK(w.validate_target({0.5, 0, 0.5}, 10));
}

static void kinematics() {
    const KinematicsEngine arm(LINKS); const ArmLimits& lim = arm.limits();
    std::mt19937 r(1); std::uniform_real_distribution<double> u(0, 1);
    int solved = 0;
    for (int n = 0; n < 200000; ++n) {
        Joints q; for (std::size_t i = 0; i < kJoints; ++i) q[i] = lim.min_rad[i] + u(r) * (lim.max_rad[i] - lim.min_rad[i]);
        if (n % 7 == 0) q[4] = 0;                                                         // wrist in line
        if (!arm.pose_is_clear(q)) continue;
        const Pose p = arm.tool_pose(q); JointState s; s.angles_rad = HOME;
        const bool ok = arm.solve_ik(p, s); CHECK(ok);                                    // a pose the arm can take is always found
        if (!ok) continue;
        ++solved; const Pose b = arm.tool_pose(s.angles_rad);
        CHECK(gap(p.position, b.position) < 1e-6 && arm.within_limits(s.angles_rad) && arm.pose_is_clear(s.angles_rad));
        if (std::abs(std::abs(p.pitch) + DOWN) > 1e-3) CHECK(turn(p.yaw, b.yaw) < 1e-5 && turn(p.pitch, b.pitch) < 1e-5 && turn(p.roll, b.roll) < 1e-5);
    }
    CHECK(solved > 50000);
    JointState s; s.angles_rad = HOME;
    CHECK(arm.solve_ik(Vec3{0.75, 0.35, 0.60}, s) && gap(arm.forward_kinematics(s), {0.75, 0.35, 0.60}) < 1e-9);
    CHECK(std::abs(arm.tool_pose(s.angles_rad).pitch) < 1e-9);                            // level by default
    CHECK(arm.solve_ik(Pose{{0.6, 0.1, 0.2}, 0.3, DOWN, 0}, s) && gap(arm.wrist(s.angles_rad), {0.6, 0.1, 0.38}) < 1e-9);
    const Joints before = s.angles_rad;
    CHECK(!arm.solve_ik(Vec3{1.79, 0, 0.25}, s) && !arm.solve_ik(Vec3{NaN, 0, 0.5}, s) && !arm.solve_ik(Pose{{0.6, 0, 0.4}, NaN, 0, 0}, s) && s.angles_rad == before);
}

static void trajectories() {
    const KinematicsEngine arm(LINKS); const ArmLimits& lim = arm.limits();
    std::mt19937 r(2); std::uniform_real_distribution<double> u(0, 1);
    int run = 0, blocked = 0; Joints from = HOME;
    for (int n = 0; n < 3000; ++n) {
        Joints to; for (std::size_t i = 0; i < kJoints; ++i) to[i] = lim.min_rad[i] + u(r) * (lim.max_rad[i] - lim.min_rad[i]);
        const double cap = 0.05 + 0.6 * u(r), dt = 0.005; Trajectory t; const auto res = t.plan(arm, from, to, cap);
        if (res != Trajectory::Result::Ok) { ++blocked; continue; }
        ++run; const bool halt = n % 3 == 0; const double expect = t.duration_s(); double time = 0; Joints q = from, v{}; bool ok = true;
        while (!t.finished() && time < 200) {
            const bool stop = halt && time > 0.4 * expect; t.advance(dt, stop); time += dt;
            const Joints q2 = t.position(), v2 = t.velocity();
            for (std::size_t i = 0; i < kJoints; ++i) ok = ok && std::abs(v2[i]) <= lim.max_vel[i] * 1.0001 && std::abs(v2[i] - v[i]) <= lim.max_acc[i] * dt * 1.02 + 1e-6;
            ok = ok && gap(arm.tool_pose(q).position, arm.tool_pose(q2).position) <= std::min(cap, lim.max_tool_speed) * dt * 1.03 + 1e-9 && arm.pose_is_clear(q2);
            q = q2; v = v2; if (stop && t.at_rest()) break;
        }
        CHECK(ok);
        if (!halt) { CHECK(q == to || gap(arm.tool_pose(q).position, arm.tool_pose(to).position) < 1e-9); CHECK(std::abs(time - expect) < 0.05 + 0.02 * expect); }
        from = q;
    }
    CHECK(run > 300 && blocked > 300);
    Trajectory t; CHECK(t.plan(arm, HOME, {NaN, 0, 0, 0, 0, 0}, 0.2) == Trajectory::Result::BadInput && t.plan(arm, HOME, HOME, NaN) == Trajectory::Result::BadInput);
    CHECK(t.plan(arm, HOME, {9, 0, 0, 0, 0, 0}, 0.2) == Trajectory::Result::OutsideLimits);
    CHECK(t.plan(arm, HOME, HOME, 0.2) == Trajectory::Result::Ok && t.finished());
}

static void firmware_node() {
    using namespace firmware;
    auto frame = [](uint64_t seq, float pos, Mode m = Mode::Position) { SetpointFrame f; f.node = 1; f.boot_id = 77; f.seq = seq; f.position = pos; f.mode = uint8_t(m); seal(f); return f; };
    ActuatorNode n(node_config(1), 77); Sensors s; s.position = 0.5f;
    CHECK(n.step(s, .001f).brake);                                                       // brakes on until told otherwise
    CHECK(n.on_setpoint(frame(1, 0.55f))); auto o = n.step(s, .001f); CHECK(!o.brake && o.pwm > 0);
    CHECK(!n.on_setpoint(frame(1, 0.6f)));                                               // repeated
    { auto f = frame(2, 0.6f); f.boot_id = 78; seal(f); CHECK(!n.on_setpoint(f)); }       // from before a restart
    { auto f = frame(2, 0.6f); f.position = 0.61f; CHECK(!n.on_setpoint(f)); }            // damaged
    { auto f = frame(2, 0.6f); f.node = 2; seal(f); CHECK(!n.on_setpoint(f)); }
    CHECK(!n.on_setpoint(frame(2, NAN)) && !n.on_setpoint(frame(2, 0, Mode::Grip)));
    for (int i = 0; i < 105; ++i) o = n.step(s, .001f);
    CHECK(o.brake && n.feedback().faults == 0);                                          // kernel silent for 0.1 s
    CHECK(n.on_setpoint(frame(3, 0.9f)) && n.step(s, .001f).brake && n.feedback().faults == kFaultJump);
    CHECK(n.on_setpoint(frame(4, 0.5f)) && n.step(s, .001f).brake);                      // faults stay
    { auto f = frame(5, 0.5f); f.clear_faults = 1; seal(f); CHECK(n.on_setpoint(f) && !n.step(s, .001f).brake); }
    s.temperature_c = NAN; CHECK(n.step(s, .001f).brake && (n.feedback().faults & kFaultOverheat));
    { auto f = frame(6, 0.5f); f.clear_faults = 1; seal(f); CHECK(n.on_setpoint(f) && n.step(s, .001f).brake); }   // cause still there
    PidState p; for (int i = 0; i < 5000; ++i) step_pid(p, 1.0f, 0.0f, 0, 0, 0, .001f, 1.0f);
    CHECK(std::abs(p.integral) < 0.05f);                                                 // no wind-up while saturated
}

struct Rig {
    SafetyWatchdog w; KinematicsEngine arm{LINKS}; SimBus bus{HOME}; ArmController c{w, arm, bus};
    Rig() { run(0.1); }
    void run(double s, bool talk = true) { for (int i = 0; i < int(s / 0.005 + .5); ++i) { if (talk) c.heard_from_planner(); c.tick(0.005); } }
    bool finish(double limit = 60) { for (double t = 0; t < limit; t += .005) { run(.005); if (!(c.status() & kMoving)) return true; } return false; }
    Vec3 tool() { return arm.tool_pose(c.measured()).position; }
};
static const Pose A{{0.75, 0.35, 0.60}, 0.43, 0, 0}, B{{0.55, -0.35, 0.25}, -0.5, DOWN, 0};

static void control_loop() {
    { Rig r; CHECK(r.c.status() == 0); CHECK(r.c.move(7, A, 30, 0.4) == 0 && (r.c.status() & kMoving)); CHECK(r.c.move(8, B, 30, 0.4) == kBusy);
      CHECK(r.finish()); r.run(0.5); CHECK(gap(r.tool(), A.position) < 0.002 && r.c.task_id() == 7 && r.c.status() == 0);
      CHECK(r.c.move(8, B, 30, 0.4) == 0 && r.finish()); r.run(0.5); CHECK(gap(r.tool(), B.position) < 0.002);
      // grip, hold, open
      CHECK(r.c.grip(9, 6) == 0); double peak = 0; for (int i = 0; i < 600; ++i) { r.run(.005); peak = std::max(peak, r.c.grip_force_n()); }
      CHECK((r.c.status() & kGripping) && std::abs(r.c.grip_force_n() - 6) < 0.3 && peak < 6.6);
      CHECK(r.c.move(10, A, 30, 0.4) == 0 && r.finish() && (r.c.status() & kGripping));
      CHECK(r.c.open_gripper(11) == 0); r.run(1); CHECK(!(r.c.status() & kGripping) && r.c.jaw_opening_m() > 0.095);
      r.bus.motor[kGripper].object_width = 0; r.c.grip(12, 20); r.run(4); CHECK(!(r.c.status() & kGripping)); }        // closed on nothing
    { Rig r; for (double bad : {NaN, INF}) { CHECK(r.c.move(1, {{bad, 0, .5}, 0, 0, 0}, 30, .3) == kSafetyRejected); CHECK(r.c.move(1, A, bad, .3) == kSafetyRejected); CHECK(r.c.move(1, A, 30, bad) == kSafetyRejected); CHECK(r.c.grip(1, bad) == kSafetyRejected); }
      CHECK(r.c.move(1, {{0.05, 0, 0.1}, 0, 0, 0}, 30, .3) == kIkUnreachable); CHECK(r.c.status() == 0); }
    { Rig r; CHECK(r.c.check(B, 30, .3) == 0 && r.c.check({{1.7, 0, .5}, 0, 0, 0}, 30, .3) == kIkUnreachable && r.c.check(B, NaN, .3) == kSafetyRejected && r.c.status() == 0); }
    // Smooth stop is not latched
    { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.c.stop(); CHECK(r.finish(2) && r.c.status() == 0 && r.c.move(2, A, 30, .4) == 0); }
    // Every fault stops the arm, stays latched, and clears only by a reset after the cause is gone
    auto stopped = [](Rig& r, uint32_t why) {
        CHECK(r.c.status() & why); const Joints q = r.c.measured(); r.run(1); double moved = 0;
        for (std::size_t i = 0; i < kJoints; ++i) moved = std::max(moved, std::abs(q[i] - r.c.measured()[i]));
        CHECK(moved < 0.02 && !(r.c.status() & kMoving) && r.c.move(5, A, 30, .3) == kSafetyRejected); };
    auto recovers = [](Rig& r) { r.c.reset(); r.run(0.3); CHECK(r.c.status() == 0); CHECK(r.c.move(6, A, 30, .4) == 0 && r.finish()); r.run(.5); CHECK(gap(r.tool(), A.position) < 0.002); };
    { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.c.estop(); r.run(.05); stopped(r, kEstopLatched); recovers(r); }
    { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.run(1.2, false); stopped(r, kLinkLost); recovers(r); }
    { Rig r; r.run(5, false); CHECK(r.c.status() == 0); }                                                  // silence while still is fine
    { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.bus.motor[6].contact_n = 31; r.run(.05); stopped(r, kContactStop); r.bus.motor[6].contact_n = 0; recovers(r); }
    { Rig r; r.bus.motor[6].contact_n = 50; r.run(.05); stopped(r, kContactStop); r.c.reset(); r.run(.3); CHECK(r.c.status() & kContactStop); r.bus.motor[6].contact_n = 0; recovers(r); }
    for (std::size_t n = 0; n < kNodes; ++n) { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.bus.connected[n] = false; r.run(.3); stopped(r, kNodeLost); r.c.reset(); r.run(.3); CHECK(r.c.status() & kNodeLost); r.bus.connected[n] = true; r.run(.1); recovers(r); }
    for (std::size_t n = 0; n < kNodes; ++n) { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.bus.motor[n].temperature_c = 90; r.run(.05); stopped(r, kNodeFault); r.c.reset(); r.run(.3); CHECK(r.c.status() & kNodeFault); r.bus.motor[n].temperature_c = 30; recovers(r); }
    { Rig r; r.c.move(1, B, 30, .4); r.run(1); r.bus.motor[2].encoder_ok = false; r.run(.05); stopped(r, kNodeFault); }
    { Rig r; r.bus.motor[0].jammed = true; r.c.move(1, B, 30, .4); r.run(4); stopped(r, kFollowingError | kNodeFault); r.bus.motor[0].jammed = false; recovers(r); }
    { Rig r; r.bus.reboot(3); r.run(.5); CHECK(!(r.c.status() & kMoving)); r.c.reset(); r.run(.3); CHECK(r.c.status() == 0); }
    // An emergency stop with something in the jaws does not drop it
    { Rig r; r.c.grip(1, 20); r.run(2); r.c.estop(); r.run(1); CHECK(r.c.grip_force_n() > 15); }
}

static void bridge() {
    Rig r; UdpKernelBridge b(r.c, r.arm, HmacKey("k")); CommandFrame c; c.seq = 5; c.op = uint16_t(CommandOp::MoveTarget); c.target[0] = .75; c.target[1] = .35; c.target[2] = .6; c.force_n = 30; c.speed_m_s = .3;
    auto t = b.process_command(c); CHECK((t.status_flags & kStaleSession) && !(t.status_flags & kMoving) && t.session == b.session());
    c.session = t.session; t = b.process_command(c); CHECK(t.status_flags == kMoving && t.last_seq == 5);
    t = b.process_command(c); CHECK(t.status_flags & kStaleSession);                                       // replayed
    c.seq = 6; c.op = 99; CHECK(b.process_command(c).status_flags & kBadRequest);
    CommandFrame e; e.op = uint16_t(CommandOp::TriggerEstop); CHECK(b.process_command(e).status_flags & kEstopLatched);
    c.seq = 6; c.op = uint16_t(CommandOp::ResetEstop); CHECK((b.process_command(c).status_flags & (kStaleSession | kEstopLatched)) == (kStaleSession | kEstopLatched));   // an old reset cannot undo it
}

int main() {
    auth(); watchdog(); kinematics(); trajectories(); firmware_node(); control_loop(); bridge();
    std::cout << checks - fails << " of " << checks << " checks passed\n";
    return fails != 0;
}
