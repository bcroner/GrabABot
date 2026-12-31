#pragma once
// UDP command and telemetry link between the planner and the control loop. Little-endian, version 2.

#include "grababot_actuator_bus.hpp"
#include "grababot_bdb_recorder.hpp"
#include "grababot_kernel.hpp"
#include "grababot_trajectory.hpp"
#include "grababot_auth.hpp"
#include "grababot_controller.hpp"
#include <array>

#include <csignal>
#include <cstdint>
#include <string>

namespace grababot {

constexpr uint32_t kWireMagic = 0x47424F54; // "GBOT"
constexpr uint16_t kWireVersion = 2;
constexpr uint16_t kDefaultCommandPort = 5570;

enum class CommandOp : uint16_t {
    Status = 0,         // also the heartbeat: a move stops if the planner is silent for half a second
    MoveTarget = 1,
    TriggerEstop = 2,
    ResetEstop = 3,
    ReplayArchive = 4,
    Shutdown = 255
};

enum class StatusFlag : uint32_t {
    Ok = 0,
    SafetyRejected = 1 << 0,
    IkUnreachable = 1 << 1,
    EstopLatched = 1 << 2,
    InvalidPacket = 1 << 3,
    ArchiveError = 1 << 4
};

#pragma pack(push, 1)
struct CommandFrame {
    uint32_t magic{kWireMagic};
    uint16_t version{kWireVersion};
    uint16_t op{0};
    uint64_t session{0};
    uint64_t seq{0};
    uint32_t task_id{0};
    uint32_t flags{0};
    double target[3]{};
    double yaw{0.0}, pitch{0.0}, roll{0.0};
    double force_n{0.0};        // move: contact force that stops it. grip: grip force.
    double speed_m_s{0.0};
    uint8_t tag[16]{};
};

struct TelemetryFrame {
    uint32_t magic{kWireMagic};
    uint16_t version{kWireVersion};
    uint16_t op{0};
    uint64_t session{0};
    uint64_t seq{0};            // of the command being answered
    uint64_t last_seq{0};       // highest accepted
    uint32_t task_id{0};
    uint32_t status_flags{0};
    double joints_rad[6]{};     // measured by the nodes, not commanded
    double tool[3]{};
    double yaw{0.0}, pitch{0.0}, roll{0.0};
    double grip_force_n{0.0};
    double jaw_opening_m{0.0};
    double contact_n{0.0};
    double hottest_c{0.0};
    double progress{0.0};
    uint64_t kernel_timestamp_ns{0};
    uint8_t tag[16]{};
};
#pragma pack(pop)

static_assert(sizeof(CommandFrame) == 112, "CommandFrame must be 112 bytes");
static_assert(sizeof(TelemetryFrame) == 200, "TelemetryFrame must be 200 bytes");

class UdpKernelBridge {
public:
    UdpKernelBridge(
        SafetyWatchdog& watchdog,
        KinematicsEngine& kinematics,
        ActuatorBus& actuator_bus,
        SCurveProfiler& profiler,
        std::string archive_dir = "/tmp/grababot_routines");
    ~UdpKernelBridge();
    UdpKernelBridge(const UdpKernelBridge&) = delete;
    UdpKernelBridge& operator=(const UdpKernelBridge&) = delete;

    bool bind_port(uint16_t port = kDefaultCommandPort, const std::string& address = "127.0.0.1");
    uint16_t bound_port() const noexcept { return bound_port_; }
    void run_loop(double period_s = 0.005);
    void stop() noexcept { running_ = 0; }       // safe to call from a signal handler

    TelemetryFrame process_command(const CommandFrame& cmd);   // assumes the tag was checked
    uint64_t session() const noexcept { return session_; }

private:
    TelemetryFrame process_command(const CommandFrame& cmd);
    std::string archive_path_for(uint32_t task_id) const;

    SafetyWatchdog& watchdog_;
    KinematicsEngine& kinematics_;
    ActuatorBus& actuator_bus_;
    SCurveProfiler& profiler_;
    std::string archive_dir_;
    int sock_fd_{-1};
    uint16_t bound_port_{0};
    volatile std::sig_atomic_t running_{1};
    uint64_t session_{0}, last_seq_{0};
};

} // namespace grababot
