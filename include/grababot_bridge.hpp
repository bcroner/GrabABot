#pragma once

#include "grababot_actuator_bus.hpp"
#include "grababot_bdb_recorder.hpp"
#include "grababot_kernel.hpp"
#include "grababot_trajectory.hpp"
#include <array>
#include <cstdint>
#include <string>

namespace grababot {

constexpr uint32_t kWireMagic = 0x47424F54; // "GBOT"
constexpr uint16_t kWireVersion = 1;
constexpr uint16_t kDefaultCommandPort = 5570;

enum class CommandOp : uint16_t {
    Noop = 0,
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
    uint16_t op{static_cast<uint16_t>(CommandOp::Noop)};
    uint32_t seq{0};
    uint32_t task_id{0};
    double target_x{0.0};
    double target_y{0.0};
    double target_z{0.0};
    double max_force_n{0.0};
    uint32_t crc32{0};
};

struct TelemetryFrame {
    uint32_t magic{kWireMagic};
    uint16_t version{kWireVersion};
    uint16_t reserved{0};
    uint32_t seq{0};
    uint32_t task_id{0};
    uint32_t status_flags{0};
    double joints_rad[6]{};
    double fk_x{0.0};
    double fk_y{0.0};
    double fk_z{0.0};
    uint64_t kernel_timestamp_ns{0};
    uint32_t crc32{0};
};
#pragma pack(pop)

static_assert(sizeof(CommandFrame) == 52, "CommandFrame must be 52 bytes");
static_assert(sizeof(TelemetryFrame) == 104, "TelemetryFrame must be 104 bytes");

uint32_t compute_crc32(const void* data, std::size_t length) noexcept;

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

    bool bind_port(uint16_t port = kDefaultCommandPort);
    uint16_t bound_port() const noexcept { return bound_port_; }
    bool step_once(int timeout_ms = 100);
    void run_loop();
    void stop() noexcept { running_ = false; }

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
    bool running_{false};
    JointState current_state_{};
};

} // namespace grababot
