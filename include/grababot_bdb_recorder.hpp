#pragma once

#include "grababot_trajectory.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace grababot {

constexpr uint32_t kBdbFileMagic = 0x4244424D; // "BDBM" - BriansDB Motion Container
constexpr uint16_t kBdbSchemaVersion = 1;

#pragma pack(push, 1)
struct BdbMotionHeader {
    uint32_t magic{kBdbFileMagic};
    uint16_t schema_version{kBdbSchemaVersion};
    uint16_t flags{0}; // bit 0: IGDC/RLE delta-compressed keyframes
    uint32_t task_id{0};
    uint32_t waypoint_count{0};
    uint32_t payload_crc32{0};
};

struct BdbMotionRecord {
    double time_s{0.0};
    double angles_rad[6]{};
    double velocities_rad_s[6]{};
    double gripper_force_n{0.0};
};
#pragma pack(pop)

static_assert(sizeof(BdbMotionHeader) == 20, "BdbMotionHeader must be 20 bytes");
static_assert(sizeof(BdbMotionRecord) == 112, "BdbMotionRecord must be 112 bytes");

class BdbMotionArchive {
public:
    static bool save_trajectory(
        const std::string& filepath,
        uint32_t task_id,
        const std::vector<TrajectoryWaypoint>& trajectory);

    static bool load_trajectory(
        const std::string& filepath,
        uint32_t& out_task_id,
        std::vector<TrajectoryWaypoint>& out_trajectory);
};

} // namespace grababot
