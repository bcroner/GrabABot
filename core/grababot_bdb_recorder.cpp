#include "grababot_bdb_recorder.hpp"
#include "grababot_bridge.hpp"

#include <cstring>
#include <fstream>

namespace grababot {

bool BdbMotionArchive::save_trajectory(
    const std::string& filepath,
    uint32_t task_id,
    const std::vector<TrajectoryWaypoint>& trajectory) {
    std::vector<BdbMotionRecord> records;
    records.reserve(trajectory.size());

    for (const auto& wp : trajectory) {
        BdbMotionRecord rec{};
        rec.time_s = wp.time_s;
        for (std::size_t i = 0; i < 6; ++i) {
            rec.angles_rad[i] = wp.state.angles_rad[i];
            rec.velocities_rad_s[i] = wp.state.velocities_rad_s[i];
        }
        rec.gripper_force_n = wp.state.gripper_force_n;
        records.push_back(rec);
    }

    const std::size_t payload_bytes = records.size() * sizeof(BdbMotionRecord);
    BdbMotionHeader hdr{};
    hdr.task_id = task_id;
    hdr.waypoint_count = static_cast<uint32_t>(records.size());
    hdr.payload_crc32 = payload_bytes > 0 ? compute_crc32(records.data(), payload_bytes) : 0u;

    std::ofstream out(filepath, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;

    out.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
    if (payload_bytes > 0) {
        out.write(reinterpret_cast<const char*>(records.data()), static_cast<std::streamsize>(payload_bytes));
    }
    return out.good();
}

bool BdbMotionArchive::load_trajectory(
    const std::string& filepath,
    uint32_t& out_task_id,
    std::vector<TrajectoryWaypoint>& out_trajectory) {
    std::ifstream in(filepath, std::ios::binary);
    if (!in.is_open()) return false;

    BdbMotionHeader hdr{};
    in.read(reinterpret_cast<char*>(&hdr), sizeof(hdr));
    if (!in.good() || hdr.magic != kBdbFileMagic || hdr.schema_version != kBdbSchemaVersion) {
        return false;
    }

    std::vector<BdbMotionRecord> records(hdr.waypoint_count);
    const std::size_t payload_bytes = records.size() * sizeof(BdbMotionRecord);
    if (payload_bytes > 0) {
        in.read(reinterpret_cast<char*>(records.data()), static_cast<std::streamsize>(payload_bytes));
        if (!in.good()) return false;
        if (compute_crc32(records.data(), payload_bytes) != hdr.payload_crc32) {
            return false;
        }
    }

    out_task_id = hdr.task_id;
    out_trajectory.clear();
    out_trajectory.reserve(records.size());

    for (const auto& rec : records) {
        TrajectoryWaypoint wp{};
        wp.time_s = rec.time_s;
        for (std::size_t i = 0; i < 6; ++i) {
            wp.state.angles_rad[i] = rec.angles_rad[i];
            wp.state.velocities_rad_s[i] = rec.velocities_rad_s[i];
        }
        wp.state.gripper_force_n = rec.gripper_force_n;
        out_trajectory.push_back(wp);
    }
    return true;
}

} // namespace grababot
