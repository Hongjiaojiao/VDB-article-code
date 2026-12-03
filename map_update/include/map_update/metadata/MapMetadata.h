#pragma once

#include <openvdb/openvdb.h>

#include <cstdint>
#include <string>
#include <vector>

namespace map_update {

struct VoxelBounds {
    int64_t min_x{0}, min_y{0}, min_z{0};
    int64_t max_x{0}, max_y{0}, max_z{0};
    bool valid{false};

    bool contains(const openvdb::Coord& c) const {
        return valid && c.x() >= min_x && c.x() <= max_x &&
               c.y() >= min_y && c.y() <= max_y &&
               c.z() >= min_z && c.z() <= max_z;
    }
};

struct UpdateHistoryEntry {
    double update_time{0.0};
    std::string report;
    std::string mode{"overwrite_original"};
};

struct MapMetadata {
    std::string map_id;
    std::string version_id;
    std::string storage_mode;
    double voxel_size{0.05};
    double origin_x{0.0}, origin_y{0.0}, origin_z{0.0};
    std::string coordinate_mode{"openvdb_transform"};
    std::string origin_semantic{"world_position_of_index_0_center"};
    std::string voxel_index_rule{"nearest_integer_center"};
    std::string half_voxel_tie_rule{"toward_positive_index"};
    double tile_size_x_meter{0.0}, tile_size_y_meter{0.0};
    std::string grid_name{"points"};
    VoxelBounds voxel_bounds;
    uint64_t update_count{0};
    double last_update_time{0.0};
    std::string last_update_report;
    bool p_constant_zero{true};
    bool attribute_compression_enabled{true};
    std::vector<UpdateHistoryEntry> update_history;
};

} // namespace map_update
