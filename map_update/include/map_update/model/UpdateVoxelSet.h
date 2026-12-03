#pragma once

#include <openvdb/openvdb.h>

#include <cstdint>
#include <vector>

namespace map_update {

struct AddedVoxelRecord {
    openvdb::Coord voxel_coord;
    std::uint8_t rgb_r{255};
    std::uint8_t rgb_g{255};
    std::uint8_t rgb_b{255};
};

struct UpdateVoxelSet {
    std::vector<AddedVoxelRecord> added_voxels;
    std::vector<openvdb::Coord> removed_voxels;
    uint64_t added_input_points{0};
    uint64_t removed_input_points{0};
    uint64_t added_invalid_points{0};
    uint64_t removed_invalid_points{0};
    uint64_t added_out_of_range_points{0};
    uint64_t removed_out_of_range_points{0};
    uint64_t added_duplicate_voxels{0};
    uint64_t removed_duplicate_voxels{0};
    uint64_t added_valid_voxels{0};
    uint64_t removed_valid_voxels{0};
    uint64_t overlap_added_removed_voxels{0};
};

} // namespace map_update
