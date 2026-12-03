#pragma once

#include <openvdb/openvdb.h>

#include <cstdint>
#include <limits>

namespace map_update {

struct VDBPointRecord {
    openvdb::Coord voxel_coord;
    float px{0.0f}, py{0.0f}, pz{0.0f};
    double time_begin{0.0};
    double time_end{std::numeric_limits<double>::infinity()};
    uint8_t rgb_r{255}, rgb_g{255}, rgb_b{255};
};

} // namespace map_update
