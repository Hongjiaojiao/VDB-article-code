#pragma once

#include <cstdint>
#include <string>

namespace initial_vdb_builder {

struct InitVDBConfig {
    std::string map_id;
    std::string version_id;
    std::string input_path;
    std::string input_format{"auto"};
    std::string output_root;
    std::string storage_mode{"tiled"};
    double voxel_size{0.05};
    std::string grid_name{"points"};
    std::string coordinate_mode{"openvdb_transform"};
    double origin_x{0.0};
    double origin_y{0.0};
    double origin_z{0.0};
    uint8_t rgb_r{255};
    uint8_t rgb_g{255};
    uint8_t rgb_b{255};
    double tile_size_x_meter{100.0};
    double tile_size_y_meter{100.0};
};

} // namespace initial_vdb_builder
