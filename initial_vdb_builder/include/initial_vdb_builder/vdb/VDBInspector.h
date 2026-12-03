#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"

#include <cstddef>
#include <string>

namespace initial_vdb_builder {

struct VDBInspectionResult {
    bool file_open{false};
    bool grid_exists{false};
    bool grid_is_point_data{false};
    bool voxel_size_pass{false};
    bool transform_origin_pass{false};
    bool transform_roundtrip_pass{false};
    bool attributes_pass{false};
    bool p_zero_offset_pass{false};
    bool time_end_infinity_pass{false};
    bool rgb_attributes_pass{false};
    bool max_one_point_per_voxel_pass{false};
    std::size_t point_count{0};
    std::size_t leaf_node_count{0};
    std::size_t checked_voxels{0};
    std::size_t p_zero_records{0};
    std::size_t p_nonzero_records{0};
    std::size_t initial_active_records{0};
    std::size_t invalid_time_records{0};
    std::size_t colored_records{0};
    std::size_t roundtrip_failure_voxels{0};
    std::string message;
};

class VDBInspector {
public:
    VDBInspectionResult inspectFile(const std::string& path, const InitVDBConfig& config) const;
};

} // namespace initial_vdb_builder
