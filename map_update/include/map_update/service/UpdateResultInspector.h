#pragma once

#include <cstdint>
#include <string>

namespace map_update {

struct UpdateInspectionResult {
    bool passed{false};
    uint64_t checked_vdb_files{0};
    uint64_t checked_leaf_nodes{0};
    uint64_t checked_voxels{0};
    uint64_t point_records{0};
    uint64_t active_records{0};
    uint64_t historical_records{0};
    uint64_t voxels_with_history{0};
    uint64_t voxels_with_multiple_records{0};
    uint64_t active_uniqueness_violations{0};
    uint64_t interval_overlap_violations{0};
    uint64_t invalid_interval_violations{0};
    uint64_t history_order_violations{0};
    uint64_t p_non_zero_records{0};
    uint64_t vdb_bytes{0};
    double mean_history_depth{0.0};
    uint64_t max_history_depth{0};
    std::string message;
};

class UpdateResultInspector {
public:
    UpdateInspectionResult inspect(
        const std::string& version_dir,
        bool require_update_report = true) const;
};

} // namespace map_update
