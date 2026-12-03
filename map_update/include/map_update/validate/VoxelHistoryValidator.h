#pragma once

#include "map_update/model/VDBPointRecord.h"

#include <cstdint>
#include <string>
#include <vector>

namespace map_update {

struct VoxelHistoryValidationReport {
    uint64_t invalid_voxels{0};
    uint64_t active_uniqueness_violations{0};
    uint64_t interval_overlap_violations{0};
    uint64_t invalid_interval_violations{0};
    uint64_t p_non_zero_records{0};
    uint64_t order_error_voxels{0};
    std::string message;
};

class VoxelHistoryValidator {
public:
    bool validate(
        const std::vector<VDBPointRecord>& records,
        VoxelHistoryValidationReport& report) const;
};

} // namespace map_update
