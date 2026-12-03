#pragma once

#include "map_update/model/VDBPointRecord.h"

#include <cstddef>
#include <vector>

namespace map_update {

class VoxelHistorySorter {
public:
    std::vector<VDBPointRecord> sortRecordsByVoxelHistoryTime(
        const std::vector<VDBPointRecord>& records) const;
    void sortInPlace(std::vector<VDBPointRecord>& records) const;
    bool isSorted(const std::vector<VDBPointRecord>& records) const;
    void sortAppendedInPlace(
        std::vector<VDBPointRecord>& records,
        std::size_t appended_begin) const;
};

} // namespace map_update
