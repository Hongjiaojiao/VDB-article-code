#pragma once

#include "initial_vdb_builder/spatial/VoxelKey.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"
#include "map_update/model/VDBPointRecord.h"

#include <optional>
#include <unordered_map>
#include <vector>

namespace map_update {

class VoxelHistoryIndexer {
public:
    void build(const std::vector<VDBPointRecord>& records);
    std::optional<std::size_t> findLatestRecordIndex(
        const openvdb::Coord& voxel) const;

private:
    std::unordered_map<
        initial_vdb_builder::VoxelKey, std::size_t,
        initial_vdb_builder::VoxelKeyHash> latest_indices_;
    const std::vector<VDBPointRecord>* records_{nullptr};
};

} // namespace map_update
