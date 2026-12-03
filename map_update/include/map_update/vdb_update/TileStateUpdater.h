#pragma once

#include "map_update/model/TileUpdateResult.h"
#include "map_update/model/VDBPointRecord.h"

#include <vector>

namespace map_update {

class TileStateUpdater {
public:
    TileUpdateResult updateTileRecords(
        std::vector<VDBPointRecord>& records,
        const std::vector<openvdb::Coord>& removed_voxels,
        const std::vector<AddedVoxelRecord>& added_voxels,
        double update_time) const;
};

} // namespace map_update
