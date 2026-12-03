#pragma once

#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/UpdateStatistics.h"
#include "map_update/model/UpdateVoxelSet.h"

#include <openvdb/openvdb.h>

#include <string>
#include <vector>

namespace map_update {

UpdateStatistics updateOneVDBFile(
    const std::string& path,
    const std::vector<openvdb::Coord>& removed_voxels,
    const std::vector<AddedVoxelRecord>& added_voxels,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite);

} // namespace map_update
