#pragma once

#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/UpdateStatistics.h"
#include "map_update/model/UpdateVoxelSet.h"

#include <string>

namespace map_update {

class SingleVDBUpdater {
public:
    UpdateStatistics update(
        const std::string& vdb_path,
        const UpdateVoxelSet& voxel_set,
        const MapMetadata& metadata,
        double update_time,
        bool backup_before_overwrite) const;
};

} // namespace map_update
