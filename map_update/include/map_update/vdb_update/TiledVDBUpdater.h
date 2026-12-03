#pragma once

#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/TileUpdateTask.h"
#include "map_update/model/UpdateStatistics.h"

#include <vector>

namespace map_update {

class TiledVDBUpdater {
public:
    UpdateStatistics update(
        const std::vector<TileUpdateTask>& tasks,
        const MapMetadata& metadata,
        double update_time,
        bool backup_before_overwrite) const;
};

} // namespace map_update
