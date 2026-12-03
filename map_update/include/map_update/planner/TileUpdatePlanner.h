#pragma once

#include "map_update/metadata/MapManifest.h"
#include "map_update/model/TileUpdateQueues.h"
#include "map_update/model/TileUpdateTask.h"

#include <string>
#include <vector>

namespace map_update {

class TileUpdatePlanner {
public:
    std::vector<TileUpdateTask> plan(
        const TileUpdateQueues& queues,
        const MapManifest& manifest,
        const std::string& version_dir) const;
};

} // namespace map_update
