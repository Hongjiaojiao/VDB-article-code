#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"
#include "initial_vdb_builder/spatial/TileKey2DHash.h"
#include "map_update/model/UpdateVoxelSet.h"

#include <openvdb/openvdb.h>

#include <unordered_map>
#include <vector>

namespace map_update {

struct TileUpdateQueues {
    std::unordered_map<
        initial_vdb_builder::TileKey2D, std::vector<AddedVoxelRecord>,
        initial_vdb_builder::TileKey2DHash> added_tile_queues;
    std::unordered_map<
        initial_vdb_builder::TileKey2D, std::vector<openvdb::Coord>,
        initial_vdb_builder::TileKey2DHash> removed_tile_queues;
};

} // namespace map_update
