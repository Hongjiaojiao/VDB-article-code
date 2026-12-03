#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"
#include "map_update/model/UpdateVoxelSet.h"

#include <openvdb/openvdb.h>

#include <string>
#include <vector>

namespace map_update {

struct TileUpdateTask {
    initial_vdb_builder::TileKey2D tile_key;
    std::string vdb_path;
    std::vector<openvdb::Coord> removed_voxels;
    std::vector<AddedVoxelRecord> added_voxels;
};

} // namespace map_update
