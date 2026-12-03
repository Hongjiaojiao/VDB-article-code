#pragma once

#include "initial_vdb_builder/spatial/VoxelKey.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"

#include <openvdb/openvdb.h>

#include <unordered_set>

namespace map_update {

class UpdateVoxelDeduplicator {
public:
    bool tryInsert(const openvdb::Coord& coord) {
        return occupied_.insert({coord.x(), coord.y(), coord.z()}).second;
    }

private:
    std::unordered_set<
        initial_vdb_builder::VoxelKey,
        initial_vdb_builder::VoxelKeyHash> occupied_;
};

} // namespace map_update
