#pragma once

#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/model/TileUpdateQueues.h"
#include "map_update/model/UpdateVoxelSet.h"

namespace map_update {

class TileUpdateQueueBuilder {
public:
    explicit TileUpdateQueueBuilder(
        const initial_vdb_builder::TilePartitioner2D& partitioner)
        : partitioner_(partitioner) {}

    TileUpdateQueues buildQueues(const UpdateVoxelSet& voxel_set) const;

private:
    const initial_vdb_builder::TilePartitioner2D& partitioner_;
};

} // namespace map_update
