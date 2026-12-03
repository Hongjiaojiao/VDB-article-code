#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"

#include <openvdb/openvdb.h>

#include <cstdint>

namespace initial_vdb_builder {

int64_t floorDiv(int64_t a, int64_t b);

class TilePartitioner2D {
public:
    TilePartitioner2D(double voxel_size, double tile_size_x_meter, double tile_size_y_meter);
    TileKey2D voxelToTile(const openvdb::Coord& coord) const;
    int64_t tileSizeXVoxel() const;
    int64_t tileSizeYVoxel() const;

private:
    int64_t tile_size_x_voxel_;
    int64_t tile_size_y_voxel_;
};

} // namespace initial_vdb_builder

