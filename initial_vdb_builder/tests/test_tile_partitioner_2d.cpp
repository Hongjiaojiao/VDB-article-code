#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include <cassert>

int main() {
    initial_vdb_builder::TilePartitioner2D p(0.05, 100.0, 100.0);
    assert(p.tileSizeXVoxel() == 2000);
    assert(p.tileSizeYVoxel() == 2000);
    assert(p.voxelToTile(openvdb::Coord(0, 0, 0)) == (initial_vdb_builder::TileKey2D{0, 0}));
    assert(p.voxelToTile(openvdb::Coord(1999, 0, 0)) == (initial_vdb_builder::TileKey2D{0, 0}));
    assert(p.voxelToTile(openvdb::Coord(2000, 0, 0)) == (initial_vdb_builder::TileKey2D{1, 0}));
    assert(p.voxelToTile(openvdb::Coord(-1, 0, 0)) == (initial_vdb_builder::TileKey2D{-1, 0}));
    assert(p.voxelToTile(openvdb::Coord(-2000, 0, 0)) == (initial_vdb_builder::TileKey2D{-1, 0}));
    assert(p.voxelToTile(openvdb::Coord(-2001, 0, 0)) == (initial_vdb_builder::TileKey2D{-2, 0}));
    return 0;
}

