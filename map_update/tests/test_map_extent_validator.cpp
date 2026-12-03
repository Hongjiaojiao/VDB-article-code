#include "map_update/validate/MapExtentValidator.h"

#include <cassert>

int main() {
    map_update::MapMetadata metadata;
    metadata.storage_mode = "tiled";
    metadata.voxel_size = 1.0;
    metadata.tile_size_x_meter = 10.0;
    metadata.tile_size_y_meter = 10.0;
    map_update::MapManifest manifest;
    manifest.storage_mode = "tiled";
    manifest.tiles.push_back({{0, 0}, "tiles/tile_0_0.vdb", "points"});
    initial_vdb_builder::TilePartitioner2D partitioner(1.0, 10.0, 10.0);
    map_update::MapExtentValidator tiled(metadata, manifest, partitioner);
    assert(tiled.isInsideExistingMap({5, 5, 0}));
    assert(!tiled.isInsideExistingMap({10, 5, 0}));

    metadata.storage_mode = "single";
    metadata.voxel_bounds = {0, 0, 0, 9, 9, 9, true};
    map_update::MapExtentValidator single(metadata, manifest, partitioner);
    assert(single.isInsideExistingMap({9, 9, 9}));
    assert(!single.isInsideExistingMap({10, 9, 9}));
}
