#pragma once

#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/metadata/MapManifest.h"
#include "map_update/metadata/MapMetadata.h"

namespace map_update {

class MapExtentValidator {
public:
    MapExtentValidator(
        const MapMetadata& metadata,
        const MapManifest& manifest,
        const initial_vdb_builder::TilePartitioner2D& partitioner);

    bool isInsideExistingMap(const openvdb::Coord& voxel) const;

private:
    const MapMetadata& metadata_;
    const MapManifest& manifest_;
    const initial_vdb_builder::TilePartitioner2D& partitioner_;
};

} // namespace map_update
