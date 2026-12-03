#pragma once

#include "map_update/metadata/MapMetadata.h"

#include <openvdb/points/PointDataGrid.h>

namespace map_update {

class PointAttributeCompressionOptimizer {
public:
    void optimize(
        openvdb::points::PointDataGrid::Ptr grid,
        const MapMetadata& metadata) const;
};

} // namespace map_update
