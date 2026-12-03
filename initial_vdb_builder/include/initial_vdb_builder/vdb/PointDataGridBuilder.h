#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/point/RawPoint.h"

#include <openvdb/openvdb.h>
#include <openvdb/points/PointDataGrid.h>

#include <vector>

namespace initial_vdb_builder {

class PointDataGridBuilder {
public:
    explicit PointDataGridBuilder(const InitVDBConfig& config);
    openvdb::points::PointDataGrid::Ptr buildFromVoxelCoords(
        const std::vector<openvdb::Coord>& voxel_coords,
        double time_begin,
        double time_end,
        const std::vector<Rgb8>& colors = {});

private:
    InitVDBConfig config_;
};

} // namespace initial_vdb_builder

