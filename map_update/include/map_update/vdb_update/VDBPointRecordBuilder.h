#pragma once

#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/VDBPointRecord.h"

#include <openvdb/points/PointDataGrid.h>

#include <vector>

namespace map_update {

class VDBPointRecordBuilder {
public:
    openvdb::points::PointDataGrid::Ptr buildFromRecords(
        const std::vector<VDBPointRecord>& sorted_records,
        const MapMetadata& metadata) const;
};

} // namespace map_update
