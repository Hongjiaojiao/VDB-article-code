#pragma once

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "map_update/metadata/MapMetadata.h"
#include "vdb_query/filter/CircleRangeFilter.h"
#include "vdb_query/filter/XYRangeFilter.h"
#include "vdb_query/model/QueryTypes.h"

#include <functional>
#include <optional>
#include <string>

namespace vdb_query {

class VDBNativePointQueryReader {
public:
    using PointConsumer = std::function<bool(const QueryResultPoint&)>;

    QueryResult queryFile(
        const std::string& vdb_path,
        const QueryTime& query_time,
        const map_update::MapMetadata& metadata,
        const initial_vdb_builder::CoordinateTransform& transform,
        const std::optional<XYRangeFilter>& xy_filter,
        const std::optional<CircleRangeFilter>& circle_filter) const;

    QueryResult scanFile(
        const std::string& vdb_path,
        const QueryTime& query_time,
        const map_update::MapMetadata& metadata,
        const initial_vdb_builder::CoordinateTransform& transform,
        const std::optional<XYRangeFilter>& xy_filter,
        const std::optional<CircleRangeFilter>& circle_filter,
        bool collect_points,
        const PointConsumer& point_consumer = {}) const;
};

} // namespace vdb_query
