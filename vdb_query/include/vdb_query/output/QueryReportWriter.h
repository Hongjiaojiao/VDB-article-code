#pragma once

#include "map_update/metadata/MapMetadata.h"
#include "vdb_query/config/VDBQueryConfig.h"
#include "vdb_query/model/QueryTypes.h"

#include <cstdint>
#include <string>

namespace vdb_query {

struct QueryReportContext {
    std::string status{"success"};
    std::string message;
    map_update::MapMetadata metadata;
    std::string metadata_path;
    std::string manifest_path;
    VDBQueryConfig config;
    XYRange effective_xy_range;
    CircleRange effective_circle_range;
    VehiclePose vehicle_pose;
    bool has_vehicle_pose{false};
    uint64_t output_bytes{0};
};

class QueryReportWriter {
public:
    bool write(
        const std::string& path,
        const QueryReportContext& context,
        const QueryResult& result);
    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace vdb_query
