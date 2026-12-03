#pragma once

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/metadata/MapManifest.h"
#include "map_update/metadata/MapMetadata.h"
#include "vdb_query/config/VDBQueryConfig.h"
#include "vdb_query/native/VDBNativePointQueryReader.h"
#include "vdb_query/output/QueryReportWriter.h"

#include <filesystem>
#include <string>

namespace vdb_query {

class VDBQueryService {
public:
    explicit VDBQueryService(VDBQueryConfig config);
    QueryResult run();
    const std::string& lastError() const { return last_error_; }
    const QueryReportContext& reportContext() const { return report_context_; }

private:
    QueryResult runTiled(
        const std::filesystem::path& version_dir,
        const map_update::MapMetadata& metadata,
        const map_update::MapManifest& manifest,
        const initial_vdb_builder::CoordinateTransform& transform,
        const initial_vdb_builder::TilePartitioner2D& partitioner,
        QueryReportContext& context,
        bool collect_points = true,
        const VDBNativePointQueryReader::PointConsumer& point_consumer = {});
    QueryResult runSingle(
        const std::filesystem::path& version_dir,
        const map_update::MapMetadata& metadata,
        const map_update::MapManifest& manifest,
        const initial_vdb_builder::CoordinateTransform& transform,
        QueryReportContext& context,
        bool collect_points = true,
        const VDBNativePointQueryReader::PointConsumer& point_consumer = {});
    QueryResult runStreaming(
        const std::filesystem::path& version_dir,
        const map_update::MapMetadata& metadata,
        const map_update::MapManifest& manifest,
        const initial_vdb_builder::CoordinateTransform& transform,
        const initial_vdb_builder::TilePartitioner2D& partitioner,
        QueryReportContext& context);

    VDBQueryConfig config_;
    std::string last_error_;
    QueryReportContext report_context_;
};

} // namespace vdb_query
