#include "vdb_query/service/VDBQueryService.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/metadata/ManifestReader.h"
#include "map_update/metadata/MetadataReader.h"
#include "vdb_query/filter/CircleRangeFilter.h"
#include "vdb_query/filter/XYRangeFilter.h"
#include "vdb_query/native/VDBNativePointQueryReader.h"
#include "vdb_query/output/BinaryPlyQueryResultWriter.h"
#include "vdb_query/planner/QueryPlanners.h"
#include "vdb_query/timing/ScopedTimer.h"
#include "vdb_query/vehicle_pose/VehiclePoseProvider.h"

#include <openvdb/openvdb.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointDataGrid.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <optional>
#include <utility>

namespace vdb_query {
namespace {

using Clock = std::chrono::steady_clock;

double elapsed(const Clock::time_point& start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

void mergeQueryResult(QueryResult& dst, QueryResult&& src) {
    dst.statistics.scanned_leaf_nodes += src.statistics.scanned_leaf_nodes;
    dst.statistics.spatial_candidate_leaf_nodes +=
        src.statistics.spatial_candidate_leaf_nodes;
    dst.statistics.spatial_candidate_voxels += src.statistics.spatial_candidate_voxels;
    dst.statistics.spatial_candidate_records += src.statistics.spatial_candidate_records;
    dst.statistics.time_tested_records += src.statistics.time_tested_records;
    dst.statistics.time_valid_records += src.statistics.time_valid_records;
    dst.statistics.candidate_voxels_with_valid_record +=
        src.statistics.candidate_voxels_with_valid_record;
    dst.statistics.candidate_voxels_without_valid_record +=
        src.statistics.candidate_voxels_without_valid_record;
    dst.statistics.multiple_valid_record_voxels +=
        src.statistics.multiple_valid_record_voxels;
    dst.statistics.output_points += src.statistics.output_points;
    dst.statistics.peak_buffer_points = std::max(
        dst.statistics.peak_buffer_points, src.statistics.peak_buffer_points);
    dst.statistics.scanned_vdb_files += src.statistics.scanned_vdb_files;
    dst.statistics.streaming_output_enabled =
        dst.statistics.streaming_output_enabled ||
        src.statistics.streaming_output_enabled;
    dst.statistics.timing.count_pass_seconds +=
        src.statistics.timing.count_pass_seconds;
    dst.statistics.timing.streaming_write_pass_seconds +=
        src.statistics.timing.streaming_write_pass_seconds;
    dst.statistics.timing.vdb_open_seconds +=
        src.statistics.timing.vdb_open_seconds;
    dst.statistics.timing.native_traversal_seconds +=
        src.statistics.timing.native_traversal_seconds;
    dst.statistics.timing.spatial_candidate_seconds +=
        src.statistics.timing.spatial_candidate_seconds;
    dst.statistics.timing.time_filter_seconds +=
        src.statistics.timing.time_filter_seconds;
    dst.statistics.timing.result_collect_seconds +=
        src.statistics.timing.result_collect_seconds;
    dst.points.insert(
        dst.points.end(),
        std::make_move_iterator(src.points.begin()),
        std::make_move_iterator(src.points.end()));
    if (!dst.points.empty()) {
        dst.statistics.peak_buffer_points = std::max<uint64_t>(
            dst.statistics.peak_buffer_points, dst.points.size());
    }
}

bool readPose(const VDBQueryConfig& config, VehiclePose& pose, std::string& error) {
    if (config.local_prior_center_source == "manual") {
        ManualVehiclePoseProvider provider(config.manual_pose);
        if (!provider.getPose(pose)) {
            error = provider.lastError();
            return false;
        }
        return true;
    }
    JsonVehiclePoseProvider provider(config.pose_json_path);
    if (!provider.getPose(pose)) {
        error = provider.lastError();
        return false;
    }
    return true;
}

} // namespace

VDBQueryService::VDBQueryService(VDBQueryConfig config)
    : config_(std::move(config)) {}

QueryResult VDBQueryService::run() {
    const auto overall_start = Clock::now();
    last_error_.clear();
    QueryResult result;
    result.statistics.query_time_mode = toString(config_.query_time.mode);
    result.statistics.query_time_timestamp = config_.query_time.timestamp;
    result.statistics.window_start_timestamp =
        config_.query_time.window_start_timestamp;
    result.statistics.window_end_timestamp =
        config_.query_time.window_end_timestamp;

    openvdb::initialize();
    if (!openvdb::points::PointDataGrid::isRegistered()) {
        openvdb::points::PointDataGrid::registerGrid();
    }
    openvdb::points::TypedAttributeArray<uint8_t>::registerType();

    const std::filesystem::path version_dir =
        std::filesystem::path(config_.vdb_database_root) / config_.map_id /
        "versions" / config_.version_id;
    const auto metadata_path = version_dir / "metadata.json";
    const auto manifest_path = version_dir / "manifest.json";

    map_update::MapMetadata metadata;
    {
        ScopedTimer timer(result.statistics.timing.metadata_load_seconds);
        const auto read = map_update::MetadataReader().read(
            metadata_path.string(), metadata);
        if (!read.ok) {
            result.message = read.message;
            last_error_ = result.message;
            return result;
        }
    }

    map_update::MapManifest manifest;
    {
        ScopedTimer timer(result.statistics.timing.manifest_load_seconds);
        const auto read = map_update::ManifestReader().read(
            manifest_path.string(), manifest);
        if (!read.ok) {
            result.message = read.message;
            last_error_ = result.message;
            return result;
        }
    }

    if (metadata.map_id != config_.map_id ||
        metadata.version_id != config_.version_id ||
        manifest.latest_version != config_.version_id ||
        metadata.storage_mode != manifest.storage_mode) {
        result.message = "config, metadata and manifest identify different map versions";
        last_error_ = result.message;
        return result;
    }

    initial_vdb_builder::CoordinateTransform transform(
        metadata.origin_x, metadata.origin_y, metadata.origin_z,
        metadata.voxel_size);
    initial_vdb_builder::TilePartitioner2D partitioner(
        metadata.voxel_size,
        metadata.tile_size_x_meter > 0.0
            ? metadata.tile_size_x_meter
            : metadata.voxel_size,
        metadata.tile_size_y_meter > 0.0
            ? metadata.tile_size_y_meter
            : metadata.voxel_size);

    report_context_ = {};
    report_context_.metadata = metadata;
    report_context_.metadata_path = metadata_path.string();
    report_context_.manifest_path = manifest_path.string();
    report_context_.config = config_;

    const QueryTiming setup_timing = result.statistics.timing;
    result = config_.output_streaming
        ? runStreaming(version_dir, metadata, manifest, transform, partitioner,
                       report_context_)
        : (metadata.storage_mode == "tiled"
            ? runTiled(version_dir, metadata, manifest, transform, partitioner,
                       report_context_)
            : runSingle(version_dir, metadata, manifest, transform,
                        report_context_));
    result.statistics.timing.metadata_load_seconds =
        setup_timing.metadata_load_seconds;
    result.statistics.timing.manifest_load_seconds =
        setup_timing.manifest_load_seconds;

    if (result.ok && !config_.output_streaming) {
        BinaryPlyQueryResultWriter writer;
        {
            ScopedTimer timer(result.statistics.timing.binary_ply_write_seconds);
            if (!writer.write(config_.output_path, result.points)) {
                result.ok = false;
                result.message = writer.lastError();
            }
        }
        if (result.ok && std::filesystem::exists(config_.output_path)) {
            report_context_.output_bytes =
                std::filesystem::file_size(config_.output_path);
        }
    }

    report_context_.status = result.ok ? "success" : "failed";
    report_context_.message = result.message;
    result.statistics.timing.overall_query_seconds = elapsed(overall_start);
    bool report_ok = false;
    std::string report_error;
    {
        QueryReportWriter report_writer;
        const auto report_start = Clock::now();
        report_ok = report_writer.write(config_.report_path, report_context_, result);
        report_error = report_writer.lastError();
        result.statistics.timing.report_write_seconds = elapsed(report_start);
    }
    result.statistics.timing.overall_query_seconds = elapsed(overall_start);
    if (!report_ok) {
        result.ok = false;
        result.message = "failed to write query report: " + report_error;
    } else {
        QueryReportWriter report_writer;
        if (!report_writer.write(config_.report_path, report_context_, result)) {
            result.ok = false;
            result.message =
                "failed to finalize query report: " + report_writer.lastError();
        }
    }

    if (!result.ok) last_error_ = result.message;
    return result;
}

QueryResult VDBQueryService::runStreaming(
    const std::filesystem::path& version_dir,
    const map_update::MapMetadata& metadata,
    const map_update::MapManifest& manifest,
    const initial_vdb_builder::CoordinateTransform& transform,
    const initial_vdb_builder::TilePartitioner2D& partitioner,
    QueryReportContext& context) {
    // 按 leaf/batch 单遍扫描并逐点写出；结束后回填固定宽度的 PLY vertex 数量字段。
    // 这样保持低内存和相同点顺序，同时避免为 header 进行第二次完整 VDB 扫描。
    BinaryPlyQueryResultWriter writer;
    const auto write_start = Clock::now();
    double writer_io_seconds = 0.0;
    const auto open_start = Clock::now();
    if (!writer.openUnknownCount(config_.output_path)) {
        QueryResult result;
        result.message = writer.lastError();
        return result;
    }
    writer_io_seconds += elapsed(open_start);

    const auto consumer = [&writer](const QueryResultPoint& point) {
        return writer.writePoint(point);
    };
    QueryResult result = metadata.storage_mode == "tiled"
        ? runTiled(version_dir, metadata, manifest, transform, partitioner,
                   context, false, consumer)
        : runSingle(version_dir, metadata, manifest, transform, context, false,
                    consumer);

    const auto close_start = Clock::now();
    const bool close_ok = writer.close();
    writer_io_seconds += elapsed(close_start);
    writer_io_seconds += result.statistics.timing.result_collect_seconds;
    result.statistics.timing.streaming_write_pass_seconds =
        elapsed(write_start);
    result.statistics.timing.binary_ply_write_seconds =
        writer_io_seconds;
    result.statistics.streaming_output_enabled = true;

    if (!result.ok) {
        result.ok = false;
        result.message = writer.lastError().empty()
            ? result.message
            : writer.lastError();
        return result;
    }
    if (!close_ok) {
        result.ok = false;
        result.message = writer.lastError();
        return result;
    }
    if (writer.writtenVertexCount() != result.statistics.output_points) {
        result.ok = false;
        result.message =
            "streaming query point count differs from written PLY vertex count";
        return result;
    }
    if (std::filesystem::exists(config_.output_path)) {
        context.output_bytes = std::filesystem::file_size(config_.output_path);
    }
    result.points.clear();
    result.ok = true;
    return result;
}

QueryResult VDBQueryService::runTiled(
    const std::filesystem::path& version_dir,
    const map_update::MapMetadata& metadata,
    const map_update::MapManifest& manifest,
    const initial_vdb_builder::CoordinateTransform& transform,
    const initial_vdb_builder::TilePartitioner2D& partitioner,
    QueryReportContext& context,
    bool collect_points,
    const VDBNativePointQueryReader::PointConsumer& point_consumer) {
    QueryResult result;
    result.ok = true;
    result.statistics.query_time_mode = toString(config_.query_time.mode);
    result.statistics.query_time_timestamp = config_.query_time.timestamp;
    result.statistics.window_start_timestamp =
        config_.query_time.window_start_timestamp;
    result.statistics.window_end_timestamp =
        config_.query_time.window_end_timestamp;
    result.statistics.total_manifest_tile_count = manifest.tiles.size();

    QueryPlan plan;
    std::optional<XYRangeFilter> xy_filter;
    std::optional<CircleRangeFilter> circle_filter;
    {
        ScopedTimer timer(result.statistics.timing.planning_seconds);
        switch (config_.query_type) {
        case QueryType::GlobalMap:
            plan = GlobalQueryPlanner().plan(manifest, version_dir);
            break;
        case QueryType::LocalXYRange:
            plan = LocalXYQueryPlanner().plan(
                config_.local_xy, manifest, version_dir, transform, partitioner);
            xy_filter = XYRangeFilter(plan.xy_range);
            context.effective_xy_range = plan.xy_range;
            break;
        case QueryType::TileList:
            plan = TileQueryPlanner().plan(
                config_.tile_keys, manifest, version_dir);
            break;
        case QueryType::LocalPriorMap: {
            VehiclePose pose;
            std::string error;
            if (!readPose(config_, pose, error)) {
                result.ok = false;
                result.message = error;
                return result;
            }
            plan = LocalPriorMapPlanner().plan(
                pose, config_.local_prior_radius_meter, manifest, version_dir,
                transform, partitioner);
            xy_filter = XYRangeFilter(plan.xy_range);
            circle_filter = CircleRangeFilter(plan.circle_range);
            context.effective_xy_range = plan.xy_range;
            context.effective_circle_range = plan.circle_range;
            context.vehicle_pose = pose;
            context.has_vehicle_pose = true;
            break;
        }
        }
    }
    result.statistics.invalid_tile_keys = plan.invalid_tile_keys;
    result.statistics.selected_tile_count = plan.tasks.size();

    VDBNativePointQueryReader reader;
    for (const auto& task : plan.tasks) {
        if (!std::filesystem::is_regular_file(task.vdb_path)) {
            ++result.statistics.skipped_missing_tiles;
            continue;
        }
        QueryResult part = reader.scanFile(
            task.vdb_path, config_.query_time, metadata, transform,
            xy_filter, circle_filter, collect_points, point_consumer);
        if (!part.ok) {
            result.ok = false;
            result.message = part.message;
            return result;
        }
        ++result.statistics.scanned_tiles;
        mergeQueryResult(result, std::move(part));
    }
    if (collect_points) result.statistics.output_points = result.points.size();
    return result;
}

QueryResult VDBQueryService::runSingle(
    const std::filesystem::path& version_dir,
    const map_update::MapMetadata& metadata,
    const map_update::MapManifest& manifest,
    const initial_vdb_builder::CoordinateTransform& transform,
    QueryReportContext& context,
    bool collect_points,
    const VDBNativePointQueryReader::PointConsumer& point_consumer) {
    QueryResult result;
    result.ok = true;
    result.statistics.query_time_mode = toString(config_.query_time.mode);
    result.statistics.query_time_timestamp = config_.query_time.timestamp;
    result.statistics.window_start_timestamp =
        config_.query_time.window_start_timestamp;
    result.statistics.window_end_timestamp =
        config_.query_time.window_end_timestamp;
    if (config_.query_type == QueryType::TileList) {
        result.ok = false;
        result.message = "tile_list query is only valid in tiled storage mode";
        return result;
    }

    std::optional<XYRangeFilter> xy_filter;
    std::optional<CircleRangeFilter> circle_filter;
    if (config_.query_type == QueryType::LocalXYRange) {
        xy_filter = XYRangeFilter(config_.local_xy);
        context.effective_xy_range = config_.local_xy;
    } else if (config_.query_type == QueryType::LocalPriorMap) {
        VehiclePose pose;
        std::string error;
        if (!readPose(config_, pose, error)) {
            result.ok = false;
            result.message = error;
            return result;
        }
        XYRange bbox;
        bbox.enabled = true;
        bbox.min_x = pose.x - config_.local_prior_radius_meter;
        bbox.max_x = pose.x + config_.local_prior_radius_meter;
        bbox.min_y = pose.y - config_.local_prior_radius_meter;
        bbox.max_y = pose.y + config_.local_prior_radius_meter;
        context.effective_xy_range = bbox;
        context.effective_circle_range =
            {pose.x, pose.y, config_.local_prior_radius_meter, true};
        context.vehicle_pose = pose;
        context.has_vehicle_pose = true;
        xy_filter = XYRangeFilter(bbox);
        circle_filter = CircleRangeFilter(context.effective_circle_range);
    }

    const std::string path =
        (version_dir / manifest.single_vdb_relative_path).string();
    if (!std::filesystem::is_regular_file(path)) {
        result.ok = false;
        result.message = "single VDB file does not exist: " + path;
        result.statistics.skipped_missing_tiles = 1;
        return result;
    }
    VDBNativePointQueryReader reader;
    QueryResult part = reader.scanFile(
        path, config_.query_time, metadata, transform, xy_filter, circle_filter,
        collect_points, point_consumer);
    if (!part.ok) return part;
    mergeQueryResult(result, std::move(part));
    result.statistics.selected_tile_count = 1;
    if (collect_points) result.statistics.output_points = result.points.size();
    return result;
}

} // namespace vdb_query
