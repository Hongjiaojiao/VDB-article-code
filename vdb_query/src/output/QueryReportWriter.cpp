#include "vdb_query/output/QueryReportWriter.h"

#include "map_update/metadata/JsonFile.h"

#include <filesystem>
#include <sys/resource.h>

namespace vdb_query {
namespace {

constexpr const char* kSchemaVersion = "vdb_query_report_v2";

Json::Value stringArray(std::initializer_list<const char*> values) {
    Json::Value array(Json::arrayValue);
    for (const auto* value : values) array.append(value);
    return array;
}

double peakRssMb() {
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) return 0.0;
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
}

bool validateClosedStatistics(
    const QueryReportContext& context,
    const QueryResult& result,
    std::string& error) {
    if (context.status != "success" || !result.ok) return true;
    const auto& s = result.statistics;
    if (s.time_tested_records != s.spatial_candidate_records) {
        error = "query statistics are not closed: time_tested_records differs from spatial_candidate_records";
        return false;
    }
    if (s.time_valid_records > s.time_tested_records) {
        error = "query statistics are not closed: time_valid_records exceeds time_tested_records";
        return false;
    }
    if (s.output_points != s.time_valid_records) {
        error = "query statistics are not closed: output_points differs from time_valid_records";
        return false;
    }
    if (s.spatial_candidate_voxels !=
        s.candidate_voxels_with_valid_record +
            s.candidate_voxels_without_valid_record) {
        error = "query statistics are not closed: candidate voxel accounting differs";
        return false;
    }
    if (!s.streaming_output_enabled &&
        s.output_points != static_cast<uint64_t>(result.points.size())) {
        error = "query statistics are not closed: buffered output_points differs from result point count";
        return false;
    }
    if (s.streaming_output_enabled && !result.points.empty()) {
        error = "query statistics are not closed: streaming result retained buffered points";
        return false;
    }
    return true;
}

} // namespace

bool QueryReportWriter::write(
    const std::string& path,
    const QueryReportContext& context,
    const QueryResult& result) {
    last_error_.clear();
    if (!validateClosedStatistics(context, result, last_error_)) {
        return false;
    }
    Json::Value root;
    root["schema_version"] = kSchemaVersion;
    root["status"] = context.status;
    if (!context.message.empty()) root["message"] = context.message;
    root["map_id"] = context.metadata.map_id;
    root["version_id"] = context.metadata.version_id;
    root["storage_mode"] = context.metadata.storage_mode;

    auto& query_target = root["query_target"];
    query_target["map_id"] = context.metadata.map_id;
    query_target["version_id"] = context.metadata.version_id;
    query_target["metadata_path"] = context.metadata_path;
    query_target["manifest_path"] = context.manifest_path;
    query_target["metadata_last_update_time"] =
        context.metadata.last_update_time;

    auto& resolved_time_state = root["resolved_time_state"];
    resolved_time_state["query_time_mode"] = result.statistics.query_time_mode;
    if (context.config.query_time.mode == QueryTimeMode::ExactTimestamp) {
        resolved_time_state["requested_timestamp"] =
            context.config.query_time.timestamp;
        resolved_time_state["resolved_timestamp"] =
            context.config.query_time.timestamp;
    } else {
        resolved_time_state["requested_timestamp"] = Json::Value(Json::nullValue);
        resolved_time_state["resolved_timestamp"] = Json::Value(Json::nullValue);
    }
    resolved_time_state["active_rule"] = "time_end_is_positive_infinity";
    resolved_time_state["historical_rule"] =
        "time_begin_lte_t_and_t_lt_time_end";
    const bool is_change_window =
        context.config.query_time.mode == QueryTimeMode::ChangeWindowAdded ||
        context.config.query_time.mode == QueryTimeMode::ChangeWindowRemoved;
    if (is_change_window) {
        resolved_time_state["window_start_timestamp"] =
            context.config.query_time.window_start_timestamp;
        resolved_time_state["window_end_timestamp"] =
            context.config.query_time.window_end_timestamp;
        resolved_time_state["change_rule"] =
            context.config.query_time.mode == QueryTimeMode::ChangeWindowAdded
                ? "inactive_at_start_and_active_at_end"
                : "active_at_start_and_inactive_at_end";
    }

    auto& query = root["query"];
    query["type"] = toString(context.config.query_type);
    query["time_mode"] = result.statistics.query_time_mode;
    query["query_time_timestamp"] =
        result.statistics.query_time_timestamp;
    if (is_change_window) {
        query["window_start_timestamp"] =
            result.statistics.window_start_timestamp;
        query["window_end_timestamp"] =
            result.statistics.window_end_timestamp;
    }
    query["current_active_rule"] = "time_end_is_infinity";
    query["exact_timestamp_rule"] = "time_begin <= t < time_end";
    query["change_window_added_rule"] =
        "inactive_at_window_start_and_active_at_window_end";
    query["change_window_removed_rule"] =
        "active_at_window_start_and_inactive_at_window_end";

    if (context.has_vehicle_pose) {
        auto& vehicle = root["vehicle_position"];
        vehicle["source"] = context.vehicle_pose.source;
        vehicle["frame_id"] = context.vehicle_pose.frame_id;
        vehicle["center_x"] = context.vehicle_pose.x;
        vehicle["center_y"] = context.vehicle_pose.y;
        vehicle["center_z"] = context.vehicle_pose.z;
        vehicle["timestamp"] = context.vehicle_pose.timestamp;
        vehicle["yaw"] = context.vehicle_pose.yaw;
    }

    auto& range = root["range"];
    if (context.effective_circle_range.enabled) {
        range["type"] = "circle";
        range["radius_meter"] = context.effective_circle_range.radius_meter;
        range["center_x"] = context.effective_circle_range.center_x;
        range["center_y"] = context.effective_circle_range.center_y;
        range["bbox_min_x"] =
            context.effective_circle_range.center_x -
            context.effective_circle_range.radius_meter;
        range["bbox_max_x"] =
            context.effective_circle_range.center_x +
            context.effective_circle_range.radius_meter;
        range["bbox_min_y"] =
            context.effective_circle_range.center_y -
            context.effective_circle_range.radius_meter;
        range["bbox_max_y"] =
            context.effective_circle_range.center_y +
            context.effective_circle_range.radius_meter;
    } else if (context.effective_xy_range.enabled) {
        range["type"] = "xy_bbox";
        range["bbox_min_x"] = context.effective_xy_range.min_x;
        range["bbox_max_x"] = context.effective_xy_range.max_x;
        range["bbox_min_y"] = context.effective_xy_range.min_y;
        range["bbox_max_y"] = context.effective_xy_range.max_y;
    } else {
        range["type"] = "global";
    }

    auto& tiles = root["tile_selection"];
    tiles["total_manifest_tile_count"] =
        Json::UInt64(result.statistics.total_manifest_tile_count);
    tiles["selected_tile_count"] =
        Json::UInt64(result.statistics.selected_tile_count);
    tiles["scanned_tiles"] =
        Json::UInt64(result.statistics.scanned_tiles);
    tiles["scanned_vdb_files"] =
        Json::UInt64(result.statistics.scanned_vdb_files);
    tiles["invalid_tile_keys"] =
        Json::UInt64(result.statistics.invalid_tile_keys);
    tiles["skipped_missing_tiles"] =
        Json::UInt64(result.statistics.skipped_missing_tiles);

    auto& points = root["candidate_statistics"];
    points["scanned_leaf_nodes"] =
        Json::UInt64(result.statistics.scanned_leaf_nodes);
    points["spatial_candidate_leaf_nodes"] =
        Json::UInt64(result.statistics.spatial_candidate_leaf_nodes);
    points["spatial_candidate_voxels"] =
        Json::UInt64(result.statistics.spatial_candidate_voxels);
    points["spatial_candidate_records"] =
        Json::UInt64(result.statistics.spatial_candidate_records);
    points["time_tested_records"] =
        Json::UInt64(result.statistics.time_tested_records);
    points["time_valid_records"] =
        Json::UInt64(result.statistics.time_valid_records);
    points["candidate_voxels_with_valid_record"] =
        Json::UInt64(result.statistics.candidate_voxels_with_valid_record);
    points["candidate_voxels_without_valid_record"] =
        Json::UInt64(result.statistics.candidate_voxels_without_valid_record);
    points["multiple_valid_record_voxels"] =
        Json::UInt64(result.statistics.multiple_valid_record_voxels);
    points["output_points"] =
        Json::UInt64(result.statistics.output_points);
    points["peak_buffer_points"] =
        Json::UInt64(result.statistics.peak_buffer_points);

    auto& output = root["output"];
    output["format"] = "binary_ply";
    output["path"] = context.config.output_path;
    output["streaming"] = result.statistics.streaming_output_enabled;
    output["fields"] = stringArray({"x", "y", "z", "red", "green", "blue"});
    output["type"] = "float_xyz_uint8_rgb";
    output["bytes"] = Json::UInt64(context.output_bytes);

    auto& heightgrid = root["heightgrid_interface"];
    heightgrid["reserved"] = false;
    heightgrid["status"] = "not_available_in_query_output";
    heightgrid["input_source"] = result.statistics.streaming_output_enabled
        ? "binary_ply_output"
        : "query_result_points";
    heightgrid["contains_voxel_coord"] = false;
    heightgrid["value_rule_future"] = "not_applicable";
    heightgrid["next_module"] = "desktop_point_cloud_mesh_builder";

    const auto& t = result.statistics.timing;
    auto& timing = root["timing"];
    timing["overall_query_seconds"] = t.overall_query_seconds;
    timing["metadata_load_seconds"] = t.metadata_load_seconds;
    timing["manifest_load_seconds"] = t.manifest_load_seconds;
    timing["planning_seconds"] = t.planning_seconds;
    timing["count_pass_seconds"] = t.count_pass_seconds;
    timing["streaming_write_pass_seconds"] = t.streaming_write_pass_seconds;
    timing["vdb_open_seconds"] = t.vdb_open_seconds;
    timing["native_traversal_seconds"] = t.native_traversal_seconds;
    timing["spatial_candidate_seconds"] = t.spatial_candidate_seconds;
    timing["time_filter_seconds"] = t.time_filter_seconds;
    timing["result_collect_seconds"] = t.result_collect_seconds;
    timing["binary_ply_write_seconds"] = t.binary_ply_write_seconds;
    timing["report_write_seconds"] = t.report_write_seconds;

    auto& native = root["native_query"];
    native["use_vdb_point_record"] = false;
    native["method"] = "openvdb_pointdatagrid_native_traversal";
    native["execution_order"] = "tile_leaf_voxel_space_then_record_time";
    root["resource_statistics"]["peak_rss_mb"] = peakRssMb();
    root["resource_statistics"]["peak_rss_source"] = "getrusage_ru_maxrss";
    root["resource_statistics"]["peak_result_buffer_points"] =
        Json::UInt64(result.statistics.peak_buffer_points);

    return map_update::JsonFile::writeAtomic(path, root, last_error_);
}

} // namespace vdb_query
