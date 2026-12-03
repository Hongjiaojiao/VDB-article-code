#include "TestQueryHelpers.h"

#include "map_update/metadata/JsonFile.h"
#include "vdb_query/output/QueryReportWriter.h"

#include <cassert>

int main() {
    const auto dir = query_test_helpers::tempDir("report_writer");
    const auto report_path = dir / "query_report.json";
    vdb_query::QueryReportContext context;
    context.metadata = query_test_helpers::metadata();
    context.metadata.last_update_time = 1234.5;
    context.metadata_path = (dir / "metadata.json").string();
    context.manifest_path = (dir / "manifest.json").string();
    context.config.map_id = context.metadata.map_id;
    context.config.version_id = context.metadata.version_id;
    context.config.output_path = (dir / "out.ply").string();
    context.config.report_path = report_path.string();
    context.config.query_type = vdb_query::QueryType::LocalPriorMap;
    context.has_vehicle_pose = true;
    context.vehicle_pose.x = 1.0;
    context.vehicle_pose.y = 2.0;
    context.effective_circle_range = {1.0, 2.0, 100.0, true};

    vdb_query::QueryResult result;
    result.ok = true;
    result.points.resize(2);
    result.statistics.total_manifest_tile_count = 3;
    result.statistics.selected_tile_count = 1;
    result.statistics.scanned_leaf_nodes = 1;
    result.statistics.spatial_candidate_leaf_nodes = 1;
    result.statistics.spatial_candidate_voxels = 2;
    result.statistics.spatial_candidate_records = 2;
    result.statistics.time_tested_records = 2;
    result.statistics.time_valid_records = 2;
    result.statistics.candidate_voxels_with_valid_record = 2;
    result.statistics.output_points = 2;
    result.statistics.peak_buffer_points = 2;
    result.statistics.query_time_mode = "current_active";
    result.statistics.timing.overall_query_seconds = 0.1;
    result.statistics.timing.report_write_seconds = 0.01;

    vdb_query::QueryReportWriter writer;
    assert(writer.write(report_path.string(), context, result));

    Json::Value root;
    std::string error;
    assert(map_update::JsonFile::read(report_path.string(), root, error));
    assert(root["schema_version"].asString() == "vdb_query_report_v2");
    assert(root["query_target"]["map_id"].asString() == "test_map");
    assert(root["query_target"]["version_id"].asString() == "v1");
    assert(root["query_target"]["metadata_path"].asString() ==
           context.metadata_path);
    assert(root["query_target"]["manifest_path"].asString() ==
           context.manifest_path);
    assert(root["query_target"]["metadata_last_update_time"].asDouble() ==
           1234.5);
    assert(root["resolved_time_state"]["query_time_mode"].asString() ==
           "current_active");
    assert(root["resolved_time_state"]["requested_timestamp"].isNull());
    assert(root["resolved_time_state"]["resolved_timestamp"].isNull());
    assert(root["resolved_time_state"]["active_rule"].asString() ==
           "time_end_is_positive_infinity");
    assert(root["resolved_time_state"]["historical_rule"].asString() ==
           "time_begin_lte_t_and_t_lt_time_end");
    assert(root["timing"].isMember("overall_query_seconds"));
    assert(root["candidate_statistics"].isMember("output_points"));
    assert(root["native_query"]["execution_order"].asString() ==
           "tile_leaf_voxel_space_then_record_time");
    assert(root["tile_selection"].isMember("selected_tile_count"));
    assert(root["output"].isMember("path"));
    assert(root["native_query"]["use_vdb_point_record"].asBool() == false);
    assert(root["heightgrid_interface"]["reserved"].asBool() == false);

    const auto exact_report_path = dir / "query_report_exact.json";
    context.config.report_path = exact_report_path.string();
    context.config.query_time.mode = vdb_query::QueryTimeMode::ExactTimestamp;
    context.config.query_time.timestamp = 120.25;
    result.statistics.query_time_mode = "exact_timestamp";
    result.statistics.query_time_timestamp = 120.25;
    assert(writer.write(exact_report_path.string(), context, result));

    Json::Value exact_root;
    assert(map_update::JsonFile::read(
        exact_report_path.string(), exact_root, error));
    assert(exact_root["resolved_time_state"]["query_time_mode"].asString() ==
           "exact_timestamp");
    assert(exact_root["resolved_time_state"]["requested_timestamp"].asDouble() ==
           120.25);
    assert(exact_root["resolved_time_state"]["resolved_timestamp"].asDouble() ==
           120.25);

    result.statistics.output_points = 3;
    assert(!writer.write((dir / "query_report_bad.json").string(), context, result));
}
