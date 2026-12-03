#include "TestQueryHelpers.h"

#include "map_update/metadata/JsonFile.h"
#include "vdb_query/config/VDBQueryConfigLoader.h"
#include "vdb_query/service/VDBQueryService.h"

#include <cassert>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>

int main() {
    openvdb::initialize();
    const auto root = query_test_helpers::tempDir("end_to_end");
    auto metadata = query_test_helpers::metadata();
    metadata.last_update_time = 222.5;
    metadata.update_count = 2;
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    query_test_helpers::writeVersionJson(version_dir, metadata, 2);

    map_update::VDBPointRecord active_near;
    active_near.voxel_coord = {1, 1, 1};
    active_near.time_begin = 100.0;
    active_near.time_end = std::numeric_limits<double>::infinity();
    active_near.rgb_r = 11;
    active_near.rgb_g = 22;
    active_near.rgb_b = 33;
    map_update::VDBPointRecord active_far;
    active_far.voxel_coord = {8, 8, 1};
    active_far.time_begin = 100.0;
    active_far.time_end = std::numeric_limits<double>::infinity();
    map_update::VDBPointRecord expired_near;
    expired_near.voxel_coord = {2, 1, 1};
    expired_near.time_begin = 100.0;
    expired_near.time_end = 150.0;
    assert(query_test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb",
        {active_near, active_far, expired_near},
        metadata));

    map_update::VDBPointRecord other_tile;
    other_tile.voxel_coord = {11, 1, 1};
    other_tile.time_begin = 100.0;
    other_tile.time_end = std::numeric_limits<double>::infinity();
    assert(query_test_helpers::writeVDB(
        version_dir / "tiles/tile_1_0.vdb", {other_tile}, metadata));

    const auto output = root / "query_result.ply";
    const auto report = root / "query_report.json";
    const auto config_path = root / "query.yaml";
    query_test_helpers::writeText(
        config_path,
        "map:\n"
        "  map_id: test_map\n"
        "  version_id: v1\n"
        "database:\n"
        "  root_dir: " + root.string() + "\n"
        "query:\n"
        "  type: local_prior_map\n"
        "  time_mode: current_active\n"
        "local_prior_map:\n"
        "  center_source: manual\n"
        "  center_x: 1.0\n"
        "  center_y: 1.0\n"
        "  center_z: 0.0\n"
        "  radius_meter: 2.0\n"
        "output:\n"
        "  format: binary_ply\n"
        "  path: " + output.string() + "\n"
        "report:\n"
        "  path: " + report.string() + "\n");

    vdb_query::VDBQueryConfig config;
    assert(vdb_query::VDBQueryConfigLoader().load(
        config_path.string(), config).ok);
    vdb_query::VDBQueryService service(config);
    const auto result = service.run();
    assert(result.ok);
    assert(std::filesystem::exists(output));
    assert(std::filesystem::exists(report));
    assert(result.statistics.output_points == 1);
    assert(result.statistics.timing.overall_query_seconds > 0.0);
    {
        std::ifstream ply(output, std::ios::binary);
        std::string line;
        std::string header;
        while (std::getline(ply, line)) {
            header += line + "\n";
            if (line == "end_header") break;
        }
        assert(header.find("property uchar red") != std::string::npos);
        float xyz[3]{};
        std::uint8_t rgb[3]{};
        assert(ply.read(reinterpret_cast<char*>(xyz), sizeof(xyz)));
        assert(ply.read(reinterpret_cast<char*>(rgb), sizeof(rgb)));
        assert(rgb[0] == 11 && rgb[1] == 22 && rgb[2] == 33);
    }

    Json::Value root_json;
    std::string error;
    assert(map_update::JsonFile::read(report.string(), root_json, error));
    assert(root_json["schema_version"].asString() == "vdb_query_report_v2");
    assert(root_json["query_target"]["map_id"].asString() == metadata.map_id);
    assert(root_json["query_target"]["version_id"].asString() ==
           metadata.version_id);
    assert(root_json["query_target"]["metadata_path"].asString() ==
           (version_dir / "metadata.json").string());
    assert(root_json["query_target"]["manifest_path"].asString() ==
           (version_dir / "manifest.json").string());
    assert(root_json["query_target"]["metadata_last_update_time"].asDouble() ==
           metadata.last_update_time);
    assert(root_json["resolved_time_state"]["query_time_mode"].asString() ==
           "current_active");
    assert(root_json["resolved_time_state"]["requested_timestamp"].isNull());
    assert(root_json["resolved_time_state"]["resolved_timestamp"].isNull());
    assert(root_json["resolved_time_state"]["active_rule"].asString() ==
           "time_end_is_positive_infinity");
    assert(root_json["resolved_time_state"]["historical_rule"].asString() ==
           "time_begin_lte_t_and_t_lt_time_end");
    assert(root_json["candidate_statistics"]["output_points"].asUInt64() == 1);
    assert(root_json["candidate_statistics"]["spatial_candidate_voxels"].asUInt64() == 2);
    assert(root_json["candidate_statistics"]["spatial_candidate_records"].asUInt64() == 2);
    assert(root_json["candidate_statistics"]["time_tested_records"].asUInt64() == 2);
    assert(root_json["candidate_statistics"]["time_valid_records"].asUInt64() == 1);
    assert(root_json["output"]["path"].asString() == output.string());
    assert(root_json["output"]["fields"].size() == 6);
    assert(root_json["output"]["fields"][3].asString() == "red");
    assert(root_json["output"]["type"].asString() == "float_xyz_uint8_rgb");
    assert(root_json["native_query"]["use_vdb_point_record"].asBool() == false);
    assert(root_json["heightgrid_interface"]["status"].asString() ==
           "not_available_in_query_output");
    assert(root_json["timing"]["overall_query_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["vdb_open_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["native_traversal_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["time_filter_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["spatial_candidate_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["result_collect_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["binary_ply_write_seconds"].asDouble() > 0.0);
    assert(root_json["timing"]["report_write_seconds"].asDouble() > 0.0);

    const auto stream_output = root / "query_result_streaming.ply";
    const auto stream_report = root / "query_report_streaming.json";
    const auto stream_config_path = root / "query_streaming.yaml";
    query_test_helpers::writeText(
        stream_config_path,
        "map:\n"
        "  map_id: test_map\n"
        "  version_id: v1\n"
        "database:\n"
        "  root_dir: " + root.string() + "\n"
        "query:\n"
        "  type: local_prior_map\n"
        "  time_mode: current_active\n"
        "local_prior_map:\n"
        "  center_source: manual\n"
        "  center_x: 1.0\n"
        "  center_y: 1.0\n"
        "  center_z: 0.0\n"
        "  radius_meter: 2.0\n"
        "output:\n"
        "  format: binary_ply\n"
        "  path: " + stream_output.string() + "\n"
        "  streaming: true\n"
        "report:\n"
        "  path: " + stream_report.string() + "\n");

    vdb_query::VDBQueryConfig stream_config;
    assert(vdb_query::VDBQueryConfigLoader().load(
        stream_config_path.string(), stream_config).ok);
    vdb_query::VDBQueryService stream_service(stream_config);
    const auto stream_result = stream_service.run();
    assert(stream_result.ok);
    assert(stream_result.points.empty());
    assert(stream_result.statistics.output_points == 1);
    assert(stream_result.statistics.streaming_output_enabled);
    assert(stream_result.statistics.peak_buffer_points == 1);
    assert(std::filesystem::exists(stream_output));
    assert(std::filesystem::exists(stream_report));

    Json::Value stream_json;
    assert(map_update::JsonFile::read(stream_report.string(), stream_json, error));
    assert(stream_json["query_target"]["map_id"].asString() == metadata.map_id);
    assert(stream_json["query_target"]["version_id"].asString() ==
           metadata.version_id);
    assert(stream_json["query_target"]["metadata_last_update_time"].asDouble() ==
           metadata.last_update_time);
    assert(stream_json["resolved_time_state"]["query_time_mode"].asString() ==
           "current_active");
    assert(stream_json["resolved_time_state"]["requested_timestamp"].isNull());
    assert(stream_json["resolved_time_state"]["resolved_timestamp"].isNull());
    assert(stream_json["output"]["streaming"].asBool());
    assert(stream_json["output"]["path"].asString() == stream_output.string());
    assert(stream_json["candidate_statistics"]["output_points"].asUInt64() == 1);
    assert(stream_json["candidate_statistics"]["spatial_candidate_records"].asUInt64() == 2);
    assert(stream_json["candidate_statistics"]["time_tested_records"].asUInt64() == 2);
    assert(stream_json["candidate_statistics"]["time_valid_records"].asUInt64() == 1);
    assert(stream_json["candidate_statistics"]["peak_buffer_points"].asUInt64() == 1);
    assert(stream_json["heightgrid_interface"]["status"].asString() ==
           "not_available_in_query_output");
    assert(!stream_json["heightgrid_interface"]["contains_voxel_coord"].asBool());
    assert(stream_json["timing"]["count_pass_seconds"].asDouble() == 0.0);
    assert(stream_json["timing"]["streaming_write_pass_seconds"].asDouble() > 0.0);

    const auto exact_output = root / "query_result_exact.ply";
    const auto exact_report = root / "query_report_exact.json";
    const auto exact_config_path = root / "query_exact.yaml";
    query_test_helpers::writeText(
        exact_config_path,
        "map:\n"
        "  map_id: test_map\n"
        "  version_id: v1\n"
        "database:\n"
        "  root_dir: " + root.string() + "\n"
        "query:\n"
        "  type: local_prior_map\n"
        "  time_mode: exact_timestamp\n"
        "  query_time_timestamp: 120.0\n"
        "local_prior_map:\n"
        "  center_source: manual\n"
        "  center_x: 1.0\n"
        "  center_y: 1.0\n"
        "  center_z: 0.0\n"
        "  radius_meter: 2.0\n"
        "output:\n"
        "  format: binary_ply\n"
        "  path: " + exact_output.string() + "\n"
        "report:\n"
        "  path: " + exact_report.string() + "\n");

    vdb_query::VDBQueryConfig exact_config;
    assert(vdb_query::VDBQueryConfigLoader().load(
        exact_config_path.string(), exact_config).ok);
    vdb_query::VDBQueryService exact_service(exact_config);
    const auto exact_result = exact_service.run();
    assert(exact_result.ok);
    assert(exact_result.statistics.output_points == 2);
    assert(std::filesystem::exists(exact_output));
    assert(std::filesystem::exists(exact_report));

    Json::Value exact_json;
    assert(map_update::JsonFile::read(exact_report.string(), exact_json, error));
    assert(exact_json["query_target"]["map_id"].asString() == metadata.map_id);
    assert(exact_json["query_target"]["version_id"].asString() ==
           metadata.version_id);
    assert(exact_json["query_target"]["metadata_last_update_time"].asDouble() ==
           metadata.last_update_time);
    assert(exact_json["resolved_time_state"]["query_time_mode"].asString() ==
           "exact_timestamp");
    assert(exact_json["resolved_time_state"]["requested_timestamp"].asDouble() ==
           120.0);
    assert(exact_json["resolved_time_state"]["resolved_timestamp"].asDouble() ==
           120.0);
    assert(exact_json["candidate_statistics"]["output_points"].asUInt64() == 2);
    assert(exact_json["candidate_statistics"]["spatial_candidate_records"].asUInt64() == 2);
    assert(exact_json["candidate_statistics"]["time_tested_records"].asUInt64() == 2);
    assert(exact_json["candidate_statistics"]["time_valid_records"].asUInt64() == 2);
    assert(exact_json["output"]["path"].asString() == exact_output.string());

    const auto change_output = root / "query_change_removed.ply";
    const auto change_report = root / "query_change_removed.json";
    const auto change_config_path = root / "query_change_removed.yaml";
    query_test_helpers::writeText(
        change_config_path,
        "map:\n"
        "  map_id: test_map\n"
        "  version_id: v1\n"
        "database:\n"
        "  root_dir: " + root.string() + "\n"
        "query:\n"
        "  type: local_prior_map\n"
        "  time_mode: change_window_removed\n"
        "  window_start_timestamp: 120.0\n"
        "  window_end_timestamp: 200.0\n"
        "local_prior_map:\n"
        "  center_source: manual\n"
        "  center_x: 1.0\n"
        "  center_y: 1.0\n"
        "  center_z: 0.0\n"
        "  radius_meter: 2.0\n"
        "output:\n"
        "  format: binary_ply\n"
        "  path: " + change_output.string() + "\n"
        "report:\n"
        "  path: " + change_report.string() + "\n");
    vdb_query::VDBQueryConfig change_config;
    assert(vdb_query::VDBQueryConfigLoader().load(
        change_config_path.string(), change_config).ok);
    vdb_query::VDBQueryService change_service(change_config);
    const auto change_result = change_service.run();
    assert(change_result.ok);
    assert(change_result.statistics.output_points == 1);
    Json::Value change_json;
    assert(map_update::JsonFile::read(
        change_report.string(), change_json, error));
    assert(change_json["query"]["time_mode"].asString() ==
           "change_window_removed");
    assert(change_json["query"]["window_start_timestamp"].asDouble() == 120.0);
    assert(change_json["query"]["window_end_timestamp"].asDouble() == 200.0);
    assert(change_json["resolved_time_state"]["change_rule"].asString() ==
           "active_at_start_and_inactive_at_end");
}
