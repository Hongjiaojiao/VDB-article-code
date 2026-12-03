#include "multi_source_fusion/MultiSourceFusion.h"
#include "multi_source_fusion/internal/Utils.h"

#include <cassert>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

using multi_source_fusion::CoordinateContract;
using multi_source_fusion::FusionConfig;
using multi_source_fusion::FusionResult;
using multi_source_fusion::PointXYZ;
using multi_source_fusion::SourceInput;
using multi_source_fusion::SourceMetadataBuildConfig;
using multi_source_fusion::VoxelKey;

fs::path testRoot(const std::string& name) {
    const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    fs::path root = fs::temp_directory_path() /
                    ("multi_source_fusion_" + name + "_" + std::to_string(stamp));
    fs::create_directories(root);
    return root;
}

Json::Value targetMetadata(double voxel_size = 1.0) {
    Json::Value root;
    root["map_id"] = "map";
    root["version_id"] = "v1";
    root["voxel_size"] = voxel_size;
    root["last_update_time"] = 10.0;
    root["coordinate"]["mode"] = "openvdb_transform";
    root["coordinate"]["origin_semantic"] = "world_position_of_index_0_center";
    root["coordinate"]["voxel_index_rule"] = "nearest_integer_center";
    root["coordinate"]["half_voxel_tie_rule"] = "toward_positive_index";
    root["coordinate"]["origin_x"] = 0.0;
    root["coordinate"]["origin_y"] = 0.0;
    root["coordinate"]["origin_z"] = 0.0;
    Json::Value matrix(Json::arrayValue);
    for (int r = 0; r < 4; ++r) {
        Json::Value row(Json::arrayValue);
        for (int c = 0; c < 4; ++c) row.append(0.0);
        matrix.append(row);
    }
    matrix[0][0] = voxel_size;
    matrix[1][1] = voxel_size;
    matrix[2][2] = voxel_size;
    matrix[3][3] = 1.0;
    root["coordinate"]["index_to_world_matrix"] = matrix;
    return root;
}

void writeText(const fs::path& path, const std::string& text) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    out << text;
    assert(out.good());
}

fs::path writeTargetMetadata(const fs::path& root) {
    const fs::path path = root / "metadata.json";
    multi_source_fusion::writeJsonFileAtomic(path, targetMetadata());
    return path;
}

void writeObservationReport(
    const fs::path& path,
    const std::string& source_id,
    const fs::path& observations_path,
    double raw_start,
    double raw_end,
    std::uint64_t records) {
    Json::Value report;
    report["schema_version"] = "observation_export_report_v1";
    report["status"] = "success";
    report["source_id"] = source_id;
    report["observation_output_path"] = observations_path.string();
    report["observation_format"] = "bin";
    report["time_coverage"]["raw_effective_start"] = raw_start;
    report["time_coverage"]["raw_effective_end"] = raw_end;
    report["time_coverage"]["raw_effective_duration"] = raw_end - raw_start;
    report["statistics"]["observation_records_written"] = Json::UInt64(records);
    multi_source_fusion::writeJsonFileAtomic(path, report);
}

struct TestObservationRecord {
    std::int32_t voxel_i = 0;
    std::int32_t voxel_j = 0;
    std::int32_t voxel_k = 0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double t_obs = 0.0;
    double lidar_x = 0.0;
    double lidar_y = 0.0;
    double lidar_z = 0.0;
    double distance = 0.0;
};

void writeObservationsBinV2(
    const fs::path& path,
    const std::vector<TestObservationRecord>& records) {
    fs::create_directories(path.parent_path());
    std::ofstream bin(path, std::ios::binary);
    const std::string magic = "MSF_OBS_BIN_V2\n";
    bin.write(magic.data(), static_cast<std::streamsize>(magic.size()));
    for (const auto& record : records) {
        const std::int32_t voxel_values[4] = {
            record.voxel_i, record.voxel_j, record.voxel_k, 0};
        const double values[8] = {
            record.x, record.y, record.z, record.t_obs,
            record.lidar_x, record.lidar_y, record.lidar_z, record.distance};
        bin.write(reinterpret_cast<const char*>(voxel_values), sizeof(voxel_values));
        bin.write(reinterpret_cast<const char*>(values), sizeof(values));
    }
    assert(bin.good());
}

void writeSourceBuildConfig(
    const fs::path& path,
    const std::string& source_id,
    int source_mask,
    const fs::path& metadata,
    const fs::path& observations,
    const fs::path& added_pcd,
    const fs::path& removed_pcd,
    const fs::path& summary_json,
    const fs::path& added_metadata,
    const fs::path& removed_metadata,
    const fs::path& loader_report,
    const fs::path& truck_report,
    const std::string& records_format,
    double T_end,
    double task_offset,
    double source_scale = 1.0,
    double lambda_distance = 30.0,
    double lambda_time = 60.0) {
    fs::create_directories(path.parent_path());
    std::ofstream out(path);
    out
        << "source:\n"
        << "  source_id: " << source_id << "\n"
        << "  source_mask: " << source_mask << "\n"
        << "  observations_path: " << observations.string() << "\n"
        << "change:\n"
        << "  added_pcd: " << added_pcd.string() << "\n"
        << "  removed_pcd: " << removed_pcd.string() << "\n"
        << "  summary_json: " << summary_json.string() << "\n"
        << "map:\n"
        << "  metadata_path: " << metadata.string() << "\n"
        << "fusion_task:\n"
        << "  T_start: 0.0\n"
        << "  T_end: " << T_end << "\n"
        << "  time_reference: T_end\n"
        << "time_alignment:\n"
        << "  alignment_id: pile3_2_global_task_time_v1\n"
        << "  mode: global_source_offset\n"
        << "  out_of_window_policy: error\n"
        << "sources:\n"
        << "  - source_id: loader\n"
        << "    observation_export_report: " << loader_report.string() << "\n"
        << "    task_start_offset_seconds: " << task_offset << "\n"
        << "    scale: " << source_scale << "\n"
        << "  - source_id: truck\n"
        << "    observation_export_report: " << truck_report.string() << "\n"
        << "    task_start_offset_seconds: " << task_offset << "\n"
        << "confidence:\n"
        << "  lambda_time: " << lambda_time << "\n"
        << "  lambda_distance: " << lambda_distance << "\n"
        << "  support_cell_size: 1.0\n"
        << "  height_axis: z\n"
        << "  removed_support_aggregation: max\n"
        << "  missing_removed_support_policy: error\n"
        << "  missing_added_observation_policy: error\n"
        << "outputs:\n"
        << "  metadata_record_format: " << records_format << "\n"
        << "  added_metadata: " << added_metadata.string() << "\n"
        << "  removed_metadata: " << removed_metadata.string() << "\n";
    assert(out.good());
}

PointXYZ center(const CoordinateContract& contract, int x, int y, int z) {
    return contract.voxelToWorld({x, y, z});
}

Json::Value recordJson(
    const CoordinateContract& contract,
    const VoxelKey& voxel,
    double confidence,
    const std::string& confidence_source,
    const std::string& status = "ok",
    int region_id = -1,
    bool boundary_refine = false) {
    const PointXYZ p = contract.voxelToWorld(voxel);
    Json::Value record;
    record["voxel_i"] = voxel.x;
    record["voxel_j"] = voxel.y;
    record["voxel_k"] = voxel.z;
    record["voxel_key"] = voxel.str();
    record["x"] = p.x;
    record["y"] = p.y;
    record["z"] = p.z;
    record["observed_x"] = p.x;
    record["observed_y"] = p.y;
    record["observed_z"] = p.z;
    record["t_obs"] = 100.0;
    record["distance"] = 1.0;
    record["C_dist"] = confidence;
    record["C_time"] = 1.0;
    record["C_point"] = confidence;
    record["confidence_source"] = confidence_source;
    record["confidence_status"] = status;
    if (region_id >= 0) {
        record["region_id"] = region_id;
        record["boundary_refine"] = boundary_refine;
    }
    Json::Value pose;
    pose["frame_id"] = "map";
    pose["x"] = 0.0;
    pose["y"] = 0.0;
    pose["z"] = 0.0;
    pose["qx"] = 0.0;
    pose["qy"] = 0.0;
    pose["qz"] = 0.0;
    pose["qw"] = 1.0;
    record["lidar_pose"] = pose;
    return record;
}

void writeSourceMetadata(
    const fs::path& path,
    const CoordinateContract& contract,
    const std::string& source_id,
    int source_mask,
    const std::string& change_type,
    const std::vector<std::pair<VoxelKey, double>>& records,
    const std::string& time_reference = "T_end",
    const std::string& missing_status = "",
    const std::string& records_format = "json") {
    Json::Value root;
    root["schema_version"] = "multi_source_fusion_source_metadata_v2";
    root["map_id"] = "map";
    root["target_version_id"] = "v1";
    root["coordinate_contract_source"] = "target_version_metadata";
    root["coordinate_contract_hash"] = contract.hash;
    root["source_id"] = source_id;
    root["source_mask"] = source_mask;
    root["change_type"] = change_type;
    root["T_start"] = 0.0;
    root["T_end"] = 100.0;
    root["time_reference"] = time_reference;
    root["confidence_config_id"] = "paper_3_3_2_time_distance_v1";
    root["confidence_params"]["lambda_time"] = 60.0;
    root["confidence_params"]["lambda_distance"] = 30.0;
    Json::Value object(Json::objectValue);
    const fs::path records_path = path.parent_path() / (path.stem().string() + ".records.jsonl");
    std::ofstream jsonl;
    if (records_format == "jsonl") jsonl.open(records_path);
    for (const auto& [voxel, confidence] : records) {
        const std::string status = missing_status.empty() ? "ok" : missing_status;
        const std::string source = change_type == "added"
            ? "direct_b_observation"
            : (status == "missing_support" ? "b_support_cell_missing" : "b_support_cell_max");
        const Json::Value record = recordJson(
            contract, voxel, confidence, source, status, change_type == "removed" ? 7 : -1);
        if (records_format == "jsonl") {
            Json::StreamWriterBuilder builder;
            builder["indentation"] = "";
            std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
            writer->write(record, &jsonl);
            jsonl << '\n';
        } else {
            object[voxel.str()] = record;
        }
    }
    if (records_format == "jsonl") {
        jsonl.close();
        assert(jsonl.good());
        root["records_format"] = "jsonl";
        root["records_path"] = records_path.string();
        root["records_count"] = Json::UInt64(records.size());
        root["records"] = Json::objectValue;
    } else {
        root["records"] = object;
    }
    multi_source_fusion::writeJsonFileAtomic(path, root);
}

SourceInput writeSource(
    const fs::path& root,
    const CoordinateContract& contract,
    const std::string& source_id,
    int source_mask,
    const std::vector<std::pair<VoxelKey, double>>& added,
    const std::vector<std::pair<VoxelKey, double>>& removed,
    const std::string& time_reference = "T_end",
    const std::string& removed_status = "") {
    const fs::path dir = root / source_id;
    fs::create_directories(dir);
    std::vector<PointXYZ> added_points;
    for (const auto& [voxel, _] : added) added_points.push_back(contract.voxelToWorld(voxel));
    std::vector<PointXYZ> removed_points;
    for (const auto& [voxel, _] : removed) removed_points.push_back(contract.voxelToWorld(voxel));
    SourceInput input;
    input.source_id = source_id;
    input.source_mask = source_mask;
    input.added_pcd = dir / "added.pcd";
    input.removed_pcd = dir / "removed.pcd";
    input.added_metadata = dir / "added.json";
    input.removed_metadata = dir / "removed.json";
    multi_source_fusion::writePcdXYZ(input.added_pcd, added_points);
    multi_source_fusion::writePcdXYZ(input.removed_pcd, removed_points);
    writeSourceMetadata(
        input.added_metadata, contract, source_id, source_mask,
        "added", added, time_reference);
    writeSourceMetadata(
        input.removed_metadata, contract, source_id, source_mask,
        "removed", removed, time_reference, removed_status);
    return input;
}

FusionConfig baseFusionConfig(const fs::path& root, const fs::path& metadata) {
    FusionConfig config;
    config.map_id = "map";
    config.target_version_id = "v1";
    config.metadata_path = metadata;
    config.task_id = "test_task";
    config.T_start = 0.0;
    config.T_end = 100.0;
    config.time_reference = "T_end";
    config.confidence_mode = "time_distance";
    config.tau_source_evidence = 0.01;
    config.tau_add = 0.40;
    config.tau_remove = 0.50;
    config.tau_conflict = 0.20;
    config.isolated_neighbor_threshold = 0;
    config.report_mode = "full";
    config.map_update_time_mode = "after_last_update";
    config.fused_added_points = root / "out" / "added.pcd";
    config.fused_removed_points = root / "out" / "removed.pcd";
    config.fused_all_with_attr = root / "out" / "all.pcd";
    config.conflict_voxels = root / "out" / "conflict.pcd";
    config.fusion_report = root / "out" / "report.json";
    return config;
}

void fillReportCounts(
    Json::Value& report,
    std::uint64_t total,
    std::uint64_t added,
    std::uint64_t removed,
    std::uint64_t conflicts,
    std::uint64_t insufficient_evidence,
    std::uint64_t excluded_added,
    std::uint64_t excluded_removed,
    std::uint64_t output_added,
    std::uint64_t output_removed,
    std::uint64_t output_conflicts) {
    report["schema_version"] = "multi_source_fusion_report_v2";
    report["total_evidence_voxels"] = Json::UInt64(total);
    report["fused_added_voxels"] = Json::UInt64(added);
    report["fused_removed_voxels"] = Json::UInt64(removed);
    report["conflict_voxels"] = Json::UInt64(conflicts);
    report["insufficient_evidence_voxels"] = Json::UInt64(insufficient_evidence);
    report["excluded_added_voxels"] = Json::UInt64(excluded_added);
    report["excluded_removed_voxels"] = Json::UInt64(excluded_removed);
    report["output_counts"]["fused_added_points"] = Json::UInt64(output_added);
    report["output_counts"]["fused_removed_points"] = Json::UInt64(output_removed);
    report["output_counts"]["conflict_points"] = Json::UInt64(output_conflicts);
}

void assertTimingPresent(const Json::Value& report) {
    const std::vector<std::string> keys = {
        "config_load_seconds",
        "source_input_load_seconds",
        "input_validation_seconds",
        "evidence_table_build_seconds",
        "fusion_decision_seconds",
        "isolated_noise_analysis_seconds",
        "output_write_seconds",
        "report_write_seconds",
        "overall_fusion_seconds"};
    assert(report["timing"].isObject());
    for (const auto& key : keys) {
        assert(report["timing"].isMember(key));
        assert(report["timing"][key].asDouble() >= 0.0);
    }
}


template <typename Fn>
void expectThrows(Fn&& fn, const std::string& needle) {
    try {
        fn();
    } catch (const std::exception& e) {
        const std::string message = e.what();
        if (message.find(needle) != std::string::npos) return;
        std::cerr << "unexpected exception: " << message << "\n";
        assert(false);
    }
    std::cerr << "expected exception containing: " << needle << "\n";
    assert(false);
}

void test_coordinate_contract_hash() {
    const fs::path root = testRoot("coordinate");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract a = multi_source_fusion::loadCoordinateContract(metadata);
    const CoordinateContract b = multi_source_fusion::loadCoordinateContract(metadata);
    assert(a.hash == b.hash);
    assert(a.hash.rfind("sha256:", 0) == 0);
    const PointXYZ p = center(a, -2, 3, 4);
    const VoxelKey voxel = a.worldToVoxel(p);
    assert(voxel.x == -2 && voxel.y == 3 && voxel.z == 4);
    fs::remove_all(root);
}

void test_pcd_metadata_match() {
    const fs::path root = testRoot("pcd_metadata");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    expectThrows([&]() {
        multi_source_fusion::pcdVoxelKeys(
            {center(contract, 1, 0, 0), center(contract, 1, 0, 0)},
            contract,
            "duplicate_test");
    }, "duplicate PCD voxel_key");

    FusionConfig config = baseFusionConfig(root, metadata);
    SourceInput source = writeSource(
        root, contract, "camera", 1,
        {{{0, 0, 0}, 0.8}, {{1, 0, 0}, 0.7}},
        {});
    writeSourceMetadata(
        source.added_metadata, contract, "camera", 1, "added",
        {{{0, 0, 0}, 0.8}, {{2, 0, 0}, 0.7}});
    config.sources.push_back(source);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(config); }, "Counter mismatch");
    fs::remove_all(root);
}

void test_fusion_decision() {
    const fs::path root = testRoot("decision");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    FusionConfig config = baseFusionConfig(root, metadata);
    SourceInput cam_source = writeSource(
        root, contract, "cam", 1,
        {{{1, 0, 0}, 0.60}, {{2, 0, 0}, 0.50}, {{3, 0, 0}, 0.60}},
        {});
    SourceInput lidar_source = writeSource(
        root, contract, "lidar", 2,
        {{{1, 0, 0}, 0.65}},
        {{{2, 0, 0}, 0.50}});
    writeSourceMetadata(
        lidar_source.removed_metadata, contract, "lidar", 2, "removed",
        {{{2, 0, 0}, 0.50}}, "T_end", "", "jsonl");
    config.sources.push_back(cam_source);
    config.sources.push_back(lidar_source);
    const FusionResult result = multi_source_fusion::runFusion(config);
    assert(result.fused_added.size() == 2);
    assert(result.fused_removed.empty());
    assert(result.conflicts.size() == 1);
    assert(result.report["multi_source_added"].asUInt64() == 1);
    assert(result.report["single_source_added"].asUInt64() == 1);
    assert(result.report["source_only_added_by_source"]["cam"].asUInt64() == 1);
    assert(result.report["conflict_voxels"].asUInt64() == 1);
    assert(result.report["conflict_by_region_id"]["7:conflict"].asUInt64() == 1);
    assert(result.report["removed_suppressed_by_added"]["total"].asUInt64() == 1);
    assert(result.report["decision_by_confidence_source"]
               ["removed:b_support_cell_max:conflict"].asUInt64() == 1);
    assert(result.report["decision_by_boundary_refine"]
               ["accepted_change_cell:conflict"].asUInt64() == 1);
    assert(result.report["schema_version"].asString() == "multi_source_fusion_report_v2");
    assert(result.report["fusion_method"]["algorithm"].asString() == "paper_3_3_2");
    assertTimingPresent(result.report);
    assert(result.report["source_input_statistics"]["cam"]["added"]["total"].asUInt64() == 3);
    assert(result.report["source_input_statistics"]["cam"]["added"]
               ["positive_confidence"].asUInt64() == 3);
    assert(result.report["source_input_statistics"]["cam"]["added"]
               ["zero_confidence"].asUInt64() == 0);
    assert(std::abs(result.report["source_input_statistics"]["cam"]["added"]
                        ["positive_C_point_min"].asDouble() - 0.50) < 1e-9);
    assert(result.report["time_alignment_summary"].isNull());
    const Json::Value rows = result.report["per_voxel_records"];
    bool saw_probability_or = false;
    bool saw_conflict = false;
    for (const auto& row : rows) {
        if (row["voxel_key"].asString() == "1_0_0") {
            saw_probability_or = true;
            assert(std::abs(row["S_add"].asDouble() - 0.86) < 1e-9);
            assert(row["decision_type"].asString() == "fused_added");
        }
        if (row["voxel_key"].asString() == "2_0_0") {
            saw_conflict = true;
            assert(row["decision_type"].asString() == "conflict");
        }
    }
    assert(saw_probability_or && saw_conflict);
    fs::remove_all(root);
}

void test_atomic_output_publisher() {
    const fs::path root = testRoot("atomic");
    FusionConfig config;
    config.fused_added_points = root / "out" / "added.pcd";
    config.fused_removed_points = root / "blocker" / "removed.pcd";
    config.fusion_report = root / "out" / "report.json";
    writeText(config.fused_added_points, "old-added");
    writeText(root / "blocker", "not-a-directory");
    FusionResult result;
    result.fused_added.push_back({1.0, 0.0, 0.0});
    result.report["ok"] = true;
    expectThrows([&]() { multi_source_fusion::publishFusionOutputs(config, result); },
                 "failed to create output directory");
    std::ifstream in(config.fused_added_points);
    std::string restored;
    std::getline(in, restored);
    assert(restored == "old-added");
    assert(!fs::exists(config.fusion_report));

    FusionConfig same_name_config;
    same_name_config.fused_added_points = root / "same_a" / "points.pcd";
    same_name_config.fused_removed_points = root / "same_b" / "points.pcd";
    same_name_config.fusion_report = root / "same_c" / "report.json";
    FusionResult same_name_result;
    same_name_result.fused_added.push_back({1.0, 0.0, 0.0});
    same_name_result.fused_removed.push_back({2.0, 0.0, 0.0});
    same_name_result.report["ok"] = true;
    multi_source_fusion::publishFusionOutputs(same_name_config, same_name_result);
    assert(fs::exists(same_name_config.fused_added_points));
    assert(fs::exists(same_name_config.fused_removed_points));
    assert(fs::exists(same_name_config.fusion_report));
    fs::remove_all(root);
}

void test_report_accounting_validation() {
    const fs::path root = testRoot("report_accounting");
    FusionConfig config;
    config.fused_added_points = root / "out" / "added.pcd";
    config.fused_removed_points = root / "out" / "removed.pcd";
    config.conflict_voxels = root / "out" / "conflict.pcd";
    config.fusion_report = root / "out" / "report.json";
    FusionResult result;
    result.fused_added.push_back({1.0, 0.0, 0.0});
    fillReportCounts(result.report, 1, 1, 0, 0, 0, 0, 0, 2, 0, 0);
    expectThrows([&]() { multi_source_fusion::publishFusionOutputs(config, result); },
                 "output_counts.fused_added_points does not close");

    fillReportCounts(result.report, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0);
    multi_source_fusion::publishFusionOutputs(config, result);
    const Json::Value report = multi_source_fusion::readJsonFile(config.fusion_report);
    assert(report["output_counts"]["fused_added_points"].asUInt64() == 1);
    assert(report["timing"]["output_write_seconds"].asDouble() >= 0.0);
    assert(report["timing"]["report_write_seconds"].asDouble() >= 0.0);
    fs::remove_all(root);
}

void test_time_reference_validation() {
    const fs::path root = testRoot("time_ref");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    FusionConfig config = baseFusionConfig(root, metadata);
    config.sources.push_back(writeSource(
        root, contract, "cam", 1,
        {{{0, 0, 0}, 0.8}},
        {},
        "T_start"));
    expectThrows([&]() { (void)multi_source_fusion::runFusion(config); },
                 "time_reference mismatch");
    fs::remove_all(root);
}

void test_missing_removed_support_policy() {
    const fs::path root = testRoot("missing_removed");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    SourceInput source = writeSource(
        root, contract, "cam", 1,
        {},
        {{{4, 0, 0}, 0.0}},
        "T_end",
        "missing_support");
    FusionConfig config = baseFusionConfig(root, metadata);
    config.sources.push_back(source);
    config.missing_removed_support_policy = "error";
    expectThrows([&]() { (void)multi_source_fusion::runFusion(config); },
                 "missing B support");
    config.missing_removed_support_policy = "exclude";
    const FusionResult result = multi_source_fusion::runFusion(config);
    assert(result.fused_removed.empty());

    SourceMetadataBuildConfig build;
    build.source_id = "cam";
    build.source_mask = 1;
    build.metadata_path = metadata;
    build.T_start = 0.0;
    build.T_end = 100.0;
    build.added_pcd = root / "builder_added.pcd";
    build.removed_pcd = root / "builder_removed.pcd";
    build.observations_path = root / "observations.bin";
    build.added_metadata_output = root / "builder_added.json";
    build.removed_metadata_output = root / "builder_removed.json";
    build.support_cell_size = 1.0;
    multi_source_fusion::writePcdXYZ(build.added_pcd, {center(contract, 6, 0, 0)});
    multi_source_fusion::writePcdXYZ(build.removed_pcd, {center(contract, 7, 0, 0)});
    writeObservationsBinV2(
        build.observations_path,
        {{6, 0, 0, 6.0, 0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 6.0},
         {7, 0, 0, 7.0, 0.0, 0.0, 95.0, 0.0, 0.0, 0.0, 7.0}});
    multi_source_fusion::buildSourceConfidenceMetadata(build);
    const Json::Value added = multi_source_fusion::readJsonFile(build.added_metadata_output);
    const Json::Value removed = multi_source_fusion::readJsonFile(build.removed_metadata_output);
    assert(added["records"].isMember("6_0_0"));
    assert(removed["records"].isMember("7_0_0"));
    assert(added["time_reference"].asString() == "T_end");

    SourceMetadataBuildConfig unsupported_obs_build = build;
    unsupported_obs_build.observations_path = root / "unsupported_observations.jsonl";
    unsupported_obs_build.added_metadata_output = root / "unsupported_added.json";
    unsupported_obs_build.removed_metadata_output = root / "unsupported_removed.json";
    writeText(
        unsupported_obs_build.observations_path,
        "{\"voxel_i\":6,\"voxel_j\":0,\"voxel_k\":0,\"t_obs\":90}\n");
    bool unsupported_observations_failed = false;
    try {
        multi_source_fusion::buildSourceConfidenceMetadata(unsupported_obs_build);
    } catch (const std::exception& ex) {
        unsupported_observations_failed =
            std::string(ex.what()).find("observation JSON/JSONL is no longer supported") !=
            std::string::npos;
    }
    assert(unsupported_observations_failed);

    SourceMetadataBuildConfig jsonl_build = build;
    jsonl_build.metadata_record_format = "jsonl";
    jsonl_build.added_pcd = root / "jsonl_added.pcd";
    jsonl_build.removed_pcd = root / "jsonl_removed.pcd";
    jsonl_build.added_metadata_output = root / "jsonl_added.json";
    jsonl_build.removed_metadata_output = root / "jsonl_removed.json";
    multi_source_fusion::writePcdXYZ(jsonl_build.added_pcd, {center(contract, 6, 0, 0)});
    multi_source_fusion::writePcdXYZ(jsonl_build.removed_pcd, {});
    multi_source_fusion::buildSourceConfidenceMetadata(jsonl_build);
    const Json::Value jsonl_added =
        multi_source_fusion::readJsonFile(jsonl_build.added_metadata_output);
    assert(jsonl_added["records_format"].asString() == "jsonl");
    assert(jsonl_added["records_count"].asUInt64() == 1);
    assert(fs::exists(jsonl_added["records_path"].asString()));
    SourceInput jsonl_source;
    jsonl_source.source_id = "cam";
    jsonl_source.source_mask = 1;
    jsonl_source.added_pcd = jsonl_build.added_pcd;
    jsonl_source.removed_pcd = jsonl_build.removed_pcd;
    jsonl_source.added_metadata = jsonl_build.added_metadata_output;
    jsonl_source.removed_metadata = jsonl_build.removed_metadata_output;
    FusionConfig jsonl_config = baseFusionConfig(root, metadata);
    jsonl_config.sources.push_back(jsonl_source);
    const FusionResult jsonl_result = multi_source_fusion::runFusion(jsonl_config);
    assert(jsonl_result.fused_added.size() == 1);

    SourceMetadataBuildConfig bin_records_build = build;
    bin_records_build.metadata_record_format = "bin";
    bin_records_build.added_pcd = root / "bin_records_added.pcd";
    bin_records_build.removed_pcd = root / "bin_records_removed.pcd";
    bin_records_build.added_metadata_output = root / "bin_records_added.json";
    bin_records_build.removed_metadata_output = root / "bin_records_removed.json";
    multi_source_fusion::writePcdXYZ(bin_records_build.added_pcd, {center(contract, 6, 0, 0)});
    multi_source_fusion::writePcdXYZ(bin_records_build.removed_pcd, {});
    multi_source_fusion::buildSourceConfidenceMetadata(bin_records_build);
    const Json::Value bin_records_added =
        multi_source_fusion::readJsonFile(bin_records_build.added_metadata_output);
    assert(bin_records_added["records_format"].asString() == "bin");
    assert(bin_records_added["records_count"].asUInt64() == 1);
    assert(fs::exists(bin_records_added["records_path"].asString()));
    SourceInput bin_records_source;
    bin_records_source.source_id = "cam";
    bin_records_source.source_mask = 1;
    bin_records_source.added_pcd = bin_records_build.added_pcd;
    bin_records_source.removed_pcd = bin_records_build.removed_pcd;
    bin_records_source.added_metadata = bin_records_build.added_metadata_output;
    bin_records_source.removed_metadata = bin_records_build.removed_metadata_output;
    FusionConfig bin_records_config = baseFusionConfig(root, metadata);
    bin_records_config.sources.push_back(bin_records_source);
    const FusionResult bin_records_result = multi_source_fusion::runFusion(bin_records_config);
    assert(bin_records_result.fused_added.size() == 1);

    SourceMetadataBuildConfig unsupported_binary_obs_build = build;
    unsupported_binary_obs_build.observations_path = root / "unsupported_observations_v1.bin";
    unsupported_binary_obs_build.added_pcd = root / "unsupported_binary_obs_added.pcd";
    unsupported_binary_obs_build.removed_pcd = root / "unsupported_binary_obs_removed.pcd";
    unsupported_binary_obs_build.added_metadata_output = root / "unsupported_binary_obs_added.json";
    unsupported_binary_obs_build.removed_metadata_output = root / "unsupported_binary_obs_removed.json";
    multi_source_fusion::writePcdXYZ(
        unsupported_binary_obs_build.added_pcd, {center(contract, 8, 0, 0)});
    multi_source_fusion::writePcdXYZ(unsupported_binary_obs_build.removed_pcd, {});
    {
        std::ofstream bin(unsupported_binary_obs_build.observations_path, std::ios::binary);
        const std::string magic = "MSF_OBS_BIN_V1\n";
        bin.write(magic.data(), static_cast<std::streamsize>(magic.size()));
        const double values[8] = {8.0, 0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 8.0};
        bin.write(reinterpret_cast<const char*>(values), sizeof(values));
        assert(bin.good());
    }
    expectThrows(
        [&]() { multi_source_fusion::buildSourceConfidenceMetadata(unsupported_binary_obs_build); },
        "invalid observations binary magic");

    SourceMetadataBuildConfig binary_obs_v2_build = build;
    binary_obs_v2_build.observations_path = root / "observations_v2.bin";
    binary_obs_v2_build.added_pcd = root / "binary_obs_v2_added.pcd";
    binary_obs_v2_build.removed_pcd = root / "binary_obs_v2_removed.pcd";
    binary_obs_v2_build.added_metadata_output = root / "binary_obs_v2_added.json";
    binary_obs_v2_build.removed_metadata_output = root / "binary_obs_v2_removed.json";
    multi_source_fusion::writePcdXYZ(binary_obs_v2_build.added_pcd, {center(contract, 9, 0, 0)});
    multi_source_fusion::writePcdXYZ(binary_obs_v2_build.removed_pcd, {});
    {
        std::ofstream bin(binary_obs_v2_build.observations_path, std::ios::binary);
        const std::string magic = "MSF_OBS_BIN_V2\n";
        bin.write(magic.data(), static_cast<std::streamsize>(magic.size()));
        const std::int32_t voxel_values[4] = {9, 0, 0, 0};
        const double values[8] = {10.2, 0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 10.2};
        bin.write(reinterpret_cast<const char*>(voxel_values), sizeof(voxel_values));
        bin.write(reinterpret_cast<const char*>(values), sizeof(values));
        assert(bin.good());
    }
    multi_source_fusion::buildSourceConfidenceMetadata(binary_obs_v2_build);
    const Json::Value binary_obs_v2_added =
        multi_source_fusion::readJsonFile(binary_obs_v2_build.added_metadata_output);
    assert(binary_obs_v2_added["records"].isMember("9_0_0"));
    assert(binary_obs_v2_added["records"]["9_0_0"]["confidence_status"].asString() == "ok");
    assert(binary_obs_v2_added["records"]["9_0_0"]["observed_x"].asDouble() == 10.2);

    SourceMetadataBuildConfig evidence_build = build;
    evidence_build.added_pcd = root / "evidence_added.pcd";
    evidence_build.removed_pcd = root / "evidence_removed.pcd";
    evidence_build.summary_json = root / "evidence_summary.json";
    evidence_build.observations_path = root / "evidence_observations.bin";
    evidence_build.added_metadata_output = root / "evidence_added.json";
    evidence_build.removed_metadata_output = root / "evidence_removed.json";
    multi_source_fusion::writePcdXYZ(evidence_build.added_pcd, {});
    multi_source_fusion::writePcdXYZ(evidence_build.removed_pcd, {center(contract, 31, 0, 0)});
    writeObservationsBinV2(
        evidence_build.observations_path,
        {{30, 0, 0, 30.0, 0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 30.0}});
    writeText(root / "removed_evidence_cells.jsonl",
              "{\"schema\":\"restore_removed_cell_evidence_v1\","
              "\"cell\":[31,0],\"cell_u\":31,\"cell_v\":0,"
              "\"support_cell\":null,\"support_cell_u\":null,\"support_cell_v\":null,"
              "\"support_radius\":1,\"support_height\":0.0,"
              "\"accepted_change_cell\":true,\"boundary_refine\":false,"
              "\"region_id\":2,\"a_count\":12,\"cell_removed_count\":8,"
              "\"removed_count\":8,\"removed_ratio\":0.6666666667,"
              "\"mean_clearance\":0.5,\"max_clearance\":0.9}\n");
    Json::Value evidence_summary;
    evidence_summary["removed_evidence_cells_path"] =
        (root / "removed_evidence_cells.jsonl").string();
    multi_source_fusion::writeJsonFileAtomic(evidence_build.summary_json, evidence_summary);
    multi_source_fusion::buildSourceConfidenceMetadata(evidence_build);
    const Json::Value evidence_removed =
        multi_source_fusion::readJsonFile(evidence_build.removed_metadata_output);
    const Json::Value& evidence_record = evidence_removed["records"]["31_0_0"];
    assert(evidence_record["confidence_status"].asString() == "ok");
    assert(evidence_record["confidence_source"].asString() == "b_support_neighbor_cell");
    assert(evidence_record["C_point"].asDouble() > 0.0);
    assert(evidence_record["support_radius"].asInt() == 1);
    assert(evidence_record["accepted_change_cell"].asBool());
    assert(evidence_record["region_id"].asInt() == 2);
    assert(std::abs(evidence_record["removed_ratio"].asDouble() - 0.6666666667) < 1e-9);

    SourceMetadataBuildConfig summary_fallback_build = build;
    summary_fallback_build.added_pcd = root / "summary_fallback_added.pcd";
    summary_fallback_build.removed_pcd = root / "summary_fallback_removed.pcd";
    summary_fallback_build.summary_json = root / "summary_fallback_summary.json";
    summary_fallback_build.observations_path = root / "summary_fallback_observations.bin";
    summary_fallback_build.added_metadata_output = root / "summary_fallback_added.json";
    summary_fallback_build.removed_metadata_output = root / "summary_fallback_removed.json";
    multi_source_fusion::writePcdXYZ(summary_fallback_build.added_pcd, {});
    multi_source_fusion::writePcdXYZ(
        summary_fallback_build.removed_pcd, {center(contract, 41, 0, 0)});
    writeObservationsBinV2(
        summary_fallback_build.observations_path,
        {{40, 0, 0, 40.0, 0.0, 0.0, 90.0, 0.0, 0.0, 0.0, 40.0}});
    Json::Value summary_fallback;
    summary_fallback["b_support_neighbor_cells"] = 1;
    multi_source_fusion::writeJsonFileAtomic(
        summary_fallback_build.summary_json, summary_fallback);
    multi_source_fusion::buildSourceConfidenceMetadata(summary_fallback_build);
    const Json::Value summary_fallback_removed =
        multi_source_fusion::readJsonFile(summary_fallback_build.removed_metadata_output);
    const Json::Value& summary_fallback_record =
        summary_fallback_removed["records"]["41_0_0"];
    assert(summary_fallback_record["confidence_status"].asString() == "ok");
    assert(summary_fallback_record["confidence_source"].asString() ==
           "b_support_neighbor_cell");
    assert(summary_fallback_record["C_point"].asDouble() > 0.0);

    SourceMetadataBuildConfig exclude_build = build;
    exclude_build.missing_added_observation_policy = "mark_missing";
    exclude_build.missing_removed_support_policy = "exclude";
    exclude_build.added_pcd = root / "exclude_added.pcd";
    exclude_build.removed_pcd = root / "exclude_removed.pcd";
    exclude_build.added_metadata_output = root / "exclude_added.json";
    exclude_build.removed_metadata_output = root / "exclude_removed.json";
    multi_source_fusion::writePcdXYZ(exclude_build.added_pcd, {center(contract, 20, 0, 0)});
    multi_source_fusion::writePcdXYZ(exclude_build.removed_pcd, {center(contract, 21, 0, 0)});
    multi_source_fusion::buildSourceConfidenceMetadata(exclude_build);
    const Json::Value exclude_added =
        multi_source_fusion::readJsonFile(exclude_build.added_metadata_output);
    const Json::Value exclude_removed =
        multi_source_fusion::readJsonFile(exclude_build.removed_metadata_output);
    assert(exclude_added["records"].isMember("20_0_0"));
    assert(exclude_added["records"]["20_0_0"]["confidence_status"].asString() ==
           "missing_observation");
    assert(exclude_removed["records"].isMember("21_0_0"));
    assert(exclude_removed["records"]["21_0_0"]["confidence_status"].asString() ==
           "missing_support");

    SourceInput exclude_source;
    exclude_source.source_id = "cam";
    exclude_source.source_mask = 1;
    exclude_source.added_pcd = exclude_build.added_pcd;
    exclude_source.removed_pcd = exclude_build.removed_pcd;
    exclude_source.added_metadata = exclude_build.added_metadata_output;
    exclude_source.removed_metadata = exclude_build.removed_metadata_output;
    FusionConfig exclude_config = baseFusionConfig(root, metadata);
    exclude_config.sources.push_back(exclude_source);
    exclude_config.missing_removed_support_policy = "exclude";
    const FusionResult exclude_result = multi_source_fusion::runFusion(exclude_config);
    assert(exclude_result.fused_added.empty());
    assert(exclude_result.fused_removed.empty());
    assert(exclude_result.conflicts.empty());
    assert(exclude_result.report["insufficient_evidence_voxels"].asUInt64() == 1);
    assert(exclude_result.report["insufficient_evidence_breakdown"]
               ["below_source_evidence_threshold"].asUInt64() == 1);
    assert(exclude_result.report["decision_accounting"]
               ["accounted_voxels"].asUInt64() ==
           exclude_result.report["total_evidence_voxels"].asUInt64());
    fs::remove_all(root);
}

void test_deprecated_absolute_remove_threshold_config_rejected() {
    const fs::path root = testRoot("deprecated_remove_threshold_config");
    const fs::path metadata = writeTargetMetadata(root);
    const fs::path yaml_path = root / "fusion.yaml";
    writeText(
        yaml_path,
        "map:\n"
        "  map_id: map\n"
        "  target_version_id: v1\n"
        "  metadata_path: " + metadata.string() + "\n"
        "  manifest_path: " + (root / "manifest.json").string() + "\n"
        "fusion_task:\n"
        "  T_start: 0.0\n"
        "  T_end: 100.0\n"
        "  time_reference: T_end\n"
        "sources:\n"
        "  - source_id: loader\n"
        "    source_mask: 1\n"
        "    added_pcd: " + (root / "added.pcd").string() + "\n"
        "    added_metadata: " + (root / "added.json").string() + "\n"
        "    removed_pcd: " + (root / "removed.pcd").string() + "\n"
        "    removed_metadata: " + (root / "removed.json").string() + "\n"
        "fusion_params:\n"
        "  theta_conflict: 0.20\n"
        "  consistency_bonus: 0.10\n"
        "  consistency_bonus_max: 0.20\n"
        "  single_source_remove_min_confidence_gap: 0.30\n"
        "outputs:\n"
        "  fused_added_points: " + (root / "out" / "added.pcd").string() + "\n"
        "  fused_removed_points: " + (root / "out" / "removed.pcd").string() + "\n"
        "  fusion_report: " + (root / "out" / "report.json").string() + "\n");
    expectThrows(
        [&]() { (void)multi_source_fusion::loadFusionConfig(yaml_path); },
        "legacy fusion fields are not supported");
    fs::remove_all(root);
}

void test_fusion_thresholds_and_internal_conflict() {
    const fs::path root = testRoot("fusion_thresholds");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    FusionConfig config = baseFusionConfig(root, metadata);
    config.tau_source_evidence = 0.10;
    config.tau_add = 0.50;
    config.tau_remove = 0.65;
    config.tau_conflict = 0.15;
    SourceInput loader = writeSource(
        root, contract, "loader", 1,
        {{{1, 0, 0}, 0.60}, {{2, 0, 0}, 0.70}, {{3, 0, 0}, 0.80}},
        {{{3, 0, 0}, 0.90}});
    SourceInput truck = writeSource(
        root, contract, "truck", 2,
        {{{1, 0, 0}, 0.50}},
        {{{2, 0, 0}, 0.70}, {{3, 0, 0}, 0.70}});
    config.sources.push_back(loader);
    config.sources.push_back(truck);

    const FusionResult result = multi_source_fusion::runFusion(config);
    assert(result.fused_added.size() == 1);
    assert(result.fused_removed.size() == 1);
    assert(result.conflicts.size() == 1);
    assert(result.report["source_internal_conflict_source_voxels"].asUInt64() == 1);
    assert(result.report["fusion_method"]["cross_source_aggregation"].asString() ==
           "probabilistic_or");

    bool saw_probability_or = false;
    bool saw_internal_conflict = false;
    for (const auto& row : result.report["per_voxel_records"]) {
        const std::string key = row["voxel_key"].asString();
        if (key == "1_0_0") {
            saw_probability_or = true;
            assert(std::abs(row["S_add"].asDouble() - 0.80) < 1e-12);
            assert(row["decision_type"].asString() == "fused_added");
        } else if (key == "3_0_0") {
            saw_internal_conflict = true;
            assert(row["decision_type"].asString() == "fused_removed");
            assert(row["internal_conflict_source_ids"].size() == 1);
            assert(row["internal_conflict_source_ids"][0].asString() == "loader");
        }
    }
    assert(saw_probability_or && saw_internal_conflict);
    fs::remove_all(root);
}

void test_global_time_alignment_metadata() {
    const fs::path root = testRoot("global_time_alignment");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);

    const fs::path loader_obs = root / "loader" / "observations.bin";
    const fs::path truck_obs = root / "truck" / "observations.bin";
    writeObservationsBinV2(
        loader_obs,
        {{1, 0, 0, 1.0, 0.0, 0.0, 100.0, 1.0, 0.0, 0.0, 0.0},
         {2, 0, 0, 2.0, 0.0, 0.0, 110.0, 2.0, 0.0, 0.0, 0.0}});
    writeObservationsBinV2(
        truck_obs,
        {{3, 0, 0, 3.0, 0.0, 0.0, 500.0, 3.0, 0.0, 0.0, 0.0},
         {4, 0, 0, 4.0, 0.0, 0.0, 540.0, 4.0, 0.0, 0.0, 0.0}});

    const fs::path loader_report = root / "loader" / "observation_export_report.json";
    const fs::path truck_report = root / "truck" / "observation_export_report.json";
    writeObservationReport(loader_report, "loader", loader_obs, 100.0, 110.0, 2);
    writeObservationReport(truck_report, "truck", truck_obs, 500.0, 540.0, 2);

    const fs::path loader_added = root / "loader" / "added.pcd";
    const fs::path loader_removed = root / "loader" / "removed.pcd";
    const fs::path truck_added = root / "truck" / "added.pcd";
    const fs::path truck_removed = root / "truck" / "removed.pcd";
    multi_source_fusion::writePcdXYZ(loader_added, {center(contract, 2, 0, 0)});
    multi_source_fusion::writePcdXYZ(loader_removed, {});
    multi_source_fusion::writePcdXYZ(truck_added, {center(contract, 4, 0, 0)});
    multi_source_fusion::writePcdXYZ(truck_removed, {});
    writeText(root / "loader" / "summary.json", "{}");
    writeText(root / "truck" / "summary.json", "{}");

    const double task_offset = 15.0;
    const double T_end = 60.0;
    const fs::path loader_config_path = root / "loader" / "source_config.yaml";
    const fs::path truck_config_path = root / "truck" / "source_config.yaml";
    writeSourceBuildConfig(
        loader_config_path, "loader", 1, metadata, loader_obs, loader_added, loader_removed,
        root / "loader" / "summary.json", root / "loader" / "added_metadata.json",
        root / "loader" / "removed_metadata.json", loader_report, truck_report, "json",
        T_end, task_offset);
    writeSourceBuildConfig(
        truck_config_path, "truck", 2, metadata, truck_obs, truck_added, truck_removed,
        root / "truck" / "summary.json", root / "truck" / "added_metadata.json",
        root / "truck" / "removed_metadata.json", loader_report, truck_report, "jsonl",
        T_end, task_offset);

    SourceMetadataBuildConfig loader_build =
        multi_source_fusion::loadSourceMetadataBuildConfig(loader_config_path);
    SourceMetadataBuildConfig truck_build =
        multi_source_fusion::loadSourceMetadataBuildConfig(truck_config_path);
    multi_source_fusion::buildSourceConfidenceMetadata(loader_build);
    multi_source_fusion::buildSourceConfidenceMetadata(truck_build);

    const Json::Value loader_added_metadata =
        multi_source_fusion::readJsonFile(loader_build.added_metadata_output);
    const Json::Value& loader_record = loader_added_metadata["records"]["2_0_0"];
    assert(loader_added_metadata["schema_version"].asString() ==
           "multi_source_fusion_source_metadata_v2");
    assert(loader_added_metadata["time_alignment"]["alignment_id"].asString() ==
           "pile3_2_global_task_time_v1");
    assert(loader_added_metadata["time_alignment"]["scale"].asDouble() == 1.0);
    assert(loader_added_metadata["time_alignment"]
               ["observation_records_before_alignment"].asUInt64() == 2);
    assert(loader_added_metadata["time_alignment"]
               ["observation_records_after_alignment"].asUInt64() == 2);
    assert(loader_added_metadata["time_alignment"]
               ["truncated_observation_records"].asUInt64() == 0);
    assert(std::abs(loader_added_metadata["time_alignment"]["offset"].asDouble() + 85.0) < 1e-9);
    assert(std::abs(loader_record["t_obs_raw"].asDouble() - 110.0) < 1e-9);
    assert(std::abs(loader_record["t_obs_aligned"].asDouble() - 25.0) < 1e-9);
    assert(std::abs(loader_record["t_obs"].asDouble() - 25.0) < 1e-9);
    assert(std::abs(loader_record["C_time"].asDouble() - std::exp(-35.0 / 60.0)) < 1e-9);
    assert(std::abs(loader_record["C_point"].asDouble() - std::exp(-35.0 / 60.0)) < 1e-9);

    const Json::Value truck_added_metadata =
        multi_source_fusion::readJsonFile(truck_build.added_metadata_output);
    assert(truck_added_metadata["records_format"].asString() == "jsonl");
    assert(truck_added_metadata["records_count"].asUInt64() == 1);
    std::ifstream truck_jsonl(truck_added_metadata["records_path"].asString());
    std::string line;
    std::getline(truck_jsonl, line);
    Json::Value truck_record;
    std::string parse_error;
    assert(multi_source_fusion::internal::parseJsonLine(line, truck_record, parse_error));
    assert(std::abs(truck_added_metadata["time_alignment"]["offset"].asDouble() + 485.0) < 1e-9);
    assert(std::abs(truck_record["t_obs_raw"].asDouble() - 540.0) < 1e-9);
    assert(std::abs(truck_record["t_obs_aligned"].asDouble() - 55.0) < 1e-9);
    assert(std::abs(truck_record["t_obs"].asDouble() - 55.0) < 1e-9);
    assert(std::abs(truck_record["C_time"].asDouble() - std::exp(-5.0 / 60.0)) < 1e-9);

    SourceInput loader_source;
    loader_source.source_id = "loader";
    loader_source.source_mask = 1;
    loader_source.added_pcd = loader_added;
    loader_source.removed_pcd = loader_removed;
    loader_source.added_metadata = loader_build.added_metadata_output;
    loader_source.removed_metadata = loader_build.removed_metadata_output;
    SourceInput truck_source;
    truck_source.source_id = "truck";
    truck_source.source_mask = 2;
    truck_source.added_pcd = truck_added;
    truck_source.removed_pcd = truck_removed;
    truck_source.added_metadata = truck_build.added_metadata_output;
    truck_source.removed_metadata = truck_build.removed_metadata_output;
    FusionConfig fusion = baseFusionConfig(root, metadata);
    fusion.T_end = T_end;
    fusion.sources.push_back(loader_source);
    fusion.sources.push_back(truck_source);
    const FusionResult result = multi_source_fusion::runFusion(fusion);
    assert(result.fused_added.size() == 2);
    assert(result.report["time_alignment_summary"]["alignment_id"].asString() ==
           "pile3_2_global_task_time_v1");
    assert(result.report["time_alignment_summary"]["alignment_mode"].asString() ==
           "global_source_offset");
    assert(std::abs(result.report["time_alignment_summary"]["T_start"].asDouble()) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["T_end"].asDouble() - 60.0) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["fixed_window_seconds"].asDouble() -
                    60.0) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["sources"]["loader"]
                        ["raw_duration"].asDouble() - 10.0) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["sources"]["loader"]
                        ["aligned_start"].asDouble() - 15.0) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["sources"]["loader"]
                        ["aligned_end"].asDouble() - 25.0) < 1e-9);
    assert(std::abs(result.report["time_alignment_summary"]["sources"]["truck"]
                        ["raw_duration"].asDouble() - 40.0) < 1e-9);
    assert(result.report["time_alignment_summary"]["sources"]["truck"]
               ["truncated_records"].asUInt64() == 0);

    Json::Value bad_loader_added =
        multi_source_fusion::readJsonFile(loader_source.added_metadata);
    const Json::Value loader_removed_metadata =
        multi_source_fusion::readJsonFile(loader_source.removed_metadata);
    Json::Value bad_loader_window = bad_loader_added;
    bad_loader_window["T_start"] = 7959.0;
    bad_loader_window["T_end"] = 7969.0;
    multi_source_fusion::writeJsonFileAtomic(loader_source.added_metadata, bad_loader_window);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "T_start/T_end mismatch");
    multi_source_fusion::writeJsonFileAtomic(
        loader_source.added_metadata, loader_added_metadata);

    Json::Value bad_loader_raw = bad_loader_added;
    bad_loader_raw["records"]["2_0_0"]["t_obs_raw"] = 111.0;
    multi_source_fusion::writeJsonFileAtomic(loader_source.added_metadata, bad_loader_raw);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "t_obs_raw + offset mismatch");
    multi_source_fusion::writeJsonFileAtomic(
        loader_source.added_metadata, loader_added_metadata);

    Json::Value bad_loader_point = bad_loader_added;
    bad_loader_point["records"]["2_0_0"]["C_point"] = 0.123;
    multi_source_fusion::writeJsonFileAtomic(loader_source.added_metadata, bad_loader_point);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "C_point mismatch");
    multi_source_fusion::writeJsonFileAtomic(
        loader_source.added_metadata, loader_added_metadata);

    Json::Value bad_loader_removed = loader_removed_metadata;
    bad_loader_removed["time_alignment"]["offset"] =
        bad_loader_removed["time_alignment"]["offset"].asDouble() + 1.0;
    multi_source_fusion::writeJsonFileAtomic(loader_source.removed_metadata, bad_loader_removed);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "added/removed time_alignment summary mismatch");
    multi_source_fusion::writeJsonFileAtomic(
        loader_source.removed_metadata, loader_removed_metadata);

    bad_loader_added =
        multi_source_fusion::readJsonFile(loader_source.added_metadata);
    bad_loader_added["records"]["2_0_0"]["C_time"] = 0.123;
    multi_source_fusion::writeJsonFileAtomic(loader_source.added_metadata, bad_loader_added);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "C_time mismatch");
    multi_source_fusion::writeJsonFileAtomic(
        loader_source.added_metadata, loader_added_metadata);

    Json::Value bad_truck_added =
        multi_source_fusion::readJsonFile(truck_source.added_metadata);
    Json::Value bad_truck_removed =
        multi_source_fusion::readJsonFile(truck_source.removed_metadata);
    bad_truck_added["time_alignment"]["scale"] = 2.0;
    multi_source_fusion::writeJsonFileAtomic(truck_source.added_metadata, bad_truck_added);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "scale must equal 1.0");
    bad_truck_added["time_alignment"]["scale"] = 1.0;
    bad_truck_added["time_alignment"]["alignment_id"] = "other_alignment";
    bad_truck_removed["time_alignment"]["alignment_id"] = "other_alignment";
    multi_source_fusion::writeJsonFileAtomic(truck_source.added_metadata, bad_truck_added);
    multi_source_fusion::writeJsonFileAtomic(truck_source.removed_metadata, bad_truck_removed);
    expectThrows([&]() { (void)multi_source_fusion::runFusion(fusion); },
                 "alignment_id mismatch");
    fs::remove_all(root);
}

void test_source_metadata_example_time_math() {
    const fs::path root = testRoot("source_metadata_example_time_math");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);

    const double raw_start = 558.24;
    const double raw_end = 642.59;
    const double t_obs_raw = 558.689941406;
    const double t_obs_aligned = 0.449941406;
    const double lambda_time = 60.0;
    const double expected_C_dist = 0.756;
    const double distance = -30.0 * std::log(expected_C_dist);

    const fs::path loader_obs = root / "loader" / "observations.bin";
    writeObservationsBinV2(
        loader_obs,
        {{5, 0, 0, 5.0, 0.0, 0.0, t_obs_raw, 0.0, 0.0, 0.0, distance}});
    const fs::path truck_obs = root / "truck" / "observations.bin";
    writeObservationsBinV2(
        truck_obs,
        {{6, 0, 0, 6.0, 0.0, 0.0, 558.9, 0.0, 0.0, 0.0, 1.0}});

    const fs::path loader_report = root / "loader" / "observation_export_report.json";
    const fs::path truck_report = root / "truck" / "observation_export_report.json";
    writeObservationReport(loader_report, "loader", loader_obs, raw_start, raw_end, 1);
    writeObservationReport(truck_report, "truck", truck_obs, raw_start, raw_end, 1);

    const fs::path added = root / "loader" / "added.pcd";
    const fs::path removed = root / "loader" / "removed.pcd";
    multi_source_fusion::writePcdXYZ(added, {center(contract, 5, 0, 0)});
    multi_source_fusion::writePcdXYZ(removed, {});
    writeText(root / "loader" / "summary.json", "{}");

    const fs::path config_path = root / "loader" / "source_config.yaml";
    writeSourceBuildConfig(
        config_path, "loader", 1, metadata, loader_obs, added, removed,
        root / "loader" / "summary.json", root / "loader" / "added_metadata.json",
        root / "loader" / "removed_metadata.json", loader_report, truck_report,
        "json", 600.0, 0.0, 1.0, 30.0, lambda_time);
    const SourceMetadataBuildConfig build =
        multi_source_fusion::loadSourceMetadataBuildConfig(config_path);
    multi_source_fusion::buildSourceConfidenceMetadata(build);

    const Json::Value added_metadata =
        multi_source_fusion::readJsonFile(build.added_metadata_output);
    assert(added_metadata["source_id"].asString() == "loader");
    assert(added_metadata["source_mask"].asInt() == 1);
    assert(std::abs(added_metadata["T_start"].asDouble()) < 1e-12);
    assert(std::abs(added_metadata["T_end"].asDouble() - 600.0) < 1e-12);
    const Json::Value& alignment = added_metadata["time_alignment"];
    assert(std::abs(alignment["fusion_T_start"].asDouble()) < 1e-12);
    assert(std::abs(alignment["fusion_T_end"].asDouble() - 600.0) < 1e-12);
    assert(alignment["observation_export_report_path"].asString().find("/loader/") !=
           std::string::npos);
    assert(std::abs(alignment["raw_effective_start"].asDouble() - raw_start) < 1e-12);
    assert(std::abs(alignment["raw_effective_end"].asDouble() - raw_end) < 1e-12);
    assert(std::abs(alignment["raw_effective_duration"].asDouble() - 84.35) < 1e-9);
    assert(std::abs(alignment["offset"].asDouble() + raw_start) < 1e-12);
    assert(std::abs(alignment["aligned_effective_start"].asDouble()) < 1e-12);
    assert(std::abs(alignment["aligned_effective_end"].asDouble() - 84.35) < 1e-9);

    const Json::Value& record = added_metadata["records"]["5_0_0"];
    assert(std::abs(record["t_obs_raw"].asDouble() - t_obs_raw) < 1e-9);
    assert(std::abs(record["t_obs_aligned"].asDouble() - t_obs_aligned) < 1e-9);
    assert(std::abs(record["t_obs"].asDouble() - t_obs_aligned) < 1e-9);
    const double expected_C_time = std::exp(-(600.0 - t_obs_aligned) / lambda_time);
    assert(std::abs(record["C_time"].asDouble() - expected_C_time) < 1e-12);
    assert(std::abs(record["C_dist"].asDouble() - expected_C_dist) < 1e-9);
    assert(std::abs(record["C_point"].asDouble() -
                    expected_C_time * expected_C_dist) < 1e-9);
    fs::remove_all(root);
}

void test_time_alignment_config_validation() {
    const fs::path root = testRoot("time_alignment_validation");
    const fs::path metadata = writeTargetMetadata(root);
    const CoordinateContract contract = multi_source_fusion::loadCoordinateContract(metadata);
    const fs::path loader_obs = root / "loader" / "observations.bin";
    const fs::path truck_obs = root / "truck" / "observations.bin";
    writeObservationsBinV2(
        loader_obs,
        {{1, 0, 0, 1.0, 0.0, 0.0, 100.0, 1.0, 0.0, 0.0, 0.0},
         {2, 0, 0, 2.0, 0.0, 0.0, 110.0, 2.0, 0.0, 0.0, 0.0}});
    writeObservationsBinV2(
        truck_obs,
        {{3, 0, 0, 3.0, 0.0, 0.0, 500.0, 3.0, 0.0, 0.0, 0.0},
         {4, 0, 0, 4.0, 0.0, 0.0, 540.0, 4.0, 0.0, 0.0, 0.0}});
    const fs::path loader_report = root / "loader" / "observation_export_report.json";
    const fs::path truck_report = root / "truck" / "observation_export_report.json";
    writeObservationReport(loader_report, "loader", loader_obs, 100.0, 110.0, 2);
    writeObservationReport(truck_report, "truck", truck_obs, 500.0, 540.0, 2);
    const fs::path added = root / "added.pcd";
    const fs::path removed = root / "removed.pcd";
    multi_source_fusion::writePcdXYZ(added, {center(contract, 2, 0, 0)});
    multi_source_fusion::writePcdXYZ(removed, {});
    const fs::path summary = root / "summary.json";
    writeText(summary, "{}");

    const fs::path short_window_config = root / "short_window.yaml";
    writeSourceBuildConfig(
        short_window_config, "loader", 1, metadata, loader_obs, added, removed, summary,
        root / "added_metadata.json", root / "removed_metadata.json",
        loader_report, truck_report, "json", 50.0, 15.0);
    expectThrows(
        [&]() { (void)multi_source_fusion::loadSourceMetadataBuildConfig(short_window_config); },
        "fusion window is too short");

    const fs::path scale_config = root / "scale.yaml";
    writeSourceBuildConfig(
        scale_config, "loader", 1, metadata, loader_obs, added, removed, summary,
        root / "scale_added_metadata.json", root / "scale_removed_metadata.json",
        loader_report, truck_report, "json", 60.0, 15.0, 2.0);
    expectThrows(
        [&]() { (void)multi_source_fusion::loadSourceMetadataBuildConfig(scale_config); },
        "scale must equal 1.0");

    const fs::path mismatch_report = root / "mismatch_observation_export_report.json";
    writeObservationReport(mismatch_report, "truck", loader_obs, 100.0, 110.0, 2);
    const fs::path mismatch_config = root / "mismatch_source.yaml";
    writeSourceBuildConfig(
        mismatch_config, "loader", 1, metadata, loader_obs, added, removed, summary,
        root / "mismatch_added_metadata.json", root / "mismatch_removed_metadata.json",
        mismatch_report, truck_report, "json", 60.0, 15.0);
    expectThrows(
        [&]() { (void)multi_source_fusion::loadSourceMetadataBuildConfig(mismatch_config); },
        "observation export report source_id mismatch for loader");
    fs::remove_all(root);
}


} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: test_multi_source_fusion <test_name>\n";
        return 2;
    }
    const std::string name = argv[1];
    if (name == "test_coordinate_contract_hash") test_coordinate_contract_hash();
    else if (name == "test_pcd_metadata_match") test_pcd_metadata_match();
    else if (name == "test_fusion_decision") test_fusion_decision();
    else if (name == "test_atomic_output_publisher") test_atomic_output_publisher();
    else if (name == "test_report_accounting_validation") test_report_accounting_validation();
    else if (name == "test_time_reference_validation") test_time_reference_validation();
    else if (name == "test_missing_removed_support_policy") test_missing_removed_support_policy();
    else if (name == "test_deprecated_absolute_remove_threshold_config_rejected") test_deprecated_absolute_remove_threshold_config_rejected();
    else if (name == "test_fusion_thresholds_and_internal_conflict") test_fusion_thresholds_and_internal_conflict();
    else if (name == "test_global_time_alignment_metadata") test_global_time_alignment_metadata();
    else if (name == "test_source_metadata_example_time_math") test_source_metadata_example_time_math();
    else if (name == "test_time_alignment_config_validation") test_time_alignment_config_validation();
    else {
        std::cerr << "unknown test: " << name << "\n";
        return 2;
    }
    return 0;
}
