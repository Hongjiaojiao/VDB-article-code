#pragma once

#include "initial_vdb_builder/spatial/CoordinateTransform.h"

#include <json/json.h>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace multi_source_fusion {

struct PointXYZ {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct VoxelKey {
    int x{0};
    int y{0};
    int z{0};

    bool operator==(const VoxelKey& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
    bool operator<(const VoxelKey& other) const {
        if (x != other.x) return x < other.x;
        if (y != other.y) return y < other.y;
        return z < other.z;
    }
    std::string str() const;
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const;
};

struct CoordinateContract {
    double voxel_size{0.0};
    double origin_x{0.0};
    double origin_y{0.0};
    double origin_z{0.0};
    Json::Value coordinate;
    std::string hash;
    initial_vdb_builder::CoordinateTransform transform{0.0, 0.0, 0.0, 1.0};

    VoxelKey worldToVoxel(const PointXYZ& point) const;
    PointXYZ voxelToWorld(const VoxelKey& voxel) const;
};

struct SourceInput {
    std::string source_id;
    int source_mask{0};
    std::filesystem::path added_pcd;
    std::filesystem::path added_metadata;
    std::filesystem::path removed_pcd;
    std::filesystem::path removed_metadata;
};

struct FusionConfig {
    std::string map_id;
    std::string target_version_id;
    std::filesystem::path metadata_path;
    std::filesystem::path manifest_path;
    std::string task_id;
    double T_start{0.0};
    double T_end{0.0};
    std::string time_reference{"T_end"};
    std::vector<SourceInput> sources;
    std::string confidence_mode{"time_distance"};
    double tau_source_evidence{0.10};
    double tau_add{0.50};
    double tau_remove{0.65};
    double tau_conflict{0.20};
    int isolated_neighbor_threshold{2};
    std::string isolated_noise_policy{"mark_only"};
    std::string missing_removed_support_policy{"error"};
    std::string report_mode{"summary"};
    std::string map_update_time_mode{"now_or_after_last_update"};
    double map_update_time_delta_seconds{0.001};
    double map_update_time{0.0};
    double config_load_seconds{0.0};
    std::filesystem::path fused_added_points;
    std::filesystem::path fused_removed_points;
    std::filesystem::path fused_all_with_attr;
    std::filesystem::path conflict_voxels;
    std::filesystem::path fusion_report;
};

struct SourceRecord {
    VoxelKey voxel;
    PointXYZ center;
    double C_point{0.0};
    std::string source_id;
    int source_mask{0};
    std::string confidence_source;
    std::string confidence_status{"ok"};
    double t_obs{0.0};
    bool has_t_obs{false};
    double t_obs_raw{0.0};
    bool has_t_obs_raw{false};
    double t_obs_aligned{0.0};
    bool has_t_obs_aligned{false};
    double C_dist{0.0};
    bool has_C_dist{false};
    double C_time{0.0};
    bool has_C_time{false};
    bool boundary_refine{false};
    bool has_boundary_refine{false};
    int region_id{0};
    bool has_region_id{false};
};

struct FusionResult {
    Json::Value report;
    std::vector<PointXYZ> fused_added;
    std::vector<PointXYZ> fused_removed;
    std::vector<PointXYZ> conflicts;
    Json::Value analysis_rows;
};

struct SourceMetadataBuildConfig {
    std::string source_id;
    int source_mask{0};
    std::filesystem::path observations_path;
    std::filesystem::path observation_export_report_path;
    std::filesystem::path added_pcd;
    std::filesystem::path removed_pcd;
    std::filesystem::path summary_json;
    std::filesystem::path metadata_path;
    double T_start{0.0};
    double T_end{0.0};
    std::string time_reference{"T_end"};
    bool time_alignment_enabled{false};
    std::string time_alignment_id;
    std::string time_alignment_mode{"global_source_offset"};
    std::string out_of_window_policy{"error"};
    double task_start_offset_seconds{0.0};
    double time_alignment_scale{1.0};
    double raw_effective_start{0.0};
    double raw_effective_end{0.0};
    double raw_effective_duration{0.0};
    double time_alignment_offset{0.0};
    std::uint64_t expected_observation_records{0};
    double lambda_time{60.0};
    double lambda_distance{30.0};
    double support_cell_size{0.50};
    std::string height_axis{"z"};
    std::string removed_support_aggregation{"max"};
    std::string missing_removed_support_policy{"error"};
    std::string missing_added_observation_policy{"error"};
    std::string metadata_record_format{"json"};
    std::filesystem::path added_metadata_output;
    std::filesystem::path removed_metadata_output;
};

Json::Value readJsonFile(const std::filesystem::path& path);
void writeJsonFileAtomic(const std::filesystem::path& path, const Json::Value& root);
CoordinateContract loadCoordinateContract(const std::filesystem::path& metadata_path);
FusionConfig loadFusionConfig(const std::filesystem::path& config_path);
SourceMetadataBuildConfig loadSourceMetadataBuildConfig(const std::filesystem::path& config_path);

std::vector<PointXYZ> readPcdXYZ(const std::filesystem::path& path);
void writePcdXYZ(const std::filesystem::path& path, const std::vector<PointXYZ>& points);
std::vector<std::string> pcdVoxelKeys(
    const std::vector<PointXYZ>& points,
    const CoordinateContract& contract,
    const std::string& context);

FusionResult runFusion(const FusionConfig& config);
void publishFusionOutputs(const FusionConfig& config, const FusionResult& result);
void buildSourceConfidenceMetadata(const SourceMetadataBuildConfig& config);

} // namespace multi_source_fusion
