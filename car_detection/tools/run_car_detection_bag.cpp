#include "car_detection/CarTerrainChangeDetector.h"
#include "car_detection/BackendMapClient.h"
#include "car_detection/ObservedAddPostProcessor.h"
#include "initial_vdb_builder/spatial/CoordinateTransform.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_msgs/TFMessage.h>

#include <json/json.h>

namespace fs = std::filesystem;

namespace {

using car_detection::CloudType;
using car_detection::GridIndex;
using car_detection::GridIndexHash;
using car_detection::HeightAxis;
using car_detection::AddMetadata;
using car_detection::BackendAckResult;
using car_detection::BackendChangeBatchState;
using car_detection::BackendMapClient;
using car_detection::BackendMapClientConfig;
using car_detection::BackendTaskState;
using car_detection::BackendUpdateWindow;
using car_detection::OldPointKey;
using car_detection::OldPointMaintenance;
using car_detection::OldPointState;
using car_detection::ObservedAddPostProcessConfig;
using car_detection::PointXYZ;
using car_detection::Pose3D;
using car_detection::RemoveMetadata;
using car_detection::TerrainChangeBatch;
using car_detection::TerrainChangeDiagnostics;
using car_detection::TerrainChangeFrontEnd;
using car_detection::TerrainChangeParameters;
using car_detection::TerrainKeyframeSource;

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kDetectorMode = "sfm_terrain_remove_add_v1";

double clampDouble(double value, double low, double high) {
    return std::max(low, std::min(value, high));
}

double median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    const std::size_t middle = values.size() / 2U;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle), values.end());
    const double upper = values[middle];
    if (values.size() % 2U == 1U) return upper;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle - 1U), values.end());
    return 0.5 * (values[middle - 1U] + upper);
}

double percentile(std::vector<double> values, double percentile_value) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const double clamped = clampDouble(percentile_value, 0.0, 100.0);
    const double rank = (clamped / 100.0) * static_cast<double>(values.size() - 1U);
    const std::size_t low_index = static_cast<std::size_t>(std::floor(rank));
    const std::size_t high_index = static_cast<std::size_t>(std::ceil(rank));
    if (low_index == high_index) return values[low_index];
    const double fraction = rank - static_cast<double>(low_index);
    return values[low_index] * (1.0 - fraction) + values[high_index] * fraction;
}

struct Config {
    std::string prior_ply;
    std::string bag_path;
    std::string cloud_topic{"/carla/loader_sensor_mount/lidar"};
    std::string odom_topic{"/carla/loader_sensor_mount/odometry"};
    std::string output_dir;
    std::string target_metadata_path;
    std::string target_map_id;
    std::string target_version_id;
    bool save_every_cloud_as_keyframe{true};
    bool export_interval_explicit{false};
    bool multi_batch_output{false};
    bool single_output_merged{false};
    bool export_final_incomplete{false};
    bool sync_backend_window{false};
    bool backend_auto_update{false};
    std::string mqtt_host{"127.0.0.1"};
    int mqtt_port{1883};
    std::string vehicle_id;
    double backend_upload_lead_s{30.0};
    double accelerated_demo_source_window_s{0.0};
    double window_processing_deadline_s{600.0};

    double keyframe_distance_m{0.5};
    double keyframe_angle_rad{0.2};
    double keyframe_time_interval_s{2.0};
    double start_offset_s{0.0};
    double duration_s{300.0};
    double detection_interval_s{5.0};
    double export_interval_s{300.0};
    double recent_time_window_s{10.0};
    double surrounding_radius_m{20.0};
    double grid_resolution_m{0.5};
    double tau_down_m{1.0};
    double layer_band_m{0.10};
    double write_band_m{0.20};
    bool no_prior_crop{false};
    bool debug_roi_enabled{false};
    double debug_roi_min_x{0.0};
    double debug_roi_max_x{0.0};
    double debug_roi_min_y{0.0};
    double debug_roi_max_y{0.0};
    double prior_crop_margin_m{20.0};
    double prior_crop_height_margin_m{20.0};
    double keyframe_leaf_size_m{0.20};
    double add_observation_leaf_size_m{0.05};
    double min_range_m{1.0};
    double max_range_m{180.0};
    double max_time_diff_s{0.10};
    double remove_weight_threshold{0.90};
    double remove_stale_weight_threshold{std::numeric_limits<double>::quiet_NaN()};
    bool remove_stale_weight_threshold_explicit{false};
    int min_remove_confirmations{2};
    int min_add_confirmations{1};
    int min_cell_points{8};
    int min_layer_points{4};
    int required_cell_confirmations{3};
    int min_region_cells{20};
    double min_region_area_m2{5.0};
    double remove_clearance_m{0.30};
    int min_current_support_points{12};
    int min_current_support_keyframes{2};
    int min_removed_points_per_cell{8};
    double min_removed_ratio_per_cell{0.25};
    int remove_support_neighbor_cells{1};
    double remove_support_surface_percentile{20.0};
    int boundary_refine_cells{2};
    bool residual_cleanup_enabled{true};
    int residual_cleanup_near_change_cells{4};
    int residual_cleanup_min_region_cells{1};
    bool stable_slope_remove_protection{true};
    int stable_slope_remove_radius_cells{5};
    int stable_slope_remove_min_cells{6};
    double stable_slope_remove_max_plane_rmse_m{0.50};
    double stable_slope_remove_max_residual_m{0.50};
    double stable_slope_remove_min_protected_ratio{0.60};
    bool local_surface_overlap_remove_protection{true};
    int local_surface_overlap_radius_cells{1};
    int local_surface_overlap_min_samples{8};
    int local_surface_overlap_min_keyframes{2};
    double local_surface_overlap_max_distance_m{0.75};
    double local_surface_overlap_min_protected_ratio{0.45};
    int max_prior_low_support_points_per_remove_cell{8};
    double max_prior_low_support_ratio_per_remove_cell{0.30};
    bool offline_refresh_prior_after_ack{false};
    int min_add_cell_points{12};
    int min_add_keyframes{2};
    int min_add_region_cells{3};
    int add_neighbor_radius_cells{1};
    bool add_b_only_neighbor_cells{true};
    double add_surface_percentile{20.0};
    double add_surface_band_m{0.35};
    bool add_surface_fill_holes{true};
    bool add_surface_fill_enclosed_holes{true};
    int add_surface_fill_closing_radius_cells{0};
    int add_surface_fill_support_radius_cells{4};
    int add_surface_fill_min_support_cells{8};
    int add_surface_fill_max_component_cells{400};
    double add_surface_fill_max_height_range_m{0.75};
    double add_surface_fill_max_new_points_ratio{4.0};
    int add_weak_hole_max_prior_points{4};
    double add_weak_hole_max_prior_to_current_ratio{0.25};
    int add_hole_remove_support_radius_cells{2};
    int add_surface_neighbor_consistency_radius_cells{0};
    int add_surface_neighbor_consistency_min_cells{6};
    double add_surface_neighbor_reference_percentile{75.0};
    double add_surface_max_above_neighbor_low_m{0.75};
    int merged_add_surface_height_iterations{8};
    int add_surface_temporal_min_support_batches{2};
    double add_surface_temporal_match_tolerance_m{0.35};
    int add_surface_temporal_anchor_radius_cells{8};
    int add_surface_temporal_anchor_min_cells{6};
    double add_surface_temporal_anchor_percentile{75.0};
    double add_surface_max_above_temporal_anchor_m{1.0};
    bool protect_direct_remove_slope_cells{true};
    int direct_remove_slope_radius_cells{5};
    int direct_remove_slope_min_cells{6};
    double direct_remove_slope_max_plane_rmse_m{0.5};
    double direct_remove_slope_max_residual_m{0.5};
    std::vector<double> excluded_intensity_values;
    int progress_interval{50};
    bool debug{false};
    double target_voxel_size{0.0};
    double target_origin_x{0.0};
    double target_origin_y{0.0};
    double target_origin_z{0.0};
    double world_x_offset_m{0.0};
    double world_y_offset_m{0.0};
    double world_z_offset_m{0.0};
    bool auto_z_alignment_enabled{false};
    bool alignment_check_enabled{false};
    double alignment_check_duration_s{60.0};
    double alignment_check_grid_resolution_m{0.5};
    double alignment_check_max_abs_median_dz_m{0.5};
    double alignment_check_max_below_prior_min_ratio{0.35};
    double alignment_check_max_above_prior_max_ratio{0.35};
    std::size_t alignment_check_min_matched_points{5000};
    int alignment_check_cloud_stride{10};

    TerrainChangeParameters detector_parameters;
};

ObservedAddPostProcessConfig observedAddPostProcessConfig(const Config& config) {
    ObservedAddPostProcessConfig result;
    result.xy_resolution = config.target_voxel_size;
    result.origin_x = config.target_origin_x;
    result.origin_y = config.target_origin_y;
    result.surface_resolution = config.grid_resolution_m;
    result.surface_percentile = config.add_surface_percentile;
    result.surface_band_m = config.add_surface_band_m;
    result.neighbor_radius_cells =
        config.add_surface_neighbor_consistency_radius_cells;
    result.neighbor_min_cells = static_cast<std::size_t>(
        config.add_surface_neighbor_consistency_min_cells);
    result.neighbor_reference_percentile =
        config.add_surface_neighbor_reference_percentile;
    result.max_above_neighbor_surface_m =
        config.add_surface_max_above_neighbor_low_m;
    result.height_filter_iterations = config.merged_add_surface_height_iterations;
    result.temporal_min_support_batches = static_cast<std::size_t>(
        config.add_surface_temporal_min_support_batches);
    result.temporal_surface_match_tolerance_m =
        config.add_surface_temporal_match_tolerance_m;
    result.temporal_anchor_radius_cells =
        config.add_surface_temporal_anchor_radius_cells;
    result.temporal_anchor_min_cells = static_cast<std::size_t>(
        config.add_surface_temporal_anchor_min_cells);
    result.temporal_anchor_reference_percentile =
        config.add_surface_temporal_anchor_percentile;
    result.max_above_temporal_anchor_m =
        config.add_surface_max_above_temporal_anchor_m;
    result.protect_direct_remove_slope_cells =
        config.protect_direct_remove_slope_cells;
    result.direct_remove_slope_radius_cells =
        config.direct_remove_slope_radius_cells;
    result.direct_remove_slope_min_cells = static_cast<std::size_t>(
        config.direct_remove_slope_min_cells);
    result.direct_remove_slope_max_plane_rmse_m =
        config.direct_remove_slope_max_plane_rmse_m;
    result.direct_remove_slope_max_residual_m =
        config.direct_remove_slope_max_residual_m;
    return result;
}

struct TargetCoordinateContract {
    std::string metadata_path;
    std::string map_id;
    std::string version_id;
    double voxel_size{0.0};
    double origin_x{0.0};
    double origin_y{0.0};
    double origin_z{0.0};
    initial_vdb_builder::CoordinateTransform transform{0.0, 0.0, 0.0, 1.0};
};

struct OdomPose {
    double stamp{0.0};
    Pose3D pose;
    std::string child_frame_id;
};

struct CropBounds {
    PointXYZ min;
    PointXYZ max;
    bool valid{false};
};

struct RunStatistics {
    double bag_start_time{0.0};
    double bag_stop_time{0.0};
    std::size_t odometry_count{0};
    std::size_t odometry_count_in_window{0};
    std::size_t prior_points_read{0};
    std::size_t prior_points_used{0};
    std::size_t cloud_messages_read{0};
    std::size_t cloud_messages_in_window{0};
    std::size_t keyframes_saved{0};
    std::size_t raw_points_seen{0};
    std::size_t raw_points_intensity_filtered{0};
    std::size_t raw_points_range_filtered{0};
    std::size_t raw_points_motion_compensation_filtered{0};
    std::size_t keyframe_points_kept{0};
    std::size_t add_observation_points_kept{0};
    std::size_t detections_run{0};
    std::size_t support_refine_candidate_cells{0};
    std::size_t support_refine_neighbor_cells{0};
    std::size_t support_refine_confirmed_cells{0};
    std::size_t boundary_refine_candidate_cells{0};
    std::size_t boundary_refine_cells{0};
    std::size_t boundary_refine_remove_updates{0};
    std::size_t boundary_refine_add_cells{0};
    std::size_t residual_cleanup_candidate_cells{0};
    std::size_t residual_cleanup_accepted_cells{0};
    std::size_t residual_cleanup_remove_updates{0};
    std::size_t residual_cleanup_add_cells{0};
    std::size_t stable_slope_protected_cells{0};
    std::size_t stable_slope_protected_remove_points{0};
    std::size_t local_surface_overlap_protected_cells{0};
    std::size_t local_surface_overlap_protected_remove_points{0};
    std::size_t prior_low_support_protected_cells{0};
    std::size_t prior_low_support_protected_remove_points{0};
    std::size_t add_recent_observation_cells{0};
    std::size_t add_observation_points_scanned{0};
    std::size_t add_observation_points_in_domain{0};
    std::size_t add_observation_cells{0};
    std::size_t add_sparse_remove_cells{0};
    std::size_t add_neighbor_support_cells{0};
    std::size_t add_b_only_neighbor_cells{0};
    std::size_t add_enclosed_hole_candidate_cells{0};
    std::size_t add_enclosed_hole_cells{0};
    std::size_t add_weak_hole_candidate_cells{0};
    std::size_t add_weak_hole_height_rejected_cells{0};
    std::size_t add_weak_hole_cells{0};
    std::size_t add_hole_remove_updates{0};
    std::size_t add_hole_add_updates{0};
    std::string odom_child_frame;
    std::string cloud_frame;
    bool point_time_field_found{false};
    double max_motion_compensation_time_diff_s{0.0};
    bool sensor_extrinsic_found{false};
    PointXYZ sensor_extrinsic_translation;
    std::array<double, 9> sensor_extrinsic_rotation{1.0, 0.0, 0.0,
                                                     0.0, 1.0, 0.0,
                                                     0.0, 0.0, 1.0};
    double world_z_offset_applied_m{0.0};
    bool alignment_check_run{false};
    bool alignment_check_passed{false};
    bool alignment_auto_z_applied{false};
    double alignment_initial_median_dz_m{0.0};
    double alignment_estimated_z_offset_m{0.0};
    std::size_t alignment_sampled_points{0};
    std::size_t alignment_matched_points{0};
    double alignment_matched_ratio{0.0};
    double alignment_median_dz_m{0.0};
    double alignment_abs_median_dz_m{0.0};
    double alignment_p05_dz_m{0.0};
    double alignment_p95_dz_m{0.0};
    double alignment_below_prior_min_ratio{0.0};
    double alignment_above_prior_max_ratio{0.0};
};

struct BackendAutoUpdateSession {
    BackendMapClient client;
    BackendUpdateWindow window;
    std::string map_id;
    std::string version_id;
    std::string vehicle_id;
    fs::path state_root;
    double prior_radius_m{100.0};
    double observation_start_time{0.0};
    double upload_lead_s{30.0};
    double accelerated_demo_source_window_s{0.0};
    double processing_deadline_s{600.0};
    double world_x_offset_m{0.0};
    double world_y_offset_m{0.0};
    double world_z_offset_m{0.0};

    BackendAutoUpdateSession(
        BackendMapClient client_value,
        BackendUpdateWindow initial_window,
        const Config& config)
        : client(std::move(client_value)),
          window(std::move(initial_window)),
          map_id(config.target_map_id),
          version_id(config.target_version_id),
          vehicle_id(config.vehicle_id),
          state_root(fs::path(config.output_dir) / "backend_batches"),
          prior_radius_m(config.surrounding_radius_m + config.prior_crop_margin_m),
          upload_lead_s(config.backend_upload_lead_s),
          accelerated_demo_source_window_s(config.accelerated_demo_source_window_s),
          processing_deadline_s(config.window_processing_deadline_s),
          world_x_offset_m(config.world_x_offset_m),
          world_y_offset_m(config.world_y_offset_m),
          world_z_offset_m(config.world_z_offset_m) {
        const double now = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        observation_start_time = accelerated_demo_source_window_s > 0.0
            ? window.start_time
            : std::max(window.start_time, std::min(now, window.end_time));
    }

    bool acceleratedDemo() const { return accelerated_demo_source_window_s > 0.0; }

    double nextExportIntervalSeconds() const {
        return acceleratedDemo()
            ? accelerated_demo_source_window_s
            : window.duration_minutes * 60.0 - upload_lead_s;
    }
};

struct BackendCycleTiming {
    double pcd_write_seconds{0.0};
    double upload_seconds{0.0};
    double backend_submit_and_update_seconds{0.0};
    double prior_refresh_seconds{0.0};
    double next_window_seconds{0.0};
};

double elapsedSeconds(std::chrono::steady_clock::time_point start);

void appendWindowPerformance(
    const fs::path& output_dir,
    const BackendAutoUpdateSession& session,
    const BackendUpdateWindow& completed_window,
    const TerrainChangeBatch& batch,
    const BackendCycleTiming& timing,
    double detection_seconds,
    double total_seconds,
    bool within_deadline) {
    const fs::path performance_dir = output_dir / "performance";
    fs::create_directories(performance_dir);
    const fs::path path = performance_dir / "window_performance.jsonl";
    const fs::path batch_dir = session.state_root / completed_window.window_id /
        ("batch_" + std::to_string(batch.batch_id));
    std::error_code ec;
    const auto fileSizeOrZero = [&ec](const fs::path& value) -> Json::UInt64 {
        ec.clear();
        const std::uintmax_t size = fs::file_size(value, ec);
        return ec ? Json::UInt64(0) : Json::UInt64(size);
    };

    Json::Value root(Json::objectValue);
    root["schema_version"] = "car_update_window_performance_v1";
    root["map_id"] = session.map_id;
    root["version_id"] = session.version_id;
    root["vehicle_id"] = session.vehicle_id;
    root["window_id"] = completed_window.window_id;
    root["detector_batch_id"] = Json::UInt64(batch.batch_id);
    root["detector_start_time"] = batch.start_time;
    root["detector_end_time"] = batch.end_time;
    root["detector_source_duration_seconds"] =
        std::max(0.0, batch.end_time - batch.start_time);
    root["logical_window_start_time"] = completed_window.start_time;
    root["logical_window_end_time"] = completed_window.end_time;
    root["logical_window_duration_seconds"] =
        std::max(0.0, completed_window.end_time - completed_window.start_time);
    root["accelerated_single_vehicle_demo_mode"] = session.acceleratedDemo();
    root["added_points"] = Json::UInt64(batch.added_points.size());
    root["removed_points"] = Json::UInt64(batch.removed_points.size());
    root["added_bytes"] = fileSizeOrZero(batch_dir / "added_points.pcd");
    root["removed_bytes"] = fileSizeOrZero(batch_dir / "removed_points.pcd");
    root["detection_seconds"] = detection_seconds;
    root["pcd_write_seconds"] = timing.pcd_write_seconds;
    root["upload_seconds"] = timing.upload_seconds;
    root["backend_submit_and_update_seconds"] =
        timing.backend_submit_and_update_seconds;
    root["prior_refresh_seconds"] = timing.prior_refresh_seconds;
    root["next_window_seconds"] = timing.next_window_seconds;
    root["total_cycle_seconds"] = total_seconds;
    root["deadline_seconds"] = session.processing_deadline_s;
    root["within_deadline"] = within_deadline;

    std::ofstream output(path, std::ios::app);
    if (!output) {
        throw std::runtime_error(
            "failed to open window performance log: " + path.string());
    }
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    output << Json::writeString(builder, root) << '\n';
    if (!output) {
        throw std::runtime_error(
            "failed to append window performance log: " + path.string());
    }
}

void writePcdBinaryXyz(const fs::path& path, const std::vector<PointXYZ>& points);

BackendCycleTiming commitBatchToBackend(
    BackendAutoUpdateSession& session,
    TerrainChangeFrontEnd& detector,
    TerrainChangeBatch& batch,
    const Pose3D& current_pose,
    std::vector<PointXYZ>& active_prior_points,
    std::chrono::steady_clock::time_point deadline);

void accumulateDetectionDiagnostics(
    RunStatistics& stats,
    const TerrainChangeDiagnostics& diagnostics) {
    stats.support_refine_candidate_cells += diagnostics.support_refine_candidate_cells;
    stats.support_refine_neighbor_cells += diagnostics.support_refine_neighbor_cells;
    stats.support_refine_confirmed_cells += diagnostics.support_refine_confirmed_cells;
    stats.boundary_refine_candidate_cells += diagnostics.boundary_refine_candidate_cells;
    stats.boundary_refine_cells += diagnostics.boundary_refine_cells;
    stats.boundary_refine_remove_updates += diagnostics.boundary_refine_remove_updates;
    stats.boundary_refine_add_cells += diagnostics.boundary_refine_add_cells;
    stats.residual_cleanup_candidate_cells += diagnostics.residual_cleanup_candidate_cells;
    stats.residual_cleanup_accepted_cells += diagnostics.residual_cleanup_cells;
    stats.residual_cleanup_remove_updates += diagnostics.residual_cleanup_remove_updates;
    stats.residual_cleanup_add_cells += diagnostics.residual_cleanup_add_cells;
    stats.stable_slope_protected_cells += diagnostics.stable_slope_protected_cells;
    stats.stable_slope_protected_remove_points +=
        diagnostics.stable_slope_protected_remove_points;
    stats.local_surface_overlap_protected_cells +=
        diagnostics.local_surface_overlap_protected_cells;
    stats.local_surface_overlap_protected_remove_points +=
        diagnostics.local_surface_overlap_protected_remove_points;
    stats.prior_low_support_protected_cells +=
        diagnostics.prior_low_support_protected_cells;
    stats.prior_low_support_protected_remove_points +=
        diagnostics.prior_low_support_protected_remove_points;
    stats.add_recent_observation_cells += diagnostics.add_recent_observation_cells;
    stats.add_observation_points_scanned += diagnostics.add_observation_points_scanned;
    stats.add_observation_points_in_domain += diagnostics.add_observation_points_in_domain;
    stats.add_observation_cells += diagnostics.add_observation_cells;
    stats.add_sparse_remove_cells += diagnostics.add_sparse_remove_cells;
    stats.add_neighbor_support_cells += diagnostics.add_neighbor_support_cells;
    stats.add_b_only_neighbor_cells += diagnostics.add_b_only_neighbor_cells;
    stats.add_enclosed_hole_candidate_cells += diagnostics.add_enclosed_hole_candidate_cells;
    stats.add_enclosed_hole_cells += diagnostics.add_enclosed_hole_cells;
    stats.add_weak_hole_candidate_cells += diagnostics.add_weak_hole_candidate_cells;
    stats.add_weak_hole_height_rejected_cells +=
        diagnostics.add_weak_hole_height_rejected_cells;
    stats.add_weak_hole_cells += diagnostics.add_weak_hole_cells;
    stats.add_hole_remove_updates += diagnostics.add_hole_remove_updates;
    stats.add_hole_add_updates += diagnostics.add_hole_add_updates;
}

struct BatchOutputRecord {
    int batch_id{0};
    double start_time{0.0};
    double end_time{0.0};
    std::string label;
    std::size_t removed_points{0};
    std::size_t added_points{0};
    std::size_t add_surface_raw_points{0};
    std::size_t add_surface_regularized_points{0};
    std::size_t add_surface_fill_candidate_cells{0};
    std::size_t add_surface_fill_rejected_cells{0};
    std::size_t add_surface_fill_points{0};
    std::size_t add_surface_rejected_floating_points{0};
    std::size_t add_surface_xy_duplicates_discarded{0};
    fs::path removed_pcd;
    fs::path remove_metadata;
    fs::path added_pcd;
    fs::path add_metadata;
    fs::path summary_json;
};

struct VoxelIndex {
    int x{0};
    int y{0};
    int z{0};

    bool operator==(const VoxelIndex& other) const {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelIndexHash {
    std::size_t operator()(const VoxelIndex& key) const {
        std::size_t seed = std::hash<int>{}(key.x);
        seed ^= std::hash<int>{}(key.y) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
        seed ^= std::hash<int>{}(key.z) + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
        return seed;
    }
};

void writeDiagnosticsJsonl(std::ofstream& output, const TerrainChangeDiagnostics& diagnostics);

void printUsage(const char* program) {
    std::cout
        << "Usage: " << program << " --bag <path> --output_dir <dir> [--prior_ply <path> | --backend_auto_update --map_id <id> --version_id <id>] [options]\n"
        << "  --map_id <id>                  backend map for automatic initial-prior query\n"
        << "  --version_id <id>              backend version for automatic initial-prior query\n"
        << "  --target_metadata <path>       initial_vdb_builder target metadata; inferred from vdb_query report when omitted\n"
        << "  --cloud_topic <topic>          default /carla/loader_sensor_mount/lidar\n"
        << "  --odom_topic <topic>           default /carla/loader_sensor_mount/odometry\n"
        << "  --world_x_offset <m>         add a fixed x translation after map-frame projection\n"
        << "  --world_y_offset <m>         add a fixed y translation after map-frame projection\n"
        << "  --world_z_offset <m>         add a fixed z translation after map-frame projection\n"
        << "  --auto_z_alignment <0|1>    estimate world_z_offset from prior/current overlap before detection\n"
        << "  --alignment_check <0|1>     fail before output when keyframes do not align to the prior map\n"
        << "  --alignment_check_duration <s> default 60\n"
        << "  --alignment_check_max_abs_median_dz <m> default 0.5\n"
        << "  --keyframe_distance <m>        default 0.5\n"
        << "  --keyframe_angle_rad <rad>     default 0.2\n"
        << "  --keyframe_time_interval <s>   default 2.0, use 0 to disable time fallback\n"
        << "  --save_every_cloud_as_keyframe <0|1> default 1; use 0 for 0.5m/0.2rad keyframe gating\n"
        << "  --duration <s>                 default 300\n"
        << "  --start_offset <s>             default 0; start this many seconds after first odometry stamp\n"
        << "  --detection_interval <s>       default 5\n"
        << "  --export_interval <s>          default equals --duration; set 180 for 3min batches\n"
        << "  --sync_backend_window          use backend map window as export_interval (10..60min)\n"
        << "  --backend_auto_update          upload each exported batch, wait committed, ACK, and refresh prior\n"
        << "  --mqtt_host <host>             MQTT broker, default 127.0.0.1\n"
        << "  --mqtt_port <port>             MQTT broker port, default 1883\n"
        << "  --vehicle_id <id>              required by --backend_auto_update\n"
        << "  --backend_upload_lead <s>      export this many seconds before window end; default 30\n"
        << "  --accelerated_demo_source_window <s> single-vehicle local replay only; close one logical backend window per source interval\n"
        << "  --window_processing_deadline <s> stop accelerated replay when one detect/update cycle exceeds this limit; default 600\n"
        << "  --multi_batch_output           write timestamp-suffixed outputs for every exported batch\n"
        << "  --single_output_merged         keep batch debug outputs; root add keeps one latest surface point per target XY column\n"
        << "  --export_final_incomplete      force-export the final tail window even if it is shorter than export_interval\n"
        << "  --surrounding_radius <m>       default 20\n"
        << "  --grid_resolution <m>          default 0.5\n"
        << "  --tau_down <m>                 default 1.0\n"
        << "  --layer_band <m>               default 0.10\n"
        << "  --write_band <m>               default 0.20\n"
        << "  --min_cell_points <N>          default 8\n"
        << "  --min_layer_points <N>         default 4\n"
        << "  --required_cell_confirmations <N> default 3\n"
        << "  --min_region_cells <N>         default 20\n"
        << "  --min_region_area <m2>         default 5.0\n"
        << "  --no_prior_crop                read the full prior PLY without odom/stable-current cropping\n"
        << "  --debug_roi <xmin,xmax,ymin,ymax> write point-level remove evidence inside an ROI\n"
        << "  --prior_crop_margin <m>        default 20\n"
        << "  --prior_crop_height_margin <m> default 20\n"
        << "  --keyframe_leaf_size <m>       detection cloud leaf, default 0.20; use 0 to disable\n"
        << "  --add_observation_leaf_size <m> dense real-observation cache leaf, default 0.05; use 0 to disable\n"
        << "  --min_range <m>                default 1\n"
        << "  --max_range <m>                default 180\n"
        << "  --max_time_diff <s>            default 0.10\n"
        << "  --remove_weight_threshold <w>  default 0.90\n"
        << "  --remove_stale_weight_threshold <w> default auto; separates StaleOld trigger from output threshold\n"
        << "  --min_remove_confirmations <N> default 2\n"
        << "  --min_add_confirmations <N> default 1\n"
        << "  --remove_clearance <m>         default 0.30\n"
        << "  --min_current_support_points <N> default 12\n"
        << "  --min_current_support_keyframes <N> default 2\n"
        << "  --min_removed_points_per_cell <N> default 8\n"
        << "  --min_removed_ratio_per_cell <r> default 0.25\n"
        << "  --remove_support_neighbor_cells <N> default 1; restore-notebook B support lookup radius\n"
        << "  --remove_support_surface_percentile <p> default 20\n"
        << "  --boundary_refine_cells <N> default 2; recover sparse floating prior points around strict change regions\n"
        << "  --residual_cleanup <0|1>      default 1; cleanup near accepted/refined change regions\n"
        << "  --residual_cleanup_near_change_cells <N> default 4\n"
        << "  --residual_cleanup_min_region_cells <N> default 1\n"
        << "  --stable_slope_remove_protection <0|1> default 1; veto remove cells that fit current local terrain slope\n"
        << "  --stable_slope_remove_radius_cells <N> default 5\n"
        << "  --stable_slope_remove_min_cells <N> default 6\n"
        << "  --stable_slope_remove_max_plane_rmse <m> default 0.50\n"
        << "  --stable_slope_remove_max_residual <m> default 0.50\n"
        << "  --stable_slope_remove_min_protected_ratio <r> default 0.60\n"
        << "  --local_surface_overlap_remove_protection <0|1> default 1; veto remove cells with nearby current 3D observations\n"
        << "  --local_surface_overlap_radius_cells <N> default 1\n"
        << "  --local_surface_overlap_min_samples <N> default 8\n"
        << "  --local_surface_overlap_min_keyframes <N> default 2\n"
        << "  --local_surface_overlap_max_distance <m> default 0.75\n"
        << "  --local_surface_overlap_min_protected_ratio <r> default 0.45\n"
        << "  --max_prior_low_support_points_per_remove_cell <N> default 8\n"
        << "  --max_prior_low_support_ratio_per_remove_cell <r> default 0.30\n"
        << "  --offline_refresh_prior_after_ack <0|1> default 0; keep remove cumulative against the initial prior unless explicitly simulating backend refresh\n"
        << "  --min_add_cell_points <N> default 12\n"
        << "  --min_add_keyframes <N> default 2\n"
        << "  --min_add_region_cells <N> default 3\n"
        << "  --add_neighbor_radius_cells <N> default 1; observed add must be near exported remove cells\n"
        << "  --add_b_only_neighbor_cells <0|1> default 1; include observed B-only neighbor cells with exported-remove support\n"
        << "  --add_surface_percentile <p> default 20\n"
        << "  --add_surface_band <m> default 0.35\n"
        << "  --add_surface_fill_holes <0|1> default 1; select observed points in weak prior holes\n"
        << "  --add_surface_fill_enclosed_holes <0|1> default 1; select observed points in enclosed prior holes\n"
        << "  --add_surface_fill_closing_radius_cells <N> default 0; close prior occupancy before enclosed-hole search\n"
        << "  --add_surface_fill_support_radius_cells <N> default 4; weak-hole directional support search\n"
        << "  --add_surface_fill_min_support_cells <N> default 8; minimum prior points per directional support cell\n"
        << "  --add_surface_fill_max_component_cells <N> default 400\n"
        << "  --add_surface_fill_max_height_range <m> default 0.75; weak-hole support-band tolerance\n"
        << "  --add_surface_fill_max_new_points_ratio <r> default 4.0; maximum new hole cells relative to primary add cells\n"
        << "  --add_weak_hole_max_prior_points <N> default 4\n"
        << "  --add_weak_hole_max_prior_to_current_ratio <r> default 0.25\n"
        << "  --add_hole_remove_support_radius_cells <N> default 2\n"
        << "  --add_surface_neighbor_consistency_radius_cells <N> default 0; optional flat-site neighborhood-height filter\n"
        << "  --add_surface_neighbor_consistency_min_cells <N> default 6\n"
        << "  --add_surface_neighbor_reference_percentile <p> default 75; slope-tolerant neighborhood reference\n"
        << "  --add_surface_max_above_neighbor_low <m> default 0.75; reject unsupported upper surface cells\n"
        << "  --merged_add_surface_height_iterations <N> default 8; iterative floating-cell removal\n"
        << "  --add_surface_temporal_min_support_batches <N> default 2; stable merged-surface observations\n"
        << "  --add_surface_temporal_match_tolerance <m> default 0.35\n"
        << "  --add_surface_temporal_anchor_radius_cells <N> default 8; 4 m at 0.5 m grid\n"
        << "  --add_surface_temporal_anchor_min_cells <N> default 6\n"
        << "  --add_surface_temporal_anchor_percentile <p> default 75\n"
        << "  --add_surface_max_above_temporal_anchor <m> default 1.0\n"
        << "  --protect_direct_remove_slope_cells <0|1> default 1; retain direct replacements that fit stable local slope\n"
        << "  --direct_remove_slope_radius_cells <N> default 5; 2.5 m at 0.5 m grid\n"
        << "  --direct_remove_slope_min_cells <N> default 6\n"
        << "  --direct_remove_slope_max_plane_rmse <m> default 0.5\n"
        << "  --direct_remove_slope_max_residual <m> default 0.5\n"
        << "  --exclude_intensity_values <v1,v2,...>\n"
        << "  --debug                        write debug_detections.jsonl\n"
        << "  --progress_interval <N>        default 50\n";
}

template <typename T>
T parseValue(const std::string& value, const std::string& key);

template <>
std::string parseValue<std::string>(const std::string& value, const std::string&) {
    return value;
}

template <>
double parseValue<double>(const std::string& value, const std::string& key) {
    try {
        return std::stod(value);
    } catch (const std::exception&) {
        throw std::runtime_error("invalid numeric value for " + key + ": " + value);
    }
}

template <>
int parseValue<int>(const std::string& value, const std::string& key) {
    try {
        return std::stoi(value);
    } catch (const std::exception&) {
        throw std::runtime_error("invalid integer value for " + key + ": " + value);
    }
}

std::vector<double> parseDoubleList(const std::string& value, const std::string& key) {
    std::vector<double> values;
    std::stringstream stream(value);
    std::string item;
    while (std::getline(stream, item, ',')) {
        if (item.empty()) continue;
        values.push_back(parseValue<double>(item, key));
    }
    return values;
}

Config parseArguments(int argc, char** argv) {
    Config config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            std::exit(EXIT_SUCCESS);
        }
        if (arg == "--debug") {
            config.debug = true;
            continue;
        }
        if (arg == "--multi_batch_output") {
            config.multi_batch_output = true;
            continue;
        }
        if (arg == "--single_output_merged") {
            config.single_output_merged = true;
            continue;
        }
        if (arg == "--export_final_incomplete") {
            config.export_final_incomplete = true;
            continue;
        }
        if (arg == "--sync_backend_window") {
            config.sync_backend_window = true;
            continue;
        }
        if (arg == "--backend_auto_update") {
            config.backend_auto_update = true;
            config.sync_backend_window = true;
            continue;
        }
        if (arg == "--no_prior_crop") {
            config.no_prior_crop = true;
            continue;
        }
        if (arg.rfind("--", 0) != 0 || i + 1 >= argc) {
            throw std::runtime_error("bad argument near: " + arg);
        }
        const std::string value(argv[++i]);
        if (arg == "--prior_ply") {
            config.prior_ply = parseValue<std::string>(value, arg);
        } else if (arg == "--map_id") {
            config.target_map_id = parseValue<std::string>(value, arg);
        } else if (arg == "--version_id") {
            config.target_version_id = parseValue<std::string>(value, arg);
        } else if (arg == "--bag") {
            config.bag_path = parseValue<std::string>(value, arg);
        } else if (arg == "--mqtt_host") {
            config.mqtt_host = parseValue<std::string>(value, arg);
        } else if (arg == "--mqtt_port") {
            config.mqtt_port = parseValue<int>(value, arg);
        } else if (arg == "--vehicle_id") {
            config.vehicle_id = parseValue<std::string>(value, arg);
        } else if (arg == "--backend_upload_lead") {
            config.backend_upload_lead_s = parseValue<double>(value, arg);
        } else if (arg == "--accelerated_demo_source_window") {
            config.accelerated_demo_source_window_s = parseValue<double>(value, arg);
        } else if (arg == "--window_processing_deadline") {
            config.window_processing_deadline_s = parseValue<double>(value, arg);
        } else if (arg == "--cloud_topic") {
            config.cloud_topic = parseValue<std::string>(value, arg);
        } else if (arg == "--odom_topic") {
            config.odom_topic = parseValue<std::string>(value, arg);
        } else if (arg == "--world_x_offset") {
            config.world_x_offset_m = parseValue<double>(value, arg);
        } else if (arg == "--world_y_offset") {
            config.world_y_offset_m = parseValue<double>(value, arg);
        } else if (arg == "--world_z_offset") {
            config.world_z_offset_m = parseValue<double>(value, arg);
        } else if (arg == "--auto_z_alignment") {
            config.auto_z_alignment_enabled = parseValue<int>(value, arg) != 0;
        } else if (arg == "--alignment_check") {
            config.alignment_check_enabled = parseValue<int>(value, arg) != 0;
        } else if (arg == "--alignment_check_duration") {
            config.alignment_check_duration_s = parseValue<double>(value, arg);
        } else if (arg == "--alignment_check_grid_resolution") {
            config.alignment_check_grid_resolution_m = parseValue<double>(value, arg);
        } else if (arg == "--alignment_check_max_abs_median_dz") {
            config.alignment_check_max_abs_median_dz_m = parseValue<double>(value, arg);
        } else if (arg == "--alignment_check_max_below_prior_min_ratio") {
            config.alignment_check_max_below_prior_min_ratio = parseValue<double>(value, arg);
        } else if (arg == "--alignment_check_max_above_prior_max_ratio") {
            config.alignment_check_max_above_prior_max_ratio = parseValue<double>(value, arg);
        } else if (arg == "--alignment_check_min_matched_points") {
            const int parsed = parseValue<int>(value, arg);
            if (parsed < 1) {
                throw std::runtime_error("--alignment_check_min_matched_points must be >= 1");
            }
            config.alignment_check_min_matched_points = static_cast<std::size_t>(parsed);
        } else if (arg == "--alignment_check_cloud_stride") {
            config.alignment_check_cloud_stride = parseValue<int>(value, arg);
        } else if (arg == "--output_dir") {
            config.output_dir = parseValue<std::string>(value, arg);
        } else if (arg == "--target_metadata") {
            config.target_metadata_path = parseValue<std::string>(value, arg);
        } else if (arg == "--keyframe_distance") {
            config.keyframe_distance_m = parseValue<double>(value, arg);
        } else if (arg == "--keyframe_angle_rad") {
            config.keyframe_angle_rad = parseValue<double>(value, arg);
        } else if (arg == "--keyframe_time_interval") {
            config.keyframe_time_interval_s = parseValue<double>(value, arg);
        } else if (arg == "--save_every_cloud_as_keyframe") {
            config.save_every_cloud_as_keyframe = parseValue<int>(value, arg) != 0;
        } else if (arg == "--duration") {
            config.duration_s = parseValue<double>(value, arg);
        } else if (arg == "--start_offset") {
            config.start_offset_s = parseValue<double>(value, arg);
        } else if (arg == "--detection_interval") {
            config.detection_interval_s = parseValue<double>(value, arg);
        } else if (arg == "--export_interval") {
            config.export_interval_s = parseValue<double>(value, arg);
            config.export_interval_explicit = true;
        } else if (arg == "--surrounding_radius") {
            config.surrounding_radius_m = parseValue<double>(value, arg);
        } else if (arg == "--grid_resolution") {
            config.grid_resolution_m = parseValue<double>(value, arg);
        } else if (arg == "--tau_down") {
            config.tau_down_m = parseValue<double>(value, arg);
        } else if (arg == "--layer_band") {
            config.layer_band_m = parseValue<double>(value, arg);
        } else if (arg == "--write_band") {
            config.write_band_m = parseValue<double>(value, arg);
        } else if (arg == "--prior_crop_margin") {
            config.prior_crop_margin_m = parseValue<double>(value, arg);
        } else if (arg == "--prior_crop_height_margin") {
            config.prior_crop_height_margin_m = parseValue<double>(value, arg);
        } else if (arg == "--keyframe_leaf_size") {
            config.keyframe_leaf_size_m = parseValue<double>(value, arg);
        } else if (arg == "--add_observation_leaf_size") {
            config.add_observation_leaf_size_m = parseValue<double>(value, arg);
        } else if (arg == "--min_range") {
            config.min_range_m = parseValue<double>(value, arg);
        } else if (arg == "--max_range") {
            config.max_range_m = parseValue<double>(value, arg);
        } else if (arg == "--max_time_diff") {
            config.max_time_diff_s = parseValue<double>(value, arg);
        } else if (arg == "--remove_weight_threshold") {
            config.remove_weight_threshold = parseValue<double>(value, arg);
        } else if (arg == "--remove_stale_weight_threshold") {
            config.remove_stale_weight_threshold = parseValue<double>(value, arg);
            config.remove_stale_weight_threshold_explicit = true;
        } else if (arg == "--min_remove_confirmations") {
            config.min_remove_confirmations = parseValue<int>(value, arg);
        } else if (arg == "--min_add_confirmations") {
            config.min_add_confirmations = parseValue<int>(value, arg);
        } else if (arg == "--min_cell_points") {
            config.min_cell_points = parseValue<int>(value, arg);
        } else if (arg == "--min_layer_points") {
            config.min_layer_points = parseValue<int>(value, arg);
        } else if (arg == "--required_cell_confirmations") {
            config.required_cell_confirmations = parseValue<int>(value, arg);
        } else if (arg == "--min_region_cells") {
            config.min_region_cells = parseValue<int>(value, arg);
        } else if (arg == "--min_region_area") {
            config.min_region_area_m2 = parseValue<double>(value, arg);
        } else if (arg == "--remove_clearance") {
            config.remove_clearance_m = parseValue<double>(value, arg);
        } else if (arg == "--min_current_support_points") {
            config.min_current_support_points = parseValue<int>(value, arg);
        } else if (arg == "--min_current_support_keyframes") {
            config.min_current_support_keyframes = parseValue<int>(value, arg);
        } else if (arg == "--min_removed_points_per_cell") {
            config.min_removed_points_per_cell = parseValue<int>(value, arg);
        } else if (arg == "--min_removed_ratio_per_cell") {
            config.min_removed_ratio_per_cell = parseValue<double>(value, arg);
        } else if (arg == "--remove_support_neighbor_cells") {
            config.remove_support_neighbor_cells = parseValue<int>(value, arg);
        } else if (arg == "--remove_support_surface_percentile") {
            config.remove_support_surface_percentile = parseValue<double>(value, arg);
        } else if (arg == "--boundary_refine_cells") {
            config.boundary_refine_cells = parseValue<int>(value, arg);
        } else if (arg == "--residual_cleanup") {
            config.residual_cleanup_enabled = parseValue<int>(value, arg) != 0;
        } else if (arg == "--residual_cleanup_near_change_cells") {
            config.residual_cleanup_near_change_cells = parseValue<int>(value, arg);
        } else if (arg == "--residual_cleanup_min_region_cells") {
            config.residual_cleanup_min_region_cells = parseValue<int>(value, arg);
        } else if (arg == "--stable_slope_remove_protection") {
            config.stable_slope_remove_protection = parseValue<int>(value, arg) != 0;
        } else if (arg == "--stable_slope_remove_radius_cells") {
            config.stable_slope_remove_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--stable_slope_remove_min_cells") {
            config.stable_slope_remove_min_cells = parseValue<int>(value, arg);
        } else if (arg == "--stable_slope_remove_max_plane_rmse") {
            config.stable_slope_remove_max_plane_rmse_m = parseValue<double>(value, arg);
        } else if (arg == "--stable_slope_remove_max_residual") {
            config.stable_slope_remove_max_residual_m = parseValue<double>(value, arg);
        } else if (arg == "--stable_slope_remove_min_protected_ratio") {
            config.stable_slope_remove_min_protected_ratio = parseValue<double>(value, arg);
        } else if (arg == "--local_surface_overlap_remove_protection") {
            config.local_surface_overlap_remove_protection = parseValue<int>(value, arg) != 0;
        } else if (arg == "--local_surface_overlap_radius_cells") {
            config.local_surface_overlap_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--local_surface_overlap_min_samples") {
            config.local_surface_overlap_min_samples = parseValue<int>(value, arg);
        } else if (arg == "--local_surface_overlap_min_keyframes") {
            config.local_surface_overlap_min_keyframes = parseValue<int>(value, arg);
        } else if (arg == "--local_surface_overlap_max_distance") {
            config.local_surface_overlap_max_distance_m = parseValue<double>(value, arg);
        } else if (arg == "--local_surface_overlap_min_protected_ratio") {
            config.local_surface_overlap_min_protected_ratio = parseValue<double>(value, arg);
        } else if (arg == "--max_prior_low_support_points_per_remove_cell") {
            config.max_prior_low_support_points_per_remove_cell = parseValue<int>(value, arg);
        } else if (arg == "--max_prior_low_support_ratio_per_remove_cell") {
            config.max_prior_low_support_ratio_per_remove_cell = parseValue<double>(value, arg);
        } else if (arg == "--offline_refresh_prior_after_ack") {
            config.offline_refresh_prior_after_ack = parseValue<int>(value, arg) != 0;
        } else if (arg == "--min_add_cell_points") {
            config.min_add_cell_points = parseValue<int>(value, arg);
        } else if (arg == "--min_add_keyframes") {
            config.min_add_keyframes = parseValue<int>(value, arg);
        } else if (arg == "--min_add_region_cells") {
            config.min_add_region_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_neighbor_radius_cells") {
            config.add_neighbor_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_b_only_neighbor_cells") {
            config.add_b_only_neighbor_cells = parseValue<int>(value, arg) != 0;
        } else if (arg == "--add_surface_percentile") {
            config.add_surface_percentile = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_band") {
            config.add_surface_band_m = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_fill_holes") {
            config.add_surface_fill_holes = parseValue<int>(value, arg) != 0;
        } else if (arg == "--add_surface_fill_enclosed_holes") {
            config.add_surface_fill_enclosed_holes = parseValue<int>(value, arg) != 0;
        } else if (arg == "--add_surface_fill_closing_radius_cells") {
            config.add_surface_fill_closing_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_fill_support_radius_cells") {
            config.add_surface_fill_support_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_fill_min_support_cells") {
            config.add_surface_fill_min_support_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_fill_max_component_cells") {
            config.add_surface_fill_max_component_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_fill_max_height_range") {
            config.add_surface_fill_max_height_range_m = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_fill_max_new_points_ratio") {
            config.add_surface_fill_max_new_points_ratio = parseValue<double>(value, arg);
        } else if (arg == "--add_weak_hole_max_prior_points") {
            config.add_weak_hole_max_prior_points = parseValue<int>(value, arg);
        } else if (arg == "--add_weak_hole_max_prior_to_current_ratio") {
            config.add_weak_hole_max_prior_to_current_ratio = parseValue<double>(value, arg);
        } else if (arg == "--add_hole_remove_support_radius_cells") {
            config.add_hole_remove_support_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_neighbor_consistency_radius_cells") {
            config.add_surface_neighbor_consistency_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_neighbor_consistency_min_cells") {
            config.add_surface_neighbor_consistency_min_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_neighbor_reference_percentile") {
            config.add_surface_neighbor_reference_percentile = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_max_above_neighbor_low") {
            config.add_surface_max_above_neighbor_low_m = parseValue<double>(value, arg);
        } else if (arg == "--merged_add_surface_height_iterations") {
            config.merged_add_surface_height_iterations = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_temporal_min_support_batches") {
            config.add_surface_temporal_min_support_batches = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_temporal_match_tolerance") {
            config.add_surface_temporal_match_tolerance_m = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_temporal_anchor_radius_cells") {
            config.add_surface_temporal_anchor_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_temporal_anchor_min_cells") {
            config.add_surface_temporal_anchor_min_cells = parseValue<int>(value, arg);
        } else if (arg == "--add_surface_temporal_anchor_percentile") {
            config.add_surface_temporal_anchor_percentile = parseValue<double>(value, arg);
        } else if (arg == "--add_surface_max_above_temporal_anchor") {
            config.add_surface_max_above_temporal_anchor_m = parseValue<double>(value, arg);
        } else if (arg == "--protect_direct_remove_slope_cells") {
            config.protect_direct_remove_slope_cells = parseValue<int>(value, arg) != 0;
        } else if (arg == "--direct_remove_slope_radius_cells") {
            config.direct_remove_slope_radius_cells = parseValue<int>(value, arg);
        } else if (arg == "--direct_remove_slope_min_cells") {
            config.direct_remove_slope_min_cells = parseValue<int>(value, arg);
        } else if (arg == "--direct_remove_slope_max_plane_rmse") {
            config.direct_remove_slope_max_plane_rmse_m = parseValue<double>(value, arg);
        } else if (arg == "--direct_remove_slope_max_residual") {
            config.direct_remove_slope_max_residual_m = parseValue<double>(value, arg);
        } else if (arg == "--exclude_intensity_values") {
            config.excluded_intensity_values = parseDoubleList(value, arg);
        } else if (arg == "--debug_roi") {
            const std::vector<double> roi = parseDoubleList(value, arg);
            if (roi.size() != 4U) {
                throw std::runtime_error("--debug_roi expects xmin,xmax,ymin,ymax");
            }
            config.debug_roi_enabled = true;
            config.debug_roi_min_x = roi[0];
            config.debug_roi_max_x = roi[1];
            config.debug_roi_min_y = roi[2];
            config.debug_roi_max_y = roi[3];
        } else if (arg == "--progress_interval") {
            config.progress_interval = parseValue<int>(value, arg);
        } else {
            throw std::runtime_error("unknown argument: " + arg);
        }
    }

    if (config.bag_path.empty()) throw std::runtime_error("--bag is required");
    if (config.output_dir.empty()) throw std::runtime_error("--output_dir is required");
    if (config.prior_ply.empty() && !config.backend_auto_update) {
        throw std::runtime_error(
            "--prior_ply is required unless --backend_auto_update downloads the initial prior");
    }
    if (config.prior_ply.empty() &&
        (config.target_map_id.empty() || config.target_version_id.empty())) {
        throw std::runtime_error(
            "--map_id and --version_id are required for automatic initial-prior query");
    }
    if (config.backend_auto_update && config.vehicle_id.empty()) {
        throw std::runtime_error("--vehicle_id is required by --backend_auto_update");
    }
    if (!std::isfinite(config.backend_upload_lead_s) ||
        config.backend_upload_lead_s <= 0.0) {
        throw std::runtime_error("--backend_upload_lead must be finite and > 0");
    }
    if (!std::isfinite(config.accelerated_demo_source_window_s) ||
        config.accelerated_demo_source_window_s < 0.0) {
        throw std::runtime_error(
            "--accelerated_demo_source_window must be finite and >= 0");
    }
    if (config.accelerated_demo_source_window_s > 0.0 &&
        !config.backend_auto_update) {
        throw std::runtime_error(
            "--accelerated_demo_source_window requires --backend_auto_update");
    }
    if (!std::isfinite(config.window_processing_deadline_s) ||
        config.window_processing_deadline_s <= 0.0) {
        throw std::runtime_error(
            "--window_processing_deadline must be finite and > 0");
    }
    if (config.keyframe_distance_m <= 0.0) throw std::runtime_error("--keyframe_distance must be > 0");
    if (config.keyframe_angle_rad <= 0.0) throw std::runtime_error("--keyframe_angle_rad must be > 0");
    if (config.keyframe_time_interval_s < 0.0) {
        throw std::runtime_error("--keyframe_time_interval must be >= 0");
    }
    if (config.duration_s <= 0.0) throw std::runtime_error("--duration must be > 0");
    if (!std::isfinite(config.start_offset_s) || config.start_offset_s < 0.0) {
        throw std::runtime_error("--start_offset must be finite and >= 0");
    }
    if (config.detection_interval_s < 0.0) throw std::runtime_error("--detection_interval must be >= 0");
    if (config.export_interval_s <= 0.0) throw std::runtime_error("--export_interval must be > 0");
    if (!std::isfinite(config.world_x_offset_m) ||
        !std::isfinite(config.world_y_offset_m) ||
        !std::isfinite(config.world_z_offset_m)) {
        throw std::runtime_error("world XYZ offsets must be finite");
    }
    if (config.alignment_check_duration_s <= 0.0) {
        throw std::runtime_error("--alignment_check_duration must be > 0");
    }
    if (config.alignment_check_grid_resolution_m <= 0.0) {
        throw std::runtime_error("--alignment_check_grid_resolution must be > 0");
    }
    if (config.alignment_check_max_abs_median_dz_m < 0.0) {
        throw std::runtime_error("--alignment_check_max_abs_median_dz must be >= 0");
    }
    if (config.alignment_check_max_below_prior_min_ratio < 0.0
        || config.alignment_check_max_below_prior_min_ratio > 1.0) {
        throw std::runtime_error("--alignment_check_max_below_prior_min_ratio must be in [0, 1]");
    }
    if (config.alignment_check_max_above_prior_max_ratio < 0.0
        || config.alignment_check_max_above_prior_max_ratio > 1.0) {
        throw std::runtime_error("--alignment_check_max_above_prior_max_ratio must be in [0, 1]");
    }
    if (config.alignment_check_min_matched_points < 1U) {
        throw std::runtime_error("--alignment_check_min_matched_points must be >= 1");
    }
    if (config.alignment_check_cloud_stride < 1) {
        throw std::runtime_error("--alignment_check_cloud_stride must be >= 1");
    }
    if (config.grid_resolution_m <= 0.0) throw std::runtime_error("--grid_resolution must be > 0");
    if (config.tau_down_m <= 0.0) throw std::runtime_error("--tau_down must be > 0");
    if (config.layer_band_m < 0.0) throw std::runtime_error("--layer_band must be >= 0");
    if (config.write_band_m < 0.0) throw std::runtime_error("--write_band must be >= 0");
    if (config.prior_crop_margin_m < 0.0) throw std::runtime_error("--prior_crop_margin must be >= 0");
    if (config.prior_crop_height_margin_m < 0.0) {
        throw std::runtime_error("--prior_crop_height_margin must be >= 0");
    }
    if (config.debug_roi_enabled) {
        if (config.debug_roi_min_x >= config.debug_roi_max_x
            || config.debug_roi_min_y >= config.debug_roi_max_y) {
            throw std::runtime_error("--debug_roi min values must be smaller than max values");
        }
    }
    if (config.keyframe_leaf_size_m < 0.0) throw std::runtime_error("--keyframe_leaf_size must be >= 0");
    if (config.add_observation_leaf_size_m < 0.0) {
        throw std::runtime_error("--add_observation_leaf_size must be >= 0");
    }
    if (config.keyframe_leaf_size_m > 0.0
        && config.add_observation_leaf_size_m > config.keyframe_leaf_size_m) {
        throw std::runtime_error(
            "--add_observation_leaf_size must not exceed --keyframe_leaf_size");
    }
    if (config.min_range_m < 0.0 || config.max_range_m <= config.min_range_m) {
        throw std::runtime_error("range limits must satisfy 0 <= min_range < max_range");
    }
    if (config.max_time_diff_s < 0.0) throw std::runtime_error("--max_time_diff must be >= 0");
    if (config.remove_weight_threshold < 0.0 || config.remove_weight_threshold > 1.0) {
        throw std::runtime_error("--remove_weight_threshold must be in [0, 1]");
    }
    if (config.remove_stale_weight_threshold_explicit
        && (config.remove_stale_weight_threshold < 0.0 || config.remove_stale_weight_threshold > 1.0)) {
        throw std::runtime_error("--remove_stale_weight_threshold must be in [0, 1]");
    }
    if (config.min_remove_confirmations < 1) {
        throw std::runtime_error("--min_remove_confirmations must be >= 1");
    }
    if (config.min_add_confirmations < 1) {
        throw std::runtime_error("--min_add_confirmations must be >= 1");
    }
    if (config.min_cell_points < 1) throw std::runtime_error("--min_cell_points must be >= 1");
    if (config.min_layer_points < 1) throw std::runtime_error("--min_layer_points must be >= 1");
    if (config.required_cell_confirmations < 1) {
        throw std::runtime_error("--required_cell_confirmations must be >= 1");
    }
    if (config.min_region_cells < 1) throw std::runtime_error("--min_region_cells must be >= 1");
    if (config.min_region_area_m2 < 0.0) throw std::runtime_error("--min_region_area must be >= 0");
    if (config.remove_clearance_m < 0.0) throw std::runtime_error("--remove_clearance must be >= 0");
    if (config.min_current_support_points < 1) {
        throw std::runtime_error("--min_current_support_points must be >= 1");
    }
    if (config.min_current_support_keyframes < 1) {
        throw std::runtime_error("--min_current_support_keyframes must be >= 1");
    }
    if (config.min_removed_points_per_cell < 1) {
        throw std::runtime_error("--min_removed_points_per_cell must be >= 1");
    }
    if (config.min_removed_ratio_per_cell < 0.0 || config.min_removed_ratio_per_cell > 1.0) {
        throw std::runtime_error("--min_removed_ratio_per_cell must be in [0, 1]");
    }
    if (config.remove_support_neighbor_cells < 0) {
        throw std::runtime_error("--remove_support_neighbor_cells must be >= 0");
    }
    if (config.remove_support_surface_percentile < 0.0
        || config.remove_support_surface_percentile > 100.0) {
        throw std::runtime_error("--remove_support_surface_percentile must be in [0, 100]");
    }
    if (config.boundary_refine_cells < 0) {
        throw std::runtime_error("--boundary_refine_cells must be >= 0");
    }
    if (config.residual_cleanup_near_change_cells < 0) {
        throw std::runtime_error("--residual_cleanup_near_change_cells must be >= 0");
    }
    if (config.residual_cleanup_min_region_cells < 1) {
        throw std::runtime_error("--residual_cleanup_min_region_cells must be >= 1");
    }
    if (config.stable_slope_remove_radius_cells < 0) {
        throw std::runtime_error("--stable_slope_remove_radius_cells must be >= 0");
    }
    if (config.stable_slope_remove_min_cells < 3) {
        throw std::runtime_error("--stable_slope_remove_min_cells must be >= 3");
    }
    if (config.stable_slope_remove_max_plane_rmse_m < 0.0) {
        throw std::runtime_error("--stable_slope_remove_max_plane_rmse must be >= 0");
    }
    if (config.stable_slope_remove_max_residual_m < 0.0) {
        throw std::runtime_error("--stable_slope_remove_max_residual must be >= 0");
    }
    if (config.stable_slope_remove_min_protected_ratio < 0.0
        || config.stable_slope_remove_min_protected_ratio > 1.0) {
        throw std::runtime_error("--stable_slope_remove_min_protected_ratio must be in [0, 1]");
    }
    if (config.local_surface_overlap_radius_cells < 0) {
        throw std::runtime_error("--local_surface_overlap_radius_cells must be >= 0");
    }
    if (config.local_surface_overlap_min_samples < 1) {
        throw std::runtime_error("--local_surface_overlap_min_samples must be >= 1");
    }
    if (config.local_surface_overlap_min_keyframes < 1) {
        throw std::runtime_error("--local_surface_overlap_min_keyframes must be >= 1");
    }
    if (config.local_surface_overlap_max_distance_m < 0.0) {
        throw std::runtime_error("--local_surface_overlap_max_distance must be >= 0");
    }
    if (config.local_surface_overlap_min_protected_ratio < 0.0
        || config.local_surface_overlap_min_protected_ratio > 1.0) {
        throw std::runtime_error("--local_surface_overlap_min_protected_ratio must be in [0, 1]");
    }
    if (config.max_prior_low_support_points_per_remove_cell < 0) {
        throw std::runtime_error("--max_prior_low_support_points_per_remove_cell must be >= 0");
    }
    if (config.max_prior_low_support_ratio_per_remove_cell < 0.0
        || config.max_prior_low_support_ratio_per_remove_cell > 1.0) {
        throw std::runtime_error("--max_prior_low_support_ratio_per_remove_cell must be in [0, 1]");
    }
    if (config.min_add_cell_points < 1) {
        throw std::runtime_error("--min_add_cell_points must be >= 1");
    }
    if (config.min_add_keyframes < 1) {
        throw std::runtime_error("--min_add_keyframes must be >= 1");
    }
    if (config.min_add_region_cells < 1) {
        throw std::runtime_error("--min_add_region_cells must be >= 1");
    }
    if (config.add_neighbor_radius_cells < 0) {
        throw std::runtime_error("--add_neighbor_radius_cells must be >= 0");
    }
    if (config.add_surface_percentile < 0.0 || config.add_surface_percentile > 100.0) {
        throw std::runtime_error("--add_surface_percentile must be in [0, 100]");
    }
    if (config.add_surface_band_m < 0.0) {
        throw std::runtime_error("--add_surface_band must be >= 0");
    }
    if (config.merged_add_surface_height_iterations < 1) {
        throw std::runtime_error("--merged_add_surface_height_iterations must be >= 1");
    }
    if (config.add_surface_temporal_min_support_batches < 1) {
        throw std::runtime_error("--add_surface_temporal_min_support_batches must be >= 1");
    }
    if (config.add_surface_temporal_match_tolerance_m < 0.0) {
        throw std::runtime_error("--add_surface_temporal_match_tolerance must be >= 0");
    }
    if (config.add_surface_temporal_anchor_radius_cells < 0) {
        throw std::runtime_error("--add_surface_temporal_anchor_radius_cells must be >= 0");
    }
    if (config.add_surface_temporal_anchor_min_cells < 1) {
        throw std::runtime_error("--add_surface_temporal_anchor_min_cells must be >= 1");
    }
    if (config.add_surface_temporal_anchor_percentile < 0.0
        || config.add_surface_temporal_anchor_percentile > 100.0) {
        throw std::runtime_error("--add_surface_temporal_anchor_percentile must be in [0, 100]");
    }
    if (config.add_surface_max_above_temporal_anchor_m < 0.0) {
        throw std::runtime_error("--add_surface_max_above_temporal_anchor must be >= 0");
    }
    if (config.direct_remove_slope_radius_cells < 0) {
        throw std::runtime_error("--direct_remove_slope_radius_cells must be >= 0");
    }
    if (config.direct_remove_slope_min_cells < 3) {
        throw std::runtime_error("--direct_remove_slope_min_cells must be >= 3");
    }
    if (config.direct_remove_slope_max_plane_rmse_m < 0.0) {
        throw std::runtime_error("--direct_remove_slope_max_plane_rmse must be >= 0");
    }
    if (config.direct_remove_slope_max_residual_m < 0.0) {
        throw std::runtime_error("--direct_remove_slope_max_residual must be >= 0");
    }
    if (config.add_surface_fill_closing_radius_cells < 0) {
        throw std::runtime_error("--add_surface_fill_closing_radius_cells must be >= 0");
    }
    if (config.add_surface_fill_support_radius_cells < 1) {
        throw std::runtime_error("--add_surface_fill_support_radius_cells must be >= 1");
    }
    if (config.add_surface_fill_min_support_cells < 1) {
        throw std::runtime_error("--add_surface_fill_min_support_cells must be >= 1");
    }
    if (config.add_surface_fill_max_component_cells < 1) {
        throw std::runtime_error("--add_surface_fill_max_component_cells must be >= 1");
    }
    if (config.add_surface_fill_max_height_range_m < 0.0) {
        throw std::runtime_error("--add_surface_fill_max_height_range must be >= 0");
    }
    if (config.add_surface_fill_max_new_points_ratio < 0.0) {
        throw std::runtime_error("--add_surface_fill_max_new_points_ratio must be >= 0");
    }
    if (config.add_weak_hole_max_prior_points < 0) {
        throw std::runtime_error("--add_weak_hole_max_prior_points must be >= 0");
    }
    if (config.add_weak_hole_max_prior_to_current_ratio < 0.0) {
        throw std::runtime_error(
            "--add_weak_hole_max_prior_to_current_ratio must be >= 0");
    }
    if (config.add_hole_remove_support_radius_cells < 1) {
        throw std::runtime_error(
            "--add_hole_remove_support_radius_cells must be >= 1");
    }
    if (config.add_surface_neighbor_consistency_radius_cells < 0) {
        throw std::runtime_error("--add_surface_neighbor_consistency_radius_cells must be >= 0");
    }
    if (config.add_surface_neighbor_consistency_min_cells < 1) {
        throw std::runtime_error("--add_surface_neighbor_consistency_min_cells must be >= 1");
    }
    if (config.add_surface_neighbor_reference_percentile < 0.0
        || config.add_surface_neighbor_reference_percentile > 100.0) {
        throw std::runtime_error(
            "--add_surface_neighbor_reference_percentile must be in [0, 100]");
    }
    if (config.add_surface_max_above_neighbor_low_m < 0.0) {
        throw std::runtime_error("--add_surface_max_above_neighbor_low must be >= 0");
    }
    if (config.progress_interval < 1) throw std::runtime_error("--progress_interval must be >= 1");

    if (!config.export_interval_explicit) {
        config.export_interval_s = config.duration_s;
    }
    config.detector_parameters.keyframe_distance_m = config.keyframe_distance_m;
    config.detector_parameters.keyframe_angle_degrees = config.keyframe_angle_rad * 180.0 / kPi;
    config.detector_parameters.keyframe_time_interval_s = config.keyframe_time_interval_s;
    config.detector_parameters.detection_interval_s = config.detection_interval_s;
    config.detector_parameters.export_interval_s = config.export_interval_s;
    config.detector_parameters.recent_time_window_s = config.recent_time_window_s;
    config.detector_parameters.surrounding_keyframe_search_radius_m = config.surrounding_radius_m;
    config.detector_parameters.grid_resolution_m = config.grid_resolution_m;
    config.detector_parameters.tau_down_m = config.tau_down_m;
    config.detector_parameters.layer_band_m = config.layer_band_m;
    config.detector_parameters.write_band_m = config.write_band_m;
    config.detector_parameters.remove_output_weight_max = config.remove_weight_threshold;
    if (config.remove_stale_weight_threshold_explicit) {
        config.detector_parameters.remove_stale_weight_max = config.remove_stale_weight_threshold;
    } else {
        const double weight_after_required_confirmations = 1.0
            - config.detector_parameters.weight_drop_per_confirmation
                * static_cast<double>(config.min_remove_confirmations);
        config.remove_stale_weight_threshold = clampDouble(
            std::min(config.remove_weight_threshold, weight_after_required_confirmations),
            config.detector_parameters.min_feature_weight,
            1.0);
        config.detector_parameters.remove_stale_weight_max = config.remove_stale_weight_threshold;
    }
    config.detector_parameters.min_remove_confirmations =
        static_cast<std::size_t>(config.min_remove_confirmations);
    config.detector_parameters.min_add_confirmations =
        static_cast<std::size_t>(config.min_add_confirmations);
    config.detector_parameters.min_cell_points =
        static_cast<std::size_t>(config.min_cell_points);
    config.detector_parameters.min_layer_points =
        static_cast<std::size_t>(config.min_layer_points);
    config.detector_parameters.min_current_support_points =
        static_cast<std::size_t>(config.min_current_support_points);
    config.detector_parameters.min_current_support_keyframes =
        static_cast<std::size_t>(config.min_current_support_keyframes);
    config.detector_parameters.required_cell_confirmations =
        static_cast<std::size_t>(config.required_cell_confirmations);
    config.detector_parameters.min_region_cells =
        static_cast<std::size_t>(config.min_region_cells);
    config.detector_parameters.min_region_area_m2 = config.min_region_area_m2;
    config.detector_parameters.min_removed_points_per_cell =
        static_cast<std::size_t>(config.min_removed_points_per_cell);
    config.detector_parameters.min_removed_ratio_per_cell = config.min_removed_ratio_per_cell;
    config.detector_parameters.remove_clearance_m = config.remove_clearance_m;
    config.detector_parameters.remove_support_neighbor_cells =
        config.remove_support_neighbor_cells;
    config.detector_parameters.remove_support_surface_percentile =
        config.remove_support_surface_percentile;
    config.detector_parameters.boundary_refine_cells = config.boundary_refine_cells;
    config.detector_parameters.residual_cleanup_enabled = config.residual_cleanup_enabled;
    config.detector_parameters.residual_cleanup_near_change_cells =
        config.residual_cleanup_near_change_cells;
    config.detector_parameters.residual_cleanup_min_region_cells =
        static_cast<std::size_t>(config.residual_cleanup_min_region_cells);
    config.detector_parameters.stable_slope_remove_protection_enabled =
        config.stable_slope_remove_protection;
    config.detector_parameters.stable_slope_remove_radius_cells =
        config.stable_slope_remove_radius_cells;
    config.detector_parameters.stable_slope_remove_min_cells =
        static_cast<std::size_t>(config.stable_slope_remove_min_cells);
    config.detector_parameters.stable_slope_remove_max_plane_rmse_m =
        config.stable_slope_remove_max_plane_rmse_m;
    config.detector_parameters.stable_slope_remove_max_residual_m =
        config.stable_slope_remove_max_residual_m;
    config.detector_parameters.stable_slope_remove_min_protected_ratio =
        config.stable_slope_remove_min_protected_ratio;
    config.detector_parameters.local_surface_overlap_remove_protection_enabled =
        config.local_surface_overlap_remove_protection;
    config.detector_parameters.local_surface_overlap_radius_cells =
        config.local_surface_overlap_radius_cells;
    config.detector_parameters.local_surface_overlap_min_samples =
        static_cast<std::size_t>(config.local_surface_overlap_min_samples);
    config.detector_parameters.local_surface_overlap_min_keyframes =
        static_cast<std::size_t>(config.local_surface_overlap_min_keyframes);
    config.detector_parameters.local_surface_overlap_max_distance_m =
        config.local_surface_overlap_max_distance_m;
    config.detector_parameters.local_surface_overlap_min_protected_ratio =
        config.local_surface_overlap_min_protected_ratio;
    config.detector_parameters.max_prior_low_support_points_per_remove_cell =
        static_cast<std::size_t>(config.max_prior_low_support_points_per_remove_cell);
    config.detector_parameters.max_prior_low_support_ratio_per_remove_cell =
        config.max_prior_low_support_ratio_per_remove_cell;
    config.detector_parameters.min_add_cell_points =
        static_cast<std::size_t>(config.min_add_cell_points);
    config.detector_parameters.min_add_keyframes =
        static_cast<std::size_t>(config.min_add_keyframes);
    config.detector_parameters.min_add_region_cells =
        static_cast<std::size_t>(config.min_add_region_cells);
    config.detector_parameters.add_neighbor_radius_cells = config.add_neighbor_radius_cells;
    config.detector_parameters.add_b_only_neighbor_cells = config.add_b_only_neighbor_cells;
    config.detector_parameters.add_surface_percentile = config.add_surface_percentile;
    config.detector_parameters.add_surface_band_m = config.add_surface_band_m;
    config.detector_parameters.add_observed_hole_fill_enabled =
        config.add_surface_fill_holes || config.add_surface_fill_enclosed_holes;
    config.detector_parameters.add_weak_hole_fill_enabled =
        config.add_surface_fill_holes;
    config.detector_parameters.add_enclosed_hole_fill_enabled =
        config.add_surface_fill_enclosed_holes;
    config.detector_parameters.add_hole_closing_radius_cells =
        config.add_surface_fill_closing_radius_cells;
    config.detector_parameters.add_hole_support_radius_cells =
        config.add_surface_fill_support_radius_cells;
    config.detector_parameters.add_hole_min_prior_support_points =
        static_cast<std::size_t>(config.add_surface_fill_min_support_cells);
    config.detector_parameters.add_hole_max_component_cells =
        static_cast<std::size_t>(config.add_surface_fill_max_component_cells);
    config.detector_parameters.add_hole_height_tolerance_m =
        config.add_surface_fill_max_height_range_m;
    config.detector_parameters.add_hole_max_new_cells_ratio =
        config.add_surface_fill_max_new_points_ratio;
    config.detector_parameters.add_weak_hole_max_prior_points =
        static_cast<std::size_t>(config.add_weak_hole_max_prior_points);
    config.detector_parameters.add_weak_hole_max_prior_to_current_ratio =
        config.add_weak_hole_max_prior_to_current_ratio;
    config.detector_parameters.add_hole_remove_support_radius_cells =
        config.add_hole_remove_support_radius_cells;
    config.detector_parameters.remove_output_prior_map_only = true;
    return config;
}

Json::Value readJsonFile(const fs::path& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("failed to open JSON file: " + path.string());
    }

    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string errors;
    if (!Json::parseFromStream(builder, input, &root, &errors)) {
        throw std::runtime_error("failed to parse JSON file " + path.string() + ": " + errors);
    }
    return root;
}

std::optional<fs::path> resolveTargetMetadataPath(const Config& config) {
    if (!config.target_metadata_path.empty()) {
        return fs::path(config.target_metadata_path);
    }

    const fs::path prior_path(config.prior_ply);
    const fs::path report_path =
        prior_path.parent_path() / (prior_path.stem().string() + "_report.json");
    if (!fs::exists(report_path)) {
        return std::nullopt;
    }

    const Json::Value report = readJsonFile(report_path);
    const std::string metadata_path =
        report["query_target"].get("metadata_path", "").asString();
    if (metadata_path.empty()) {
        throw std::runtime_error(
            "vdb_query report does not contain query_target.metadata_path: " +
            report_path.string());
    }
    return fs::path(metadata_path);
}

TargetCoordinateContract loadTargetCoordinateContract(const fs::path& metadata_path) {
    const Json::Value metadata = readJsonFile(metadata_path);
    const Json::Value& coordinate = metadata["coordinate"];
    const auto require = [&](const std::string& key, const std::string& expected) {
        const std::string actual = coordinate.get(key, "").asString();
        if (actual != expected) {
            throw std::runtime_error(
                "metadata coordinate." + key + " must be " + expected +
                ", got " + actual + ": " + metadata_path.string());
        }
    };
    require("mode", "openvdb_transform");
    require("origin_semantic", "world_position_of_index_0_center");
    require("voxel_index_rule", "nearest_integer_center");
    require("half_voxel_tie_rule", "toward_positive_index");

    TargetCoordinateContract contract;
    contract.metadata_path = metadata_path.string();
    contract.map_id = metadata.get("map_id", "").asString();
    contract.version_id = metadata.get("version_id", "").asString();
    contract.voxel_size = metadata.get("voxel_size", 0.0).asDouble();
    contract.origin_x = coordinate.get("origin_x", 0.0).asDouble();
    contract.origin_y = coordinate.get("origin_y", 0.0).asDouble();
    contract.origin_z = coordinate.get("origin_z", 0.0).asDouble();
    if (!std::isfinite(contract.voxel_size) || contract.voxel_size <= 0.0) {
        throw std::runtime_error("metadata voxel_size must be positive: " + metadata_path.string());
    }

    const Json::Value& matrix = coordinate["index_to_world_matrix"];
    if (!matrix.isArray() || matrix.size() != 4) {
        throw std::runtime_error("metadata index_to_world_matrix must be 4x4: " + metadata_path.string());
    }
    const double expected[4][4] = {
        {contract.voxel_size, 0.0, 0.0, contract.origin_x},
        {0.0, contract.voxel_size, 0.0, contract.origin_y},
        {0.0, 0.0, contract.voxel_size, contract.origin_z},
        {0.0, 0.0, 0.0, 1.0},
    };
    for (Json::ArrayIndex row = 0; row < 4; ++row) {
        if (!matrix[row].isArray() || matrix[row].size() != 4) {
            throw std::runtime_error("metadata index_to_world_matrix must be 4x4: " + metadata_path.string());
        }
        for (Json::ArrayIndex col = 0; col < 4; ++col) {
            if (std::abs(matrix[row][col].asDouble() - expected[row][col]) > 1e-12) {
                throw std::runtime_error(
                    "metadata index_to_world_matrix does not match origin/voxel_size: " +
                    metadata_path.string());
            }
        }
    }

    contract.transform = initial_vdb_builder::CoordinateTransform(
        contract.origin_x,
        contract.origin_y,
        contract.origin_z,
        contract.voxel_size);
    return contract;
}

PointXYZ alignToTargetVdbVoxelCenter(
    const PointXYZ& point,
    const TargetCoordinateContract& contract) {
    const openvdb::Coord voxel = contract.transform.worldToVoxel(point.x, point.y, point.z);
    const openvdb::Vec3d world = contract.transform.voxelToWorld(voxel);
    return {world.x(), world.y(), world.z(),
            point.rgb_r, point.rgb_g, point.rgb_b, point.has_rgb};
}

bool isFinite(const PointXYZ& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

PointXYZ applyWorldPointCorrection(const PointXYZ& point, const Config& config) {
    return {point.x + config.world_x_offset_m,
            point.y + config.world_y_offset_m,
            point.z + config.world_z_offset_m,
            point.rgb_r, point.rgb_g, point.rgb_b, point.has_rgb};
}

Pose3D odomToPose(const nav_msgs::Odometry& odom) {
    const auto& pose_msg = odom.pose.pose;
    const double x = pose_msg.orientation.x;
    const double y = pose_msg.orientation.y;
    const double z = pose_msg.orientation.z;
    const double w = pose_msg.orientation.w;

    Pose3D pose;
    pose.rotation = {
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y),
    };
    pose.translation = {
        pose_msg.position.x,
        pose_msg.position.y,
        pose_msg.position.z,
    };
    return pose;
}

Pose3D transformToPose(const geometry_msgs::TransformStamped& transform) {
    const auto& transform_msg = transform.transform;
    const double x = transform_msg.rotation.x;
    const double y = transform_msg.rotation.y;
    const double z = transform_msg.rotation.z;
    const double w = transform_msg.rotation.w;

    Pose3D pose;
    pose.rotation = {
        1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
        2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
        2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y),
    };
    pose.translation = {
        transform_msg.translation.x,
        transform_msg.translation.y,
        transform_msg.translation.z,
    };
    return pose;
}

Pose3D composePose(const Pose3D& lhs, const Pose3D& rhs) {
    Pose3D result;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            result.rotation[static_cast<std::size_t>(row * 3 + col)] =
                lhs.rotation[static_cast<std::size_t>(row * 3 + 0)] *
                    rhs.rotation[static_cast<std::size_t>(0 * 3 + col)] +
                lhs.rotation[static_cast<std::size_t>(row * 3 + 1)] *
                    rhs.rotation[static_cast<std::size_t>(1 * 3 + col)] +
                lhs.rotation[static_cast<std::size_t>(row * 3 + 2)] *
                    rhs.rotation[static_cast<std::size_t>(2 * 3 + col)];
        }
    }
    result.translation = lhs.transformPoint(rhs.translation);
    return result;
}

Pose3D poseFromRotationTranslation(const Eigen::Matrix3d& rotation, const PointXYZ& translation) {
    Pose3D pose;
    pose.rotation = {
        rotation(0, 0), rotation(0, 1), rotation(0, 2),
        rotation(1, 0), rotation(1, 1), rotation(1, 2),
        rotation(2, 0), rotation(2, 1), rotation(2, 2),
    };
    pose.translation = translation;
    return pose;
}

std::optional<Pose3D> loadFixedTransform(
    const std::string& bag_path,
    const std::string& parent_frame,
    const std::string& child_frame) {
    if (parent_frame.empty() || child_frame.empty()) return std::nullopt;
    if (parent_frame == child_frame) return Pose3D::identity();

    rosbag::Bag bag;
    bag.open(bag_path, rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{"/tf_static", "/tf"}));
    for (const rosbag::MessageInstance& msg : view) {
        tf2_msgs::TFMessage::ConstPtr tf_msg = msg.instantiate<tf2_msgs::TFMessage>();
        if (!tf_msg) continue;
        for (const geometry_msgs::TransformStamped& transform : tf_msg->transforms) {
            if (transform.header.frame_id == parent_frame && transform.child_frame_id == child_frame) {
                bag.close();
                return transformToPose(transform);
            }
        }
    }
    bag.close();
    return std::nullopt;
}

Pose3D resolveSensorExtrinsic(
    const Config& config,
    const std::string& odom_child_frame,
    const std::string& cloud_frame,
    RunStatistics& stats) {
    stats.cloud_frame = cloud_frame;
    stats.world_z_offset_applied_m = config.world_z_offset_m;

    std::optional<Pose3D> sensor_extrinsic = loadFixedTransform(
        config.bag_path,
        odom_child_frame,
        cloud_frame);
    if (!sensor_extrinsic.has_value()) {
        throw std::runtime_error(
            "missing fixed TF from odometry child frame '" + odom_child_frame
            + "' to cloud frame '" + cloud_frame + "'");
    }

    stats.sensor_extrinsic_found = true;
    stats.sensor_extrinsic_translation = sensor_extrinsic->translation;
    stats.sensor_extrinsic_rotation = sensor_extrinsic->rotation;
    return *sensor_extrinsic;
}

std::vector<OdomPose> loadOdometry(const Config& config, RunStatistics& stats) {
    rosbag::Bag bag;
    bag.open(config.bag_path, rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{config.odom_topic}));

    std::vector<OdomPose> odoms;
    odoms.reserve(view.size());
    for (const rosbag::MessageInstance& msg : view) {
        nav_msgs::Odometry::ConstPtr odom = msg.instantiate<nav_msgs::Odometry>();
        if (!odom) continue;

        OdomPose pose;
        pose.stamp = odom->header.stamp.toSec();
        if (pose.stamp <= 0.0) pose.stamp = msg.getTime().toSec();
        pose.pose = odomToPose(*odom);
        pose.child_frame_id = odom->child_frame_id;
        if (stats.odom_child_frame.empty()) {
            stats.odom_child_frame = pose.child_frame_id;
        }
        odoms.push_back(pose);
    }
    bag.close();

    std::sort(odoms.begin(), odoms.end(), [](const OdomPose& lhs, const OdomPose& rhs) {
        return lhs.stamp < rhs.stamp;
    });
    stats.odometry_count = odoms.size();
    if (!odoms.empty()) {
        stats.bag_start_time = odoms.front().stamp + config.start_offset_s;
        stats.bag_stop_time = stats.bag_start_time + config.duration_s;
        for (const OdomPose& odom : odoms) {
            if (odom.stamp >= stats.bag_start_time && odom.stamp <= stats.bag_stop_time) {
                ++stats.odometry_count_in_window;
            }
        }
    }
    return odoms;
}

void refreshOdometryWindowStats(
    const Config& config,
    const std::vector<OdomPose>& odoms,
    RunStatistics& stats) {
    stats.odometry_count_in_window = 0;
    if (odoms.empty()) return;
    stats.bag_start_time = odoms.front().stamp + config.start_offset_s;
    stats.bag_stop_time = stats.bag_start_time + config.duration_s;
    for (const OdomPose& odom : odoms) {
        if (odom.stamp >= stats.bag_start_time && odom.stamp <= stats.bag_stop_time) {
            ++stats.odometry_count_in_window;
        }
    }
}

const OdomPose& firstProcessingOdom(
    const std::vector<OdomPose>& odoms,
    const RunStatistics& stats) {
    const auto found = std::lower_bound(
        odoms.begin(), odoms.end(), stats.bag_start_time,
        [](const OdomPose& odom, double timestamp) {
            return odom.stamp < timestamp;
        });
    if (found == odoms.end() || found->stamp > stats.bag_stop_time) {
        throw std::runtime_error(
            "no odometry is available inside the configured processing interval");
    }
    return *found;
}

double automaticInitialPriorRadius(
    const Config& config,
    const std::vector<OdomPose>& odoms,
    const RunStatistics& stats,
    const OdomPose& center) {
    double radius = config.surrounding_radius_m + config.prior_crop_margin_m;
    for (const OdomPose& odom : odoms) {
        if (odom.stamp < stats.bag_start_time || odom.stamp > stats.bag_stop_time) continue;
        const double dx = odom.pose.translation.x - center.pose.translation.x;
        const double dy = odom.pose.translation.y - center.pose.translation.y;
        radius = std::max(
            radius,
            std::hypot(dx, dy) + config.surrounding_radius_m +
                config.prior_crop_margin_m);
    }
    return radius;
}

bool findNearestOdom(
    const std::vector<OdomPose>& odoms,
    double stamp,
    double max_time_diff,
    OdomPose& result,
    double& actual_time_diff) {
    if (odoms.empty()) {
        actual_time_diff = std::numeric_limits<double>::infinity();
        return false;
    }

    auto lower = std::lower_bound(
        odoms.begin(),
        odoms.end(),
        stamp,
        [](const OdomPose& odom, double value) { return odom.stamp < value; });

    auto best = odoms.end();
    double best_diff = std::numeric_limits<double>::infinity();
    if (lower != odoms.end()) {
        best = lower;
        best_diff = std::abs(lower->stamp - stamp);
    }
    if (lower != odoms.begin()) {
        auto previous = lower - 1;
        const double diff = std::abs(previous->stamp - stamp);
        if (diff < best_diff) {
            best = previous;
            best_diff = diff;
        }
    }

    actual_time_diff = best_diff;
    if (best == odoms.end() || best_diff > max_time_diff) {
        return false;
    }
    result = *best;
    return true;
}

Eigen::Matrix3d poseRotationMatrix(const Pose3D& pose) {
    Eigen::Matrix3d rotation;
    rotation << pose.rotation[0], pose.rotation[1], pose.rotation[2],
                pose.rotation[3], pose.rotation[4], pose.rotation[5],
                pose.rotation[6], pose.rotation[7], pose.rotation[8];
    return rotation;
}

bool findInterpolatedOdom(
    const std::vector<OdomPose>& odoms,
    double stamp,
    double max_time_diff,
    OdomPose& result,
    double& actual_time_diff) {
    if (odoms.empty()) {
        actual_time_diff = std::numeric_limits<double>::infinity();
        return false;
    }

    auto lower = std::lower_bound(
        odoms.begin(),
        odoms.end(),
        stamp,
        [](const OdomPose& odom, double value) { return odom.stamp < value; });

    if (lower == odoms.begin()) {
        actual_time_diff = std::abs(lower->stamp - stamp);
        if (actual_time_diff > max_time_diff) return false;
        result = *lower;
        return true;
    }
    if (lower == odoms.end()) {
        const OdomPose& last = odoms.back();
        actual_time_diff = std::abs(last.stamp - stamp);
        if (actual_time_diff > max_time_diff) return false;
        result = last;
        return true;
    }

    const OdomPose& after = *lower;
    const OdomPose& before = *(lower - 1);
    actual_time_diff = std::min(std::abs(before.stamp - stamp), std::abs(after.stamp - stamp));
    if (actual_time_diff > max_time_diff) {
        return false;
    }

    const double span = after.stamp - before.stamp;
    const double alpha = span > 1e-9 ? clampDouble((stamp - before.stamp) / span, 0.0, 1.0) : 0.0;

    const PointXYZ translation{
        before.pose.translation.x * (1.0 - alpha) + after.pose.translation.x * alpha,
        before.pose.translation.y * (1.0 - alpha) + after.pose.translation.y * alpha,
        before.pose.translation.z * (1.0 - alpha) + after.pose.translation.z * alpha,
    };

    Eigen::Quaterniond q_before(poseRotationMatrix(before.pose));
    Eigen::Quaterniond q_after(poseRotationMatrix(after.pose));
    q_before.normalize();
    q_after.normalize();
    const Eigen::Matrix3d rotation = q_before.slerp(alpha, q_after).normalized().toRotationMatrix();

    result.stamp = stamp;
    result.pose = poseFromRotationTranslation(rotation, translation);
    result.child_frame_id = before.child_frame_id.empty() ? after.child_frame_id : before.child_frame_id;
    return true;
}

CropBounds buildCropBounds(const std::vector<OdomPose>& odoms, const Config& config, const RunStatistics& stats) {
    CropBounds bounds;
    for (const OdomPose& odom : odoms) {
        if (odom.stamp < stats.bag_start_time || odom.stamp > stats.bag_stop_time) continue;
        const PointXYZ p = applyWorldPointCorrection(odom.pose.translation, config);
        if (!bounds.valid) {
            bounds.min = p;
            bounds.max = p;
            bounds.valid = true;
            continue;
        }
        bounds.min.x = std::min(bounds.min.x, p.x);
        bounds.min.y = std::min(bounds.min.y, p.y);
        bounds.min.z = std::min(bounds.min.z, p.z);
        bounds.max.x = std::max(bounds.max.x, p.x);
        bounds.max.y = std::max(bounds.max.y, p.y);
        bounds.max.z = std::max(bounds.max.z, p.z);
    }
    if (!bounds.valid) return bounds;

    bounds.min.x -= config.prior_crop_margin_m;
    bounds.min.y -= config.prior_crop_margin_m;
    bounds.min.z -= config.prior_crop_height_margin_m;
    bounds.max.x += config.prior_crop_margin_m;
    bounds.max.y += config.prior_crop_margin_m;
    bounds.max.z += config.prior_crop_height_margin_m;
    return bounds;
}

bool insideBounds(const PointXYZ& point, const CropBounds& bounds) {
    if (!bounds.valid) return true;
    return point.x >= bounds.min.x && point.x <= bounds.max.x
        && point.y >= bounds.min.y && point.y <= bounds.max.y
        && point.z >= bounds.min.z && point.z <= bounds.max.z;
}

std::string readHeaderLine(std::ifstream& input) {
    std::string line;
    std::getline(input, line);
    if (!input) throw std::runtime_error("unexpected EOF while reading PLY header");
    if (!line.empty() && line.back() == '\r') line.pop_back();
    return line;
}

std::vector<PointXYZ> readBinaryPlyXYZWithCounters(
    const std::string& path,
    const CropBounds& crop_bounds,
    std::size_t& points_read,
    std::size_t& points_used,
    const std::string& label) {
    std::ifstream input(path, std::ios::binary);
    if (!input) throw std::runtime_error("failed to open " + label + " PLY: " + path);

    std::string line = readHeaderLine(input);
    if (line != "ply") throw std::runtime_error(label + " PLY is missing ply magic");

    bool binary_little_endian = false;
    std::size_t vertex_count = 0;
    std::vector<std::string> properties;
    std::size_t vertex_stride = 0;
    bool first_three_float = true;
    const auto scalarSize = [](const std::string& type) -> std::size_t {
        if (type == "char" || type == "uchar" || type == "int8" || type == "uint8") return 1;
        if (type == "short" || type == "ushort" || type == "int16" || type == "uint16") return 2;
        if (type == "int" || type == "uint" || type == "float" ||
            type == "int32" || type == "uint32" || type == "float32") return 4;
        if (type == "double" || type == "float64") return 8;
        return 0;
    };
    bool in_vertex = false;
    while (true) {
        line = readHeaderLine(input);
        if (line == "format binary_little_endian 1.0") {
            binary_little_endian = true;
        } else if (line.rfind("element ", 0) == 0) {
            in_vertex = false;
            std::istringstream iss(line);
            std::string element_keyword;
            std::string element_name;
            iss >> element_keyword >> element_name;
            if (element_name == "vertex") {
                iss >> vertex_count;
                in_vertex = true;
            }
        } else if (line.rfind("property ", 0) == 0 && in_vertex) {
            std::istringstream iss(line);
            std::string property_keyword;
            std::string property_type;
            std::string property_name;
            iss >> property_keyword >> property_type >> property_name;
            if (property_type == "list") {
                throw std::runtime_error("list vertex properties are not supported in " + label + " PLY");
            }
            const std::size_t property_size = scalarSize(property_type);
            if (property_size == 0) {
                throw std::runtime_error("unsupported vertex property type in " + label + " PLY: " + property_type);
            }
            if (properties.size() < 3 && property_type != "float" && property_type != "float32") {
                first_three_float = false;
            }
            properties.push_back(property_name);
            vertex_stride += property_size;
        } else if (line == "end_header") {
            break;
        }
    }
    if (!binary_little_endian) {
        throw std::runtime_error("only binary_little_endian PLY is supported");
    }
    if (vertex_count == 0) throw std::runtime_error(label + " PLY has no vertices");
    if (properties.size() < 3 || !first_three_float ||
        properties[0] != "x" || properties[1] != "y" || properties[2] != "z") {
        throw std::runtime_error(label + " PLY must begin with float x/y/z properties");
    }

    std::vector<PointXYZ> points;
    points.reserve(std::min<std::size_t>(vertex_count, 8'000'000));
    std::vector<char> record(vertex_stride);
    for (std::size_t i = 0; i < vertex_count; ++i) {
        input.read(record.data(), static_cast<std::streamsize>(record.size()));
        if (!input) throw std::runtime_error("failed while reading prior PLY vertices");
        float xyz[3];
        std::memcpy(&xyz[0], record.data(), sizeof(float));
        std::memcpy(&xyz[1], record.data() + sizeof(float), sizeof(float));
        std::memcpy(&xyz[2], record.data() + 2 * sizeof(float), sizeof(float));
        PointXYZ point{xyz[0], xyz[1], xyz[2]};
        ++points_read;
        if (!isFinite(point)) continue;
        if (!insideBounds(point, crop_bounds)) continue;
        points.push_back(point);
    }
    points_used = points.size();
    return points;
}

std::vector<PointXYZ> readBinaryPlyXYZ(
    const std::string& path,
    const CropBounds& crop_bounds,
    RunStatistics& stats) {
    return readBinaryPlyXYZWithCounters(
        path,
        crop_bounds,
        stats.prior_points_read,
        stats.prior_points_used,
        "prior");
}

int floorDiv(int value, int divisor) {
    int quotient = value / divisor;
    const int remainder = value % divisor;
    if (remainder != 0 && ((remainder > 0) != (divisor > 0))) {
        --quotient;
    }
    return quotient;
}

GridIndex gridCellForVoxel(
    const openvdb::Coord& voxel,
    int cell_voxels,
    HeightAxis axis) {
    switch (axis) {
    case HeightAxis::X:
    case HeightAxis::NegativeX:
        return {floorDiv(voxel.y(), cell_voxels), floorDiv(voxel.z(), cell_voxels)};
    case HeightAxis::Y:
    case HeightAxis::NegativeY:
        return {floorDiv(voxel.x(), cell_voxels), floorDiv(voxel.z(), cell_voxels)};
    case HeightAxis::NegativeZ:
    case HeightAxis::Z:
    default:
        return {floorDiv(voxel.x(), cell_voxels), floorDiv(voxel.y(), cell_voxels)};
    }
}

struct PriorAlignmentCellStats {
    std::size_t count{0};
    double min_z{std::numeric_limits<double>::infinity()};
    double max_z{-std::numeric_limits<double>::infinity()};
    double sum_z{0.0};

    double meanZ() const {
        return count == 0U ? 0.0 : sum_z / static_cast<double>(count);
    }
};

struct AlignmentCheckResult {
    bool run{false};
    bool passed{false};
    std::size_t sampled_points{0};
    std::size_t matched_points{0};
    double matched_ratio{0.0};
    double median_dz_m{0.0};
    double abs_median_dz_m{0.0};
    double p05_dz_m{0.0};
    double p95_dz_m{0.0};
    double below_prior_min_ratio{0.0};
    double above_prior_max_ratio{0.0};
};

VoxelIndex pointToVoxel(const PointXYZ& point, double leaf_size) {
    return {
        static_cast<int>(std::floor(point.x / leaf_size)),
        static_cast<int>(std::floor(point.y / leaf_size)),
        static_cast<int>(std::floor(point.z / leaf_size)),
    };
}

double activePriorDedupeLeafSize(const Config& config) {
    return config.target_voxel_size;
}

void appendUniqueActivePriorPoint(
    std::vector<PointXYZ>& active_prior,
    std::unordered_map<VoxelIndex, std::size_t, VoxelIndexHash>& active_voxels,
    const PointXYZ& point,
    double leaf_size) {
    if (!isFinite(point)) return;
    const VoxelIndex key = pointToVoxel(point, leaf_size);
    if (active_voxels.count(key) > 0U) return;
    active_voxels[key] = active_prior.size();
    active_prior.push_back(point);
}

std::vector<PointXYZ> applyOfflineBackendUpdateToActivePrior(
    const std::vector<PointXYZ>& active_prior,
    const TerrainChangeBatch& batch,
    const Config& config) {
    std::vector<char> removed(active_prior.size(), 0);
    for (const OldPointKey& key : batch.remove_keys) {
        if (key.keyframe_id != 0 || key.cloud_type != CloudType::Full) continue;
        if (key.point_index >= active_prior.size()) continue;
        removed[key.point_index] = 1;
    }

    const double dedupe_leaf = activePriorDedupeLeafSize(config);
    std::unordered_map<VoxelIndex, std::size_t, VoxelIndexHash> active_voxels;
    active_voxels.reserve(active_prior.size() + batch.added_points.size());

    std::vector<PointXYZ> refreshed;
    refreshed.reserve(active_prior.size() + batch.added_points.size());
    for (std::size_t i = 0; i < active_prior.size(); ++i) {
        if (removed[i] != 0) continue;
        appendUniqueActivePriorPoint(refreshed, active_voxels, active_prior[i], dedupe_leaf);
    }
    for (const PointXYZ& point : batch.added_points) {
        appendUniqueActivePriorPoint(refreshed, active_voxels, point, dedupe_leaf);
    }
    return refreshed;
}

bool hasField(const sensor_msgs::PointCloud2& msg, const std::string& field_name) {
    for (const auto& field : msg.fields) {
        if (field.name == field_name) return true;
    }
    return false;
}

bool isExcludedIntensity(double intensity, const std::vector<double>& excluded_values) {
    constexpr double kIntensityTolerance = 1e-3;
    for (const double value : excluded_values) {
        if (std::abs(intensity - value) <= kIntensityTolerance) {
            return true;
        }
    }
    return false;
}

std::optional<std::uint32_t> floatFieldOffset(
    const sensor_msgs::PointCloud2& msg,
    const std::string& field_name) {
    for (const auto& field : msg.fields) {
        if (field.name != field_name) continue;
        if (field.datatype != sensor_msgs::PointField::FLOAT32 || field.count < 1U) {
            throw std::runtime_error("point cloud field '" + field_name + "' is not FLOAT32");
        }
        return field.offset;
    }
    return std::nullopt;
}

float readFloat32(const sensor_msgs::PointCloud2& msg, std::size_t point_offset, std::uint32_t field_offset) {
    const std::size_t offset = point_offset + field_offset;
    if (offset + sizeof(float) > msg.data.size()) {
        throw std::runtime_error("PointCloud2 data buffer is shorter than declared point fields");
    }
    float value = 0.0F;
    if (msg.is_bigendian) {
        std::uint8_t bytes[sizeof(float)] = {
            msg.data[offset + 3U],
            msg.data[offset + 2U],
            msg.data[offset + 1U],
            msg.data[offset + 0U],
        };
        std::memcpy(&value, bytes, sizeof(float));
    } else {
        std::memcpy(&value, msg.data.data() + offset, sizeof(float));
    }
    return value;
}

std::uint32_t readUint32Bits(
    const sensor_msgs::PointCloud2& msg,
    std::size_t point_offset,
    std::uint32_t field_offset) {
    const std::size_t offset = point_offset + field_offset;
    if (offset + sizeof(std::uint32_t) > msg.data.size()) {
        throw std::runtime_error("PointCloud2 data buffer is shorter than declared rgb field");
    }
    std::uint8_t bytes[4];
    if (msg.is_bigendian) {
        bytes[0] = msg.data[offset + 3U];
        bytes[1] = msg.data[offset + 2U];
        bytes[2] = msg.data[offset + 1U];
        bytes[3] = msg.data[offset + 0U];
    } else {
        std::memcpy(bytes, msg.data.data() + offset, sizeof(bytes));
    }
    std::uint32_t value = 0;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

double resolvePointStampSeconds(double cloud_stamp, double point_time_seconds) {
    if (!std::isfinite(point_time_seconds)) return cloud_stamp;
    if (point_time_seconds > 0.0 && std::abs(point_time_seconds - cloud_stamp) < 10.0) {
        return point_time_seconds;
    }
    return cloud_stamp + point_time_seconds;
}

struct TransformCacheEntry {
    Pose3D map_to_cloud;
    double time_diff{0.0};
};

std::vector<PointXYZ> cloudToMotionCompensatedWorldPoints(
    const sensor_msgs::PointCloud2& cloud_msg,
    double cloud_stamp,
    const Config& config,
    const std::vector<OdomPose>& odoms,
    const Pose3D& sensor_extrinsic,
    RunStatistics& stats,
    std::vector<PointXYZ>* add_observation_points = nullptr) {
    const std::optional<std::uint32_t> x_offset = floatFieldOffset(cloud_msg, "x");
    const std::optional<std::uint32_t> y_offset = floatFieldOffset(cloud_msg, "y");
    const std::optional<std::uint32_t> z_offset = floatFieldOffset(cloud_msg, "z");
    if (!x_offset.has_value() || !y_offset.has_value() || !z_offset.has_value()) {
        throw std::runtime_error("point cloud topic is missing x/y/z fields");
    }

    const bool filter_intensity = !config.excluded_intensity_values.empty();
    const std::optional<std::uint32_t> intensity_offset = floatFieldOffset(cloud_msg, "intensity");
    if (filter_intensity && !intensity_offset.has_value()) {
        throw std::runtime_error("point cloud topic is missing intensity field required by --exclude_intensity_values");
    }

    const std::optional<std::uint32_t> time_offset = floatFieldOffset(cloud_msg, "time");
    const std::optional<std::uint32_t> rgb_offset = floatFieldOffset(cloud_msg, "rgb");
    if (time_offset.has_value()) {
        stats.point_time_field_found = true;
    }

    std::vector<PointXYZ> points;
    points.reserve(static_cast<std::size_t>(cloud_msg.width) * cloud_msg.height);

    std::unordered_map<VoxelIndex, PointXYZ, VoxelIndexHash> downsampled;
    if (config.keyframe_leaf_size_m > 0.0) {
        downsampled.reserve(static_cast<std::size_t>(cloud_msg.width) * cloud_msg.height / 2U + 1U);
    }
    std::unordered_map<VoxelIndex, PointXYZ, VoxelIndexHash> add_observation_downsampled;
    if (add_observation_points != nullptr
        && config.add_observation_leaf_size_m > 0.0) {
        add_observation_downsampled.reserve(
            static_cast<std::size_t>(cloud_msg.width) * cloud_msg.height + 1U);
    }
    if (add_observation_points != nullptr) {
        add_observation_points->clear();
    }

    std::unordered_map<std::int64_t, TransformCacheEntry> transform_cache;
    transform_cache.reserve(256U);

    const double min_range_sq = config.min_range_m * config.min_range_m;
    const double max_range_sq = config.max_range_m * config.max_range_m;

    for (std::uint32_t row = 0; row < cloud_msg.height; ++row) {
        const std::size_t row_offset = static_cast<std::size_t>(row) * cloud_msg.row_step;
        for (std::uint32_t col = 0; col < cloud_msg.width; ++col) {
            const std::size_t point_offset =
                row_offset + static_cast<std::size_t>(col) * cloud_msg.point_step;
            ++stats.raw_points_seen;

            if (filter_intensity) {
                const double intensity = readFloat32(cloud_msg, point_offset, *intensity_offset);
                if (isExcludedIntensity(intensity, config.excluded_intensity_values)) {
                    ++stats.raw_points_intensity_filtered;
                    continue;
                }
            }

            PointXYZ local_point{
                readFloat32(cloud_msg, point_offset, *x_offset),
                readFloat32(cloud_msg, point_offset, *y_offset),
                readFloat32(cloud_msg, point_offset, *z_offset),
            };
            if (rgb_offset.has_value()) {
                const std::uint32_t packed =
                    readUint32Bits(cloud_msg, point_offset, *rgb_offset);
                local_point.rgb_r = static_cast<std::uint8_t>((packed >> 16U) & 0xFFU);
                local_point.rgb_g = static_cast<std::uint8_t>((packed >> 8U) & 0xFFU);
                local_point.rgb_b = static_cast<std::uint8_t>(packed & 0xFFU);
                local_point.has_rgb = true;
            }
            if (!isFinite(local_point)) continue;

            const double range_sq =
                local_point.x * local_point.x
                + local_point.y * local_point.y
                + local_point.z * local_point.z;
            if (range_sq < min_range_sq || range_sq > max_range_sq) continue;
            ++stats.raw_points_range_filtered;

            double point_stamp = cloud_stamp;
            if (time_offset.has_value()) {
                point_stamp = resolvePointStampSeconds(
                    cloud_stamp,
                    readFloat32(cloud_msg, point_offset, *time_offset));
            }

            const auto stamp_key = static_cast<std::int64_t>(std::llround(point_stamp * 1000.0));
            auto cache_it = transform_cache.find(stamp_key);
            if (cache_it == transform_cache.end()) {
                OdomPose interpolated_odom;
                double time_diff = 0.0;
                if (!findInterpolatedOdom(
                        odoms,
                        point_stamp,
                        config.max_time_diff_s,
                        interpolated_odom,
                        time_diff)) {
                    ++stats.raw_points_motion_compensation_filtered;
                    continue;
                }
                TransformCacheEntry entry;
                entry.map_to_cloud = composePose(interpolated_odom.pose, sensor_extrinsic);
                entry.time_diff = time_diff;
                cache_it = transform_cache.emplace(stamp_key, entry).first;
            }
            stats.max_motion_compensation_time_diff_s = std::max(
                stats.max_motion_compensation_time_diff_s,
                cache_it->second.time_diff);

            const PointXYZ world_point = applyWorldPointCorrection(
                cache_it->second.map_to_cloud.transformPoint(local_point),
                config);
            if (!isFinite(world_point)) continue;

            if (config.keyframe_leaf_size_m > 0.0) {
                const VoxelIndex key = pointToVoxel(world_point, config.keyframe_leaf_size_m);
                downsampled.emplace(key, world_point);
            } else {
                points.push_back(world_point);
            }
            if (add_observation_points != nullptr) {
                if (config.add_observation_leaf_size_m > 0.0) {
                    const VoxelIndex add_key = pointToVoxel(
                        world_point,
                        config.add_observation_leaf_size_m);
                    add_observation_downsampled.emplace(add_key, world_point);
                } else {
                    add_observation_points->push_back(world_point);
                }
            }
        }
    }

    if (config.keyframe_leaf_size_m > 0.0) {
        points.reserve(downsampled.size());
        for (const auto& item : downsampled) points.push_back(item.second);
    }
    if (add_observation_points != nullptr
        && config.add_observation_leaf_size_m > 0.0) {
        add_observation_points->reserve(add_observation_downsampled.size());
        for (const auto& item : add_observation_downsampled) {
            add_observation_points->push_back(item.second);
        }
    }
    stats.keyframe_points_kept += points.size();
    if (add_observation_points != nullptr) {
        stats.add_observation_points_kept += add_observation_points->size();
    }
    return points;
}

int alignmentCellVoxelSpan(
    const TargetCoordinateContract& contract,
    double grid_resolution_m) {
    return std::max(1, static_cast<int>(std::llround(grid_resolution_m / contract.voxel_size)));
}

GridIndex alignmentCellForPoint(
    const PointXYZ& point,
    const TargetCoordinateContract& contract,
    int cell_voxels) {
    const openvdb::Coord voxel = contract.transform.worldToVoxel(point.x, point.y, point.z);
    return gridCellForVoxel(voxel, cell_voxels, HeightAxis::Z);
}

std::unordered_map<GridIndex, PriorAlignmentCellStats, GridIndexHash> buildPriorAlignmentIndex(
    const std::vector<PointXYZ>& prior_points,
    const TargetCoordinateContract& contract,
    int cell_voxels) {
    std::unordered_map<GridIndex, PriorAlignmentCellStats, GridIndexHash> cells;
    cells.reserve(prior_points.size() / 8U + 1U);
    for (const PointXYZ& prior_point : prior_points) {
        if (!isFinite(prior_point)) continue;
        const PointXYZ aligned_point = alignToTargetVdbVoxelCenter(prior_point, contract);
        const GridIndex cell = alignmentCellForPoint(aligned_point, contract, cell_voxels);
        PriorAlignmentCellStats& stats = cells[cell];
        ++stats.count;
        stats.min_z = std::min(stats.min_z, aligned_point.z);
        stats.max_z = std::max(stats.max_z, aligned_point.z);
        stats.sum_z += aligned_point.z;
    }
    return cells;
}

AlignmentCheckResult runPriorAlignmentCheck(
    const Config& config,
    const std::vector<OdomPose>& odoms,
    const std::vector<PointXYZ>& prior_points,
    const TargetCoordinateContract& contract,
    const RunStatistics& base_stats) {
    AlignmentCheckResult result;
    result.run = true;

    const int cell_voxels = alignmentCellVoxelSpan(
        contract,
        config.alignment_check_grid_resolution_m);
    const auto prior_cells = buildPriorAlignmentIndex(prior_points, contract, cell_voxels);
    if (prior_cells.empty()) {
        return result;
    }

    RunStatistics scratch_stats = base_stats;
    scratch_stats.raw_points_seen = 0U;
    scratch_stats.raw_points_intensity_filtered = 0U;
    scratch_stats.raw_points_range_filtered = 0U;
    scratch_stats.raw_points_motion_compensation_filtered = 0U;
    scratch_stats.keyframe_points_kept = 0U;
    scratch_stats.cloud_messages_read = 0U;
    scratch_stats.cloud_messages_in_window = 0U;
    scratch_stats.max_motion_compensation_time_diff_s = 0.0;

    rosbag::Bag bag;
    bag.open(config.bag_path, rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{config.cloud_topic}));

    std::optional<Pose3D> sensor_extrinsic;
    std::vector<double> dz_values;
    dz_values.reserve(200'000U);
    std::size_t below_prior_min_count = 0U;
    std::size_t above_prior_max_count = 0U;
    std::size_t cloud_index = 0U;

    const double check_stop_time = std::min(
        base_stats.bag_stop_time,
        base_stats.bag_start_time + config.alignment_check_duration_s);
    for (const rosbag::MessageInstance& msg : view) {
        sensor_msgs::PointCloud2::ConstPtr cloud_msg = msg.instantiate<sensor_msgs::PointCloud2>();
        if (!cloud_msg) continue;
        ++scratch_stats.cloud_messages_read;

        double cloud_stamp = cloud_msg->header.stamp.toSec();
        if (cloud_stamp <= 0.0) cloud_stamp = msg.getTime().toSec();
        if (cloud_stamp < base_stats.bag_start_time) continue;
        if (cloud_stamp > check_stop_time) break;
        ++scratch_stats.cloud_messages_in_window;
        if ((cloud_index++ % static_cast<std::size_t>(config.alignment_check_cloud_stride)) != 0U) {
            continue;
        }

        OdomPose odom;
        double time_diff = 0.0;
        if (!findNearestOdom(odoms, cloud_stamp, config.max_time_diff_s, odom, time_diff)) {
            continue;
        }
        if (!sensor_extrinsic.has_value()) {
            sensor_extrinsic = resolveSensorExtrinsic(
                config,
                odom.child_frame_id,
                cloud_msg->header.frame_id,
                scratch_stats);
        }

        std::vector<PointXYZ> world_points = cloudToMotionCompensatedWorldPoints(
            *cloud_msg,
            cloud_stamp,
            config,
            odoms,
            *sensor_extrinsic,
            scratch_stats);
        for (const PointXYZ& world_point : world_points) {
            if (!isFinite(world_point)) continue;
            const PointXYZ aligned_point = alignToTargetVdbVoxelCenter(world_point, contract);
            ++result.sampled_points;
            const GridIndex cell = alignmentCellForPoint(aligned_point, contract, cell_voxels);
            const auto prior_it = prior_cells.find(cell);
            if (prior_it == prior_cells.end() || prior_it->second.count == 0U) continue;

            ++result.matched_points;
            const PriorAlignmentCellStats& prior_stats = prior_it->second;
            const double dz = aligned_point.z - prior_stats.meanZ();
            dz_values.push_back(dz);
            if (aligned_point.z < prior_stats.min_z - config.alignment_check_max_abs_median_dz_m) {
                ++below_prior_min_count;
            }
            if (aligned_point.z > prior_stats.max_z + config.alignment_check_max_abs_median_dz_m) {
                ++above_prior_max_count;
            }
        }
    }
    bag.close();

    if (result.sampled_points > 0U) {
        result.matched_ratio =
            static_cast<double>(result.matched_points) / static_cast<double>(result.sampled_points);
    }
    if (!dz_values.empty()) {
        result.median_dz_m = median(dz_values);
        result.abs_median_dz_m = std::abs(result.median_dz_m);
        result.p05_dz_m = percentile(dz_values, 5.0);
        result.p95_dz_m = percentile(dz_values, 95.0);
    }
    if (result.matched_points > 0U) {
        result.below_prior_min_ratio =
            static_cast<double>(below_prior_min_count) / static_cast<double>(result.matched_points);
        result.above_prior_max_ratio =
            static_cast<double>(above_prior_max_count) / static_cast<double>(result.matched_points);
    }
    result.passed =
        result.matched_points >= config.alignment_check_min_matched_points
        && result.abs_median_dz_m <= config.alignment_check_max_abs_median_dz_m
        && result.below_prior_min_ratio <= config.alignment_check_max_below_prior_min_ratio
        && result.above_prior_max_ratio <= config.alignment_check_max_above_prior_max_ratio;
    return result;
}

void storeAlignmentCheckResult(
    const AlignmentCheckResult& result,
    RunStatistics& stats) {
    stats.alignment_check_run = result.run;
    stats.alignment_check_passed = result.passed;
    stats.alignment_sampled_points = result.sampled_points;
    stats.alignment_matched_points = result.matched_points;
    stats.alignment_matched_ratio = result.matched_ratio;
    stats.alignment_median_dz_m = result.median_dz_m;
    stats.alignment_abs_median_dz_m = result.abs_median_dz_m;
    stats.alignment_p05_dz_m = result.p05_dz_m;
    stats.alignment_p95_dz_m = result.p95_dz_m;
    stats.alignment_below_prior_min_ratio = result.below_prior_min_ratio;
    stats.alignment_above_prior_max_ratio = result.above_prior_max_ratio;
}

std::vector<TerrainChangeBatch> processBag(
    const Config& config,
    const std::vector<OdomPose>& odoms,
    const std::vector<PointXYZ>& prior_points,
    RunStatistics& stats,
    BackendAutoUpdateSession* backend_session) {
    TerrainChangeParameters detector_parameters = config.detector_parameters;
    std::ofstream roi_debug_output;
    if (config.debug_roi_enabled) {
        fs::create_directories(config.output_dir);
        roi_debug_output.open(fs::path(config.output_dir) / "debug_roi_updates.jsonl");
        if (!roi_debug_output) {
            throw std::runtime_error("failed to open debug_roi_updates.jsonl for writing");
        }
        roi_debug_output << std::setprecision(17);
        detector_parameters.debug_roi_callback =
            [&config, &roi_debug_output](const car_detection::TerrainChangeRoiDebugRecord& record) {
                if (record.point.x < config.debug_roi_min_x
                    || record.point.x > config.debug_roi_max_x
                    || record.point.y < config.debug_roi_min_y
                    || record.point.y > config.debug_roi_max_y) {
                    return;
                }
                const char* source_type =
                    record.source_type == TerrainKeyframeSource::PriorMap
                    ? "PRIOR_MAP"
                    : "VEHICLE_LIDAR";
                roi_debug_output
                    << "{\"snapshot_id\":" << record.snapshot_id
                    << ",\"observation_time\":" << record.observation_time
                    << ",\"cell_u\":" << record.cell.u
                    << ",\"cell_v\":" << record.cell.v
                    << ",\"h_recent\":" << record.h_recent
                    << ",\"h_history\":" << record.h_history
                    << ",\"lower_time\":" << record.lower_time
                    << ",\"upper_time\":" << record.upper_time
                    << ",\"lower_source_count\":" << record.lower_source_count
                    << ",\"upper_source_count\":" << record.upper_source_count
                    << ",\"lower_vehicle_points\":" << record.lower_vehicle_points
                    << ",\"lower_vehicle_keyframes\":" << record.lower_vehicle_keyframes
                    << ",\"removed_count\":" << record.removed_count
                    << ",\"old_count\":" << record.old_count
                    << ",\"residual_cleanup\":"
                    << (record.residual_cleanup ? "true" : "false")
                    << ",\"source_type\":\"" << source_type << "\""
                    << ",\"keyframe_id\":" << record.keyframe_id
                    << ",\"point_index\":" << record.point_index
                    << ",\"x\":" << record.point.x
                    << ",\"y\":" << record.point.y
                    << ",\"z\":" << record.point.z
                    << ",\"point_weight\":" << record.point_weight
                    << ",\"point_confirmations\":" << record.point_confirmations
                    << ",\"suggested_weight\":" << record.suggested_weight
                    << "}\n";
            };
    }

    std::vector<PointXYZ> active_prior_points = prior_points;
    TerrainChangeFrontEnd detector(detector_parameters);
    const double prior_time = stats.bag_start_time;
    if (!detector.initializeSession(active_prior_points, prior_time, "map")) {
        throw std::runtime_error("failed to initialize detector from prior points");
    }

    const auto acknowledge_and_refresh = [&config, &detector, &active_prior_points](
                                             TerrainChangeBatch& batch,
                                             double refresh_time) {
        const BackendAckResult ack = detector.acknowledgeBatch(batch.batch_id, true);
        if (!ack.known_batch) {
            throw std::runtime_error("internal error: exported batch was not pending during ACK");
        }
        if (!config.offline_refresh_prior_after_ack) return;
        if (batch.removed_points.empty() && batch.added_points.empty()) return;

        const std::size_t before_points = active_prior_points.size();
        active_prior_points = applyOfflineBackendUpdateToActivePrior(
            active_prior_points,
            batch,
            config);
        if (active_prior_points.empty()) {
            throw std::runtime_error("offline active prior refresh produced an empty map");
        }
        if (!detector.initializeSession(active_prior_points, refresh_time, "map")) {
            throw std::runtime_error("failed to refresh detector prior after backend ACK");
        }
        std::cout << "offline active prior refreshed after batch " << batch.batch_id
                  << ": " << before_points << " -> " << active_prior_points.size()
                  << " points\n";
    };
    auto batch_cycle_start = std::chrono::steady_clock::now();
    const auto finish_batch = [&](TerrainChangeBatch& batch,
                                  const Pose3D& current_pose,
                                  double refresh_time) {
        const std::size_t add_before_regularization = batch.added_points.size();
        car_detection::retainObservedAddPointsByXyVoxel(
            batch,
            observedAddPostProcessConfig(config));
        std::cout << "exported batch " << batch.batch_id
                  << " window [" << batch.start_time << ", "
                  << batch.end_time << "], removed: "
                  << batch.removed_points.size()
                  << ", added: " << batch.added_points.size();
        if (batch.add_surface_raw_points > 0U) {
            std::cout << " (observed add surface-selected raw "
                      << add_before_regularization << " -> "
                      << batch.added_points.size()
                      << ", coordinates preserved, synthetic points 0)";
        }
        std::cout << '\n';
        if (backend_session) {
            const BackendUpdateWindow completed_window = backend_session->window;
            const double detection_seconds = elapsedSeconds(batch_cycle_start);
            const auto deadline = backend_session->acceleratedDemo()
                ? batch_cycle_start + std::chrono::duration_cast<
                    std::chrono::steady_clock::duration>(std::chrono::duration<double>(
                        backend_session->processing_deadline_s))
                : std::chrono::steady_clock::time_point::max();
            const BackendCycleTiming timing = commitBatchToBackend(
                *backend_session, detector, batch,
                current_pose, active_prior_points, deadline);
            const double total_seconds = elapsedSeconds(batch_cycle_start);
            const bool within_deadline = !backend_session->acceleratedDemo() ||
                total_seconds <= backend_session->processing_deadline_s;
            appendWindowPerformance(
                config.output_dir, *backend_session, completed_window, batch,
                timing, detection_seconds, total_seconds, within_deadline);
            std::cout << "window performance: detect=" << detection_seconds
                      << " s, update="
                      << timing.backend_submit_and_update_seconds
                      << " s, total=" << total_seconds
                      << " s, deadline="
                      << backend_session->processing_deadline_s << " s\n";
            if (!within_deadline) {
                throw std::runtime_error(
                    "accelerated demo window exceeded processing deadline; stopping");
            }
            batch_cycle_start = std::chrono::steady_clock::now();
        } else {
            acknowledge_and_refresh(batch, refresh_time);
        }
    };

    rosbag::Bag bag;
    bag.open(config.bag_path, rosbag::bagmode::Read);
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{config.cloud_topic}));

    std::vector<TerrainChangeBatch> batches;
    std::optional<Pose3D> sensor_extrinsic;
    std::ofstream debug_output;
    if (config.debug) {
        fs::create_directories(config.output_dir);
        debug_output.open(fs::path(config.output_dir) / "debug_detections.jsonl");
        if (!debug_output) {
            throw std::runtime_error("failed to open debug_detections.jsonl for writing");
        }
    }
    double last_processed_cloud_stamp = stats.bag_start_time;
    std::optional<Pose3D> last_processed_pose;
    for (const rosbag::MessageInstance& msg : view) {
        sensor_msgs::PointCloud2::ConstPtr cloud_msg = msg.instantiate<sensor_msgs::PointCloud2>();
        if (!cloud_msg) continue;
        ++stats.cloud_messages_read;

        if (!hasField(*cloud_msg, "x") || !hasField(*cloud_msg, "y") || !hasField(*cloud_msg, "z")) {
            throw std::runtime_error("point cloud topic is missing x/y/z fields");
        }

        double cloud_stamp = cloud_msg->header.stamp.toSec();
        if (cloud_stamp <= 0.0) cloud_stamp = msg.getTime().toSec();
        if (cloud_stamp < stats.bag_start_time) continue;
        if (cloud_stamp > stats.bag_stop_time) break;
        ++stats.cloud_messages_in_window;
        last_processed_cloud_stamp = cloud_stamp;

        OdomPose odom;
        double time_diff = 0.0;
        if (!findNearestOdom(odoms, cloud_stamp, config.max_time_diff_s, odom, time_diff)) {
            continue;
        }

        if (!sensor_extrinsic.has_value()) {
            stats.cloud_frame = cloud_msg->header.frame_id;
            sensor_extrinsic = resolveSensorExtrinsic(
                config,
                odom.child_frame_id,
                stats.cloud_frame,
                stats);
            std::cout << "sensor extrinsic: " << odom.child_frame_id
                      << " -> " << stats.cloud_frame
                      << " (fixed TF)"
                      << ", translation [" << sensor_extrinsic->translation.x
                      << ", " << sensor_extrinsic->translation.y
                      << ", " << sensor_extrinsic->translation.z << "]\n";
        }
        const Pose3D map_to_cloud = composePose(odom.pose, *sensor_extrinsic);
        Pose3D detector_pose = map_to_cloud;
        detector_pose.translation.x += config.world_x_offset_m;
        detector_pose.translation.y += config.world_y_offset_m;
        detector_pose.translation.z += config.world_z_offset_m;
        last_processed_pose = map_to_cloud;

        if (config.save_every_cloud_as_keyframe
            || detector.shouldSaveVehicleTerrainKeyframe(detector_pose, cloud_stamp)) {
            std::vector<PointXYZ> add_observation_points;
            std::vector<PointXYZ> cloud_points = cloudToMotionCompensatedWorldPoints(
                *cloud_msg,
                cloud_stamp,
                config,
                odoms,
                *sensor_extrinsic,
                stats,
                &add_observation_points);
            if (!cloud_points.empty()) {
                detector.saveVehicleTerrainKeyframe(
                    cloud_points,
                    {},
                    {},
                    detector_pose,
                    cloud_stamp,
                    true,
                    add_observation_points);
                ++stats.keyframes_saved;
            }
        }

        if (detector.processDetectionIfNeeded()) {
            ++stats.detections_run;
            accumulateDetectionDiagnostics(stats, detector.lastDiagnostics());
            if (debug_output) {
                writeDiagnosticsJsonl(debug_output, detector.lastDiagnostics());
            }
        }

        std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(cloud_stamp);
        if (batch.has_value()) {
            finish_batch(*batch, map_to_cloud, cloud_stamp);
            batches.push_back(std::move(*batch));
        }

        if (stats.cloud_messages_in_window % static_cast<std::size_t>(config.progress_interval) == 0) {
            std::cout << "processed clouds in window: " << stats.cloud_messages_in_window
                      << ", keyframes: " << stats.keyframes_saved
                      << ", detections: " << stats.detections_run
                      << ", detection/add cache points: "
                      << stats.keyframe_points_kept << "/"
                      << stats.add_observation_points_kept << '\n';
        }
    }
    bag.close();
    if (last_processed_cloud_stamp > stats.bag_start_time) {
        stats.bag_stop_time = last_processed_cloud_stamp;
        std::optional<TerrainChangeBatch> batch =
            detector.exportBatchIfNeeded(last_processed_cloud_stamp, config.export_final_incomplete);
        if (batch.has_value() && last_processed_pose.has_value()) {
            finish_batch(*batch, *last_processed_pose, last_processed_cloud_stamp);
            batches.push_back(std::move(*batch));
        }
    }
    return batches;
}

void writePcdBinaryXyz(const fs::path& path, const std::vector<PointXYZ>& points) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path, std::ios::binary);
    if (!output) throw std::runtime_error("failed to open PCD for writing: " + path.string());
    output << "# .PCD v0.7 - Point Cloud Data file format\n"
           << "VERSION 0.7\n"
           << "FIELDS x y z red green blue\n"
           << "SIZE 4 4 4 4 4 4\n"
           << "TYPE F F F F F F\n"
           << "COUNT 1 1 1 1 1 1\n"
           << "WIDTH " << points.size() << "\n"
           << "HEIGHT 1\n"
           << "VIEWPOINT 0 0 0 1 0 0 0\n"
           << "POINTS " << points.size() << "\n"
           << "DATA binary\n";
    for (const PointXYZ& point : points) {
        const float record[6] = {
            static_cast<float>(point.x),
            static_cast<float>(point.y),
            static_cast<float>(point.z),
            static_cast<float>(point.has_rgb ? point.rgb_r : 255),
            static_cast<float>(point.has_rgb ? point.rgb_g : 255),
            static_cast<float>(point.has_rgb ? point.rgb_b : 255),
        };
        output.write(reinterpret_cast<const char*>(record), sizeof(record));
    }
    if (!output) throw std::runtime_error("failed while writing PCD: " + path.string());
}

void writeBackendBatchState(
    const fs::path& path,
    const BackendAutoUpdateSession& session,
    const TerrainChangeBatch& batch,
    const std::string& status,
    const std::string& receipt_id,
    const std::string& task_id) {
    fs::create_directories(path.parent_path());
    Json::Value root(Json::objectValue);
    root["schema_version"] = "car_backend_batch_state_v1";
    root["status"] = status;
    root["map_id"] = session.map_id;
    root["version_id"] = session.version_id;
    root["vehicle_id"] = session.vehicle_id;
    root["window_id"] = session.window.window_id;
    root["detector_batch_id"] = batch.batch_id;
    root["detector_start_time"] = batch.start_time;
    root["detector_end_time"] = batch.end_time;
    root["backend_observation_start_time"] = session.observation_start_time;
    root["backend_upload_lead_s"] = session.upload_lead_s;
    root["receipt_id"] = receipt_id;
    root["task_id"] = task_id;
    const fs::path temporary = path.string() + ".tmp";
    std::ofstream output(temporary);
    if (!output) {
        throw std::runtime_error("failed to write backend batch state: " + path.string());
    }
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &output);
    output << '\n';
    output.close();
    if (!output) {
        throw std::runtime_error("failed while writing backend batch state: " + path.string());
    }
    std::error_code ec;
    fs::rename(temporary, path, ec);
    if (ec) {
        throw std::runtime_error("failed to publish backend batch state: " + ec.message());
    }
}

double elapsedSeconds(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
}

int remainingDeadlineSeconds(
    std::chrono::steady_clock::time_point deadline,
    const std::string& phase) {
    if (deadline == std::chrono::steady_clock::time_point::max()) return -1;
    const double remaining = std::chrono::duration<double>(
        deadline - std::chrono::steady_clock::now()).count();
    if (remaining <= 0.0) {
        throw std::runtime_error(
            "accelerated demo processing deadline exceeded during " + phase);
    }
    return std::max(1, static_cast<int>(std::ceil(remaining)));
}

BackendUpdateWindow waitForNextBackendWindow(
    BackendAutoUpdateSession& session,
    const std::string& previous_window_id,
    std::chrono::steady_clock::time_point processing_deadline) {
    const auto normal_deadline = std::chrono::steady_clock::now() + std::chrono::hours(2);
    const auto deadline = processing_deadline == std::chrono::steady_clock::time_point::max()
        ? normal_deadline : std::min(normal_deadline, processing_deadline);
    std::string last_error;
    while (std::chrono::steady_clock::now() < deadline) {
        BackendUpdateWindow candidate;
        if (session.client.requestCurrentUpdateWindow(
                session.map_id, session.version_id, candidate, last_error) &&
            candidate.window_id != previous_window_id) {
            return candidate;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    throw std::runtime_error(
        "timed out waiting for the next backend update window: " + last_error);
}

BackendCycleTiming commitBatchToBackend(
    BackendAutoUpdateSession& session,
    TerrainChangeFrontEnd& detector,
    TerrainChangeBatch& batch,
    const Pose3D& current_pose,
    std::vector<PointXYZ>& active_prior_points,
    std::chrono::steady_clock::time_point deadline) {
    BackendCycleTiming timing;
    const std::string previous_window_id = session.window.window_id;
    const fs::path batch_dir = session.state_root / previous_window_id /
        ("batch_" + std::to_string(batch.batch_id));
    const fs::path state_path = batch_dir / "backend_state.json";
    const fs::path added_path = batch_dir / "added_points.pcd";
    const fs::path removed_path = batch_dir / "removed_points.pcd";

    const auto pcd_write_start = std::chrono::steady_clock::now();
    if (!batch.added_points.empty()) writePcdBinaryXyz(added_path, batch.added_points);
    if (!batch.removed_points.empty()) writePcdBinaryXyz(removed_path, batch.removed_points);
    timing.pcd_write_seconds = elapsedSeconds(pcd_write_start);
    remainingDeadlineSeconds(deadline, "PCD serialization");
    writeBackendBatchState(state_path, session, batch, "files_ready", "", "");

    if (batch.added_points.empty() && batch.removed_points.empty()) {
        if (session.acceleratedDemo()) {
            throw std::runtime_error(
                "accelerated demo window produced no added/removed points; "
                "stopping instead of silently advancing without map_update");
        }
        const BackendAckResult ack = detector.acknowledgeBatch(batch.batch_id, true);
        if (!ack.known_batch) {
            throw std::runtime_error("empty exported batch was not pending during ACK");
        }
        writeBackendBatchState(state_path, session, batch, "no_changes", "", "");
        session.window = waitForNextBackendWindow(
            session, previous_window_id, deadline);
        session.observation_start_time = session.window.start_time;
        const double next_interval = session.nextExportIntervalSeconds();
        if (next_interval <= 0.0) {
            throw std::runtime_error(
                "backend upload lead is not shorter than the new window duration");
        }
        detector.setExportIntervalSeconds(next_interval);
        if (!detector.initializeSession(active_prior_points, batch.end_time, "map")) {
            throw std::runtime_error("failed to start the next detector window");
        }
        std::cout << "backend window " << previous_window_id
                  << " had no map changes; advanced to " << session.window.window_id
                  << '\n';
        return timing;
    }

    auto uploadWithRetry = [&](const fs::path& path, std::string& upload_id) {
        std::string error;
        for (int attempt = 1; attempt <= 3; ++attempt) {
            remainingDeadlineSeconds(deadline, "point-cloud upload");
            if (session.client.uploadPointCloud(path, upload_id, error)) return;
            if (attempt < 3) std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        throw std::runtime_error("backend upload failed for " + path.string() + ": " + error);
    };

    std::vector<std::string> added_upload_ids;
    std::vector<std::string> removed_upload_ids;
    const auto upload_start = std::chrono::steady_clock::now();
    if (!batch.added_points.empty()) {
        std::string upload_id;
        uploadWithRetry(added_path, upload_id);
        added_upload_ids.push_back(std::move(upload_id));
    }
    if (!batch.removed_points.empty()) {
        std::string upload_id;
        uploadWithRetry(removed_path, upload_id);
        removed_upload_ids.push_back(std::move(upload_id));
    }
    timing.upload_seconds = elapsedSeconds(upload_start);
    remainingDeadlineSeconds(deadline, "point-cloud upload");

    const std::string backend_batch_id = "window_" +
        std::to_string(static_cast<long long>(session.window.start_time)) +
        "_batch_" + std::to_string(batch.batch_id);
    std::string receipt_id;
    std::string error;
    const double detector_span = std::max(0.0, batch.end_time - batch.start_time);
    const double observation_end_time = session.acceleratedDemo()
        ? session.window.end_time
        : std::min(session.window.end_time,
                   session.observation_start_time + detector_span);
    const auto submit_update_start = std::chrono::steady_clock::now();
    bool submitted = false;
    for (int attempt = 1; attempt <= 3 && !submitted; ++attempt) {
        submitted = session.client.submitChangeBatch(
            session.map_id, session.version_id, session.window,
            session.vehicle_id, backend_batch_id,
            session.observation_start_time, observation_end_time,
            added_upload_ids, removed_upload_ids, receipt_id, error);
        if (!submitted && attempt < 3) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }
    if (!submitted) {
        throw std::runtime_error("backend change-batch submission failed: " + error);
    }
    writeBackendBatchState(state_path, session, batch, "submitted", receipt_id, "");

    BackendChangeBatchState batch_state;
    if (!session.client.waitForChangeBatch(
            receipt_id, batch_state, error,
            remainingDeadlineSeconds(deadline, "backend map_update"))) {
        throw std::runtime_error(
            "backend receipt did not commit; local batch retained at " +
            batch_dir.string() + ": " + error);
    }
    const BackendAckResult ack = detector.acknowledgeBatch(batch.batch_id, true);
    if (!ack.known_batch || !ack.refresh_prior_required) {
        throw std::runtime_error("committed batch was not pending during detector ACK");
    }
    writeBackendBatchState(
        state_path, session, batch, "committed", receipt_id, batch_state.task_id);
    timing.backend_submit_and_update_seconds = elapsedSeconds(submit_update_start);
    remainingDeadlineSeconds(deadline, "backend map_update");

    const auto prior_refresh_start = std::chrono::steady_clock::now();
    if (!batch_state.task_id.empty()) {
        std::string artifact_error;
        if (!session.client.downloadTaskArtifact(
                batch_state.task_id, "update_report",
                batch_dir / "update_report.json", artifact_error)) {
            std::cerr << "[WARN] committed update report download failed: "
                      << artifact_error << '\n';
        }
    }

    BackendTaskState query_state;
    std::string query_task_id;
    const fs::path refreshed_prior_path = batch_dir / "refreshed_prior.ply";
    const PointXYZ corrected_pose{
        current_pose.translation.x + session.world_x_offset_m,
        current_pose.translation.y + session.world_y_offset_m,
        current_pose.translation.z + session.world_z_offset_m};
    if (!session.client.requestLocalPrior(
            session.map_id, session.version_id,
            corrected_pose.x, corrected_pose.y, corrected_pose.z, session.prior_radius_m,
            query_task_id, error) ||
        !session.client.waitForTask(
            query_task_id, query_state, error,
            remainingDeadlineSeconds(deadline, "refreshed-prior query")) ||
        !session.client.downloadTaskArtifact(
            query_task_id, "point_cloud", refreshed_prior_path, error) ||
        !session.client.downloadTaskArtifact(
            query_task_id, "metadata", batch_dir / "metadata_after_update.json", error)) {
        throw std::runtime_error(
            "map update committed but refreshed prior query failed: " + error);
    }

    RunStatistics refresh_stats;
    CropBounds unbounded;
    std::vector<PointXYZ> refreshed_prior = readBinaryPlyXYZ(
        refreshed_prior_path.string(), unbounded, refresh_stats);
    if (refreshed_prior.empty()) {
        throw std::runtime_error("backend returned an empty refreshed prior map");
    }
    active_prior_points = std::move(refreshed_prior);
    timing.prior_refresh_seconds = elapsedSeconds(prior_refresh_start);
    remainingDeadlineSeconds(deadline, "refreshed-prior query");
    const auto next_window_start = std::chrono::steady_clock::now();
    session.window = waitForNextBackendWindow(
        session, previous_window_id, deadline);
    timing.next_window_seconds = elapsedSeconds(next_window_start);
    session.observation_start_time = session.window.start_time;
    const double next_interval = session.nextExportIntervalSeconds();
    if (next_interval <= 0.0) {
        throw std::runtime_error(
            "backend upload lead is not shorter than the new window duration");
    }
    detector.setExportIntervalSeconds(next_interval);
    if (!detector.initializeSession(active_prior_points, batch.end_time, "map")) {
        throw std::runtime_error("failed to initialize detector with refreshed backend prior");
    }
    std::cout << "backend committed receipt " << receipt_id
              << "; detector ACKed batch " << batch.batch_id
              << "; refreshed prior points " << active_prior_points.size()
              << "; next window " << session.window.window_id << '\n';
    return timing;
}

std::string sourceName(TerrainKeyframeSource source_type) {
    switch (source_type) {
    case TerrainKeyframeSource::PriorMap:
        return "PRIOR_MAP";
    case TerrainKeyframeSource::VehicleLidar:
        return "VEHICLE_LIDAR";
    }
    return "UNKNOWN";
}

void writeDiagnosticsJsonl(std::ofstream& output, const TerrainChangeDiagnostics& diagnostics) {
    output << std::setprecision(17)
           << "{\"snapshot_id\":" << diagnostics.snapshot_id
           << ",\"stamp\":" << diagnostics.stamp
           << ",\"active_keyframes\":" << diagnostics.active_keyframes
           << ",\"snapshot_points\":" << diagnostics.snapshot_points
           << ",\"full_points\":" << diagnostics.full_points
           << ",\"grid_cells\":" << diagnostics.grid_cells
           << ",\"support_cells\":" << diagnostics.support_cells
           << ",\"cells_considered\":" << diagnostics.cells_considered
           << ",\"cells_height_gap_pass\":" << diagnostics.cells_height_gap_pass
           << ",\"cells_without_support\":" << diagnostics.cells_without_support
           << ",\"cells_insufficient_removed\":" << diagnostics.cells_insufficient_removed
           << ",\"cells_waiting_confirmation\":" << diagnostics.cells_waiting_confirmation
           << ",\"raw_candidate_cells\":" << diagnostics.raw_candidate_cells
           << ",\"confirmed_cells\":" << diagnostics.confirmed_cells
           << ",\"regions_total\":" << diagnostics.regions_total
           << ",\"regions_accepted\":" << diagnostics.regions_accepted
           << ",\"accepted_cells\":" << diagnostics.accepted_cells
           << ",\"support_refine_candidate_cells\":"
           << diagnostics.support_refine_candidate_cells
           << ",\"support_refine_neighbor_cells\":"
           << diagnostics.support_refine_neighbor_cells
           << ",\"support_refine_confirmed_cells\":"
           << diagnostics.support_refine_confirmed_cells
           << ",\"boundary_refine_candidate_cells\":"
           << diagnostics.boundary_refine_candidate_cells
           << ",\"boundary_refine_cells\":" << diagnostics.boundary_refine_cells
           << ",\"boundary_refine_remove_updates\":"
           << diagnostics.boundary_refine_remove_updates
           << ",\"boundary_refine_add_cells\":"
           << diagnostics.boundary_refine_add_cells
           << ",\"residual_cleanup_candidate_cells\":"
           << diagnostics.residual_cleanup_candidate_cells
           << ",\"residual_cleanup_regions\":" << diagnostics.residual_cleanup_regions
           << ",\"residual_cleanup_accepted_regions\":"
           << diagnostics.residual_cleanup_accepted_regions
           << ",\"residual_cleanup_cells\":" << diagnostics.residual_cleanup_cells
           << ",\"residual_cleanup_remove_updates\":"
           << diagnostics.residual_cleanup_remove_updates
           << ",\"residual_cleanup_add_cells\":"
           << diagnostics.residual_cleanup_add_cells
           << ",\"stable_slope_protected_cells\":"
           << diagnostics.stable_slope_protected_cells
           << ",\"stable_slope_protected_remove_points\":"
           << diagnostics.stable_slope_protected_remove_points
           << ",\"local_surface_overlap_protected_cells\":"
           << diagnostics.local_surface_overlap_protected_cells
           << ",\"local_surface_overlap_protected_remove_points\":"
           << diagnostics.local_surface_overlap_protected_remove_points
           << ",\"prior_low_support_protected_cells\":"
           << diagnostics.prior_low_support_protected_cells
           << ",\"prior_low_support_protected_remove_points\":"
           << diagnostics.prior_low_support_protected_remove_points
           << ",\"add_recent_observation_cells\":"
           << diagnostics.add_recent_observation_cells
           << ",\"add_observation_points_scanned\":"
           << diagnostics.add_observation_points_scanned
           << ",\"add_observation_points_in_domain\":"
           << diagnostics.add_observation_points_in_domain
           << ",\"add_observation_cells\":"
           << diagnostics.add_observation_cells
           << ",\"add_sparse_remove_cells\":"
           << diagnostics.add_sparse_remove_cells
           << ",\"add_neighbor_support_cells\":"
           << diagnostics.add_neighbor_support_cells
           << ",\"add_b_only_neighbor_cells\":"
           << diagnostics.add_b_only_neighbor_cells
           << ",\"add_enclosed_hole_candidate_cells\":"
           << diagnostics.add_enclosed_hole_candidate_cells
           << ",\"add_enclosed_hole_cells\":"
           << diagnostics.add_enclosed_hole_cells
           << ",\"add_weak_hole_candidate_cells\":"
           << diagnostics.add_weak_hole_candidate_cells
           << ",\"add_weak_hole_height_rejected_cells\":"
           << diagnostics.add_weak_hole_height_rejected_cells
           << ",\"add_weak_hole_cells\":"
           << diagnostics.add_weak_hole_cells
           << ",\"add_hole_remove_updates\":"
           << diagnostics.add_hole_remove_updates
           << ",\"add_hole_add_updates\":"
           << diagnostics.add_hole_add_updates
           << ",\"remove_updates\":" << diagnostics.remove_updates
           << ",\"add_candidate_cells\":" << diagnostics.add_candidate_cells
           << ",\"add_output_cells\":" << diagnostics.add_output_cells
           << ",\"add_rejected_small_region_cells\":" << diagnostics.add_rejected_small_region_cells
           << ",\"add_updates\":" << diagnostics.add_updates
           << "}\n";
}

void writeRemoveMetadataJsonl(const fs::path& path, const std::vector<RemoveMetadata>& records) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path);
    if (!output) throw std::runtime_error("failed to open remove metadata: " + path.string());
    output << std::setprecision(17);
    for (std::size_t i = 0; i < records.size(); ++i) {
        const RemoveMetadata& record = records[i];
        output << "{\"index\":" << i
               << ",\"source_type\":\"" << sourceName(record.source_type) << "\""
               << ",\"keyframe_id\":" << record.keyframe_id
               << ",\"point_index\":" << record.point_index
               << ",\"valid_weight\":" << record.valid_weight
               << ",\"remove_confidence\":" << record.remove_confidence
               << ",\"confirmations\":" << record.confirmations
               << ",\"independent_keyframes\":" << record.independent_keyframes
               << ",\"point_time\":" << record.point_time
               << ",\"last_evidence_time\":" << record.last_evidence_time
               << ",\"region_id\":" << record.region_id
               << "}\n";
    }
}

void writeAddMetadataJsonl(const fs::path& path, const std::vector<AddMetadata>& records) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path);
    if (!output) throw std::runtime_error("failed to open add metadata: " + path.string());
    output << std::setprecision(17);
    for (std::size_t i = 0; i < records.size(); ++i) {
        const AddMetadata& record = records[i];
        output << "{\"index\":" << i
               << ",\"source_type\":\"" << sourceName(record.source_type) << "\""
               << ",\"keyframe_id\":" << record.keyframe_id
               << ",\"point_index\":" << record.point_index
               << ",\"confirmations\":" << record.confirmations
               << ",\"point_time\":" << record.point_time
               << ",\"first_evidence_time\":" << record.first_evidence_time
               << ",\"last_evidence_time\":" << record.last_evidence_time
               << ",\"region_id\":" << record.region_id
               << ",\"change_type\":\"" << record.change_type << "\""
               << ",\"change_role\":\"" << record.change_role << "\""
               << ",\"replacement_for_remove\":"
               << (record.replacement_for_remove ? "true" : "false")
               << ",\"supported_remove_points\":"
               << record.supported_remove_points
               << ",\"observed_hole_fill\":"
               << (record.observed_hole_fill ? "true" : "false")
               << ",\"remove_support_radius_cells\":"
               << record.remove_support_radius_cells
               << "}\n";
    }
}

void writeSummaryJson(
    const fs::path& path,
    const Config& config,
    const CropBounds& crop_bounds,
    const RunStatistics& stats,
    const TerrainChangeBatch& batch) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path);
    if (!output) throw std::runtime_error("failed to open summary: " + path.string());
    output << std::setprecision(17)
           << "{\n"
           << "  \"schema_version\": \"car_detection_offline_run_v1\",\n"
           << "  \"detector_mode\": \"" << kDetectorMode << "\",\n"
           << "  \"prior_ply\": \"" << config.prior_ply << "\",\n"
           << "  \"target_metadata_path\": \"" << config.target_metadata_path << "\",\n"
           << "  \"target_map_id\": \"" << config.target_map_id << "\",\n"
           << "  \"target_version_id\": \"" << config.target_version_id << "\",\n"
           << "  \"target_coordinate_alignment\": {\n"
           << "    \"enabled\": false,\n"
           << "    \"contract_available\": true,\n"
           << "    \"source\": \"initial_vdb_builder::CoordinateTransform\",\n"
           << "    \"usage\": \"XY voxel identity, deduplication, and alignment validation only\",\n"
           << "    \"point_coordinate_snap_enabled\": false,\n"
           << "    \"snap_rule\": \"disabled_for_observed_add\",\n"
           << "    \"voxel_size\": " << config.target_voxel_size << ",\n"
           << "    \"origin_x\": " << config.target_origin_x << ",\n"
           << "    \"origin_y\": " << config.target_origin_y << ",\n"
           << "    \"origin_z\": " << config.target_origin_z << "\n"
           << "  },\n"
           << "  \"bag_path\": \"" << config.bag_path << "\",\n"
           << "  \"cloud_topic\": \"" << config.cloud_topic << "\",\n"
           << "  \"odom_topic\": \"" << config.odom_topic << "\",\n"
           << "  \"odom_child_frame\": \"" << stats.odom_child_frame << "\",\n"
           << "  \"cloud_frame\": \"" << stats.cloud_frame << "\",\n"
           << "  \"lidar_extrinsic_mode\": \"tf\",\n"
           << "  \"sensor_extrinsic_found\": " << (stats.sensor_extrinsic_found ? "true" : "false") << ",\n"
           << "  \"sensor_extrinsic_translation\": {"
           << "\"x\": " << stats.sensor_extrinsic_translation.x
           << ", \"y\": " << stats.sensor_extrinsic_translation.y
           << ", \"z\": " << stats.sensor_extrinsic_translation.z << "},\n"
           << "  \"sensor_extrinsic_rotation_row_major\": ["
           << stats.sensor_extrinsic_rotation[0] << ", "
           << stats.sensor_extrinsic_rotation[1] << ", "
           << stats.sensor_extrinsic_rotation[2] << ", "
           << stats.sensor_extrinsic_rotation[3] << ", "
           << stats.sensor_extrinsic_rotation[4] << ", "
           << stats.sensor_extrinsic_rotation[5] << ", "
           << stats.sensor_extrinsic_rotation[6] << ", "
           << stats.sensor_extrinsic_rotation[7] << ", "
           << stats.sensor_extrinsic_rotation[8] << "],\n"
           << "  \"world_x_offset_m\": " << config.world_x_offset_m << ",\n"
           << "  \"world_y_offset_m\": " << config.world_y_offset_m << ",\n"
           << "  \"world_z_offset_m\": " << config.world_z_offset_m << ",\n"
           << "  \"world_z_offset_applied_m\": " << stats.world_z_offset_applied_m << ",\n"
           << "  \"auto_z_alignment_enabled\": "
           << (config.auto_z_alignment_enabled ? "true" : "false") << ",\n"
           << "  \"alignment_check_enabled\": "
           << (config.alignment_check_enabled ? "true" : "false") << ",\n"
           << "  \"alignment_check\": {\n"
           << "    \"run\": " << (stats.alignment_check_run ? "true" : "false") << ",\n"
           << "    \"passed\": " << (stats.alignment_check_passed ? "true" : "false") << ",\n"
           << "    \"auto_z_applied\": "
           << (stats.alignment_auto_z_applied ? "true" : "false") << ",\n"
           << "    \"initial_median_dz_m\": " << stats.alignment_initial_median_dz_m << ",\n"
           << "    \"estimated_z_offset_m\": " << stats.alignment_estimated_z_offset_m << ",\n"
           << "    \"duration_s\": " << config.alignment_check_duration_s << ",\n"
           << "    \"grid_resolution_m\": " << config.alignment_check_grid_resolution_m << ",\n"
           << "    \"max_abs_median_dz_m\": "
           << config.alignment_check_max_abs_median_dz_m << ",\n"
           << "    \"max_below_prior_min_ratio\": "
           << config.alignment_check_max_below_prior_min_ratio << ",\n"
           << "    \"max_above_prior_max_ratio\": "
           << config.alignment_check_max_above_prior_max_ratio << ",\n"
           << "    \"min_matched_points\": " << config.alignment_check_min_matched_points << ",\n"
           << "    \"cloud_stride\": " << config.alignment_check_cloud_stride << ",\n"
           << "    \"sampled_points\": " << stats.alignment_sampled_points << ",\n"
           << "    \"matched_points\": " << stats.alignment_matched_points << ",\n"
           << "    \"matched_ratio\": " << stats.alignment_matched_ratio << ",\n"
           << "    \"median_dz_m\": " << stats.alignment_median_dz_m << ",\n"
           << "    \"abs_median_dz_m\": " << stats.alignment_abs_median_dz_m << ",\n"
           << "    \"p05_dz_m\": " << stats.alignment_p05_dz_m << ",\n"
           << "    \"p95_dz_m\": " << stats.alignment_p95_dz_m << ",\n"
           << "    \"below_prior_min_ratio\": "
           << stats.alignment_below_prior_min_ratio << ",\n"
           << "    \"above_prior_max_ratio\": "
           << stats.alignment_above_prior_max_ratio << "\n"
           << "  },\n"
           << "  \"output_dir\": \"" << config.output_dir << "\",\n"
           << "  \"keyframe_distance_m\": " << config.keyframe_distance_m << ",\n"
           << "  \"keyframe_angle_rad\": " << config.keyframe_angle_rad << ",\n"
           << "  \"keyframe_time_interval_s\": " << config.keyframe_time_interval_s << ",\n"
           << "  \"save_every_cloud_as_keyframe\": "
           << (config.save_every_cloud_as_keyframe ? "true" : "false") << ",\n"
           << "  \"start_offset_s\": " << config.start_offset_s << ",\n"
           << "  \"duration_s\": " << config.duration_s << ",\n"
           << "  \"detection_interval_s\": " << config.detection_interval_s << ",\n"
           << "  \"export_interval_s\": " << config.export_interval_s << ",\n"
           << "  \"backend_auto_update\": "
           << (config.backend_auto_update ? "true" : "false") << ",\n"
           << "  \"vehicle_id\": \"" << config.vehicle_id << "\",\n"
           << "  \"backend_upload_lead_s\": "
           << config.backend_upload_lead_s << ",\n"
           << "  \"accelerated_demo_source_window_s\": "
           << config.accelerated_demo_source_window_s << ",\n"
           << "  \"window_processing_deadline_s\": "
           << config.window_processing_deadline_s << ",\n"
           << "  \"multi_batch_output\": " << (config.multi_batch_output ? "true" : "false") << ",\n"
           << "  \"single_output_merged\": "
           << (config.single_output_merged ? "true" : "false") << ",\n"
           << "  \"export_final_incomplete\": " << (config.export_final_incomplete ? "true" : "false") << ",\n"
           << "  \"surrounding_radius_m\": " << config.surrounding_radius_m << ",\n"
           << "  \"grid_resolution_m\": " << config.grid_resolution_m << ",\n"
           << "  \"tau_down_m\": " << config.tau_down_m << ",\n"
           << "  \"layer_band_m\": " << config.layer_band_m << ",\n"
           << "  \"write_band_m\": " << config.write_band_m << ",\n"
           << "  \"remove_weight_threshold\": " << config.remove_weight_threshold << ",\n"
           << "  \"remove_stale_weight_threshold\": " << config.remove_stale_weight_threshold << ",\n"
           << "  \"remove_stale_weight_threshold_explicit\": "
           << (config.remove_stale_weight_threshold_explicit ? "true" : "false") << ",\n"
           << "  \"remove_output_prior_map_only\": "
           << (config.detector_parameters.remove_output_prior_map_only ? "true" : "false") << ",\n"
           << "  \"strict_add_requires_exported_remove_support\": true,\n"
           << "  \"add_postprocess_mode\": \"observed_keyframe_surface_selection_xy_dedupe\",\n"
           << "  \"add_output_observed_points_only\": true,\n"
           << "  \"add_output_coordinates_preserved\": true,\n"
           << "  \"add_output_coordinate_frame\": \"motion_compensated_map_frame_after_configured_global_offset\",\n"
           << "  \"add_output_synthetic_points\": 0,\n"
           << "  \"legacy_synthetic_add_options_inactive\": true,\n"
           << "  \"add_hole_fill_mode\": \"observed_restore_notebook_remove_supported_neighbors_enclosed_and_weak_holes\",\n"
           << "  \"residual_cleanup_mode\": \"remove_and_same_cell_observed_add_near_refined_change\",\n"
           << "  \"add_output_unique_per_target_xy_voxel\": true,\n"
           << "  \"add_output_voxel_deduplicated\": true,\n"
           << "  \"min_remove_confirmations\": " << config.min_remove_confirmations << ",\n"
           << "  \"min_add_confirmations\": " << config.min_add_confirmations << ",\n"
           << "  \"min_cell_points\": " << config.min_cell_points << ",\n"
           << "  \"min_layer_points\": " << config.min_layer_points << ",\n"
           << "  \"required_cell_confirmations\": " << config.required_cell_confirmations << ",\n"
           << "  \"min_region_cells\": " << config.min_region_cells << ",\n"
           << "  \"min_region_area_m2\": " << config.min_region_area_m2 << ",\n"
           << "  \"remove_clearance_m\": " << config.remove_clearance_m << ",\n"
           << "  \"min_current_support_points\": " << config.min_current_support_points << ",\n"
           << "  \"min_current_support_keyframes\": " << config.min_current_support_keyframes << ",\n"
           << "  \"min_removed_points_per_cell\": " << config.min_removed_points_per_cell << ",\n"
           << "  \"min_removed_ratio_per_cell\": " << config.min_removed_ratio_per_cell << ",\n"
           << "  \"remove_support_neighbor_cells\": "
           << config.remove_support_neighbor_cells << ",\n"
           << "  \"remove_support_surface_percentile\": "
           << config.remove_support_surface_percentile << ",\n"
           << "  \"boundary_refine_cells\": " << config.boundary_refine_cells << ",\n"
           << "  \"residual_cleanup_enabled\": "
           << (config.residual_cleanup_enabled ? "true" : "false") << ",\n"
           << "  \"residual_cleanup_near_change_cells\": "
           << config.residual_cleanup_near_change_cells << ",\n"
           << "  \"residual_cleanup_min_region_cells\": "
           << config.residual_cleanup_min_region_cells << ",\n"
           << "  \"stable_slope_remove_protection\": "
           << (config.stable_slope_remove_protection ? "true" : "false") << ",\n"
           << "  \"stable_slope_remove_radius_cells\": "
           << config.stable_slope_remove_radius_cells << ",\n"
           << "  \"stable_slope_remove_min_cells\": "
           << config.stable_slope_remove_min_cells << ",\n"
           << "  \"stable_slope_remove_max_plane_rmse_m\": "
           << config.stable_slope_remove_max_plane_rmse_m << ",\n"
           << "  \"stable_slope_remove_max_residual_m\": "
           << config.stable_slope_remove_max_residual_m << ",\n"
           << "  \"stable_slope_remove_min_protected_ratio\": "
           << config.stable_slope_remove_min_protected_ratio << ",\n"
           << "  \"local_surface_overlap_remove_protection\": "
           << (config.local_surface_overlap_remove_protection ? "true" : "false") << ",\n"
           << "  \"local_surface_overlap_radius_cells\": "
           << config.local_surface_overlap_radius_cells << ",\n"
           << "  \"local_surface_overlap_min_samples\": "
           << config.local_surface_overlap_min_samples << ",\n"
           << "  \"local_surface_overlap_min_keyframes\": "
           << config.local_surface_overlap_min_keyframes << ",\n"
           << "  \"local_surface_overlap_max_distance_m\": "
           << config.local_surface_overlap_max_distance_m << ",\n"
           << "  \"local_surface_overlap_min_protected_ratio\": "
           << config.local_surface_overlap_min_protected_ratio << ",\n"
           << "  \"max_prior_low_support_points_per_remove_cell\": "
           << config.max_prior_low_support_points_per_remove_cell << ",\n"
           << "  \"max_prior_low_support_ratio_per_remove_cell\": "
           << config.max_prior_low_support_ratio_per_remove_cell << ",\n"
           << "  \"offline_refresh_prior_after_ack\": "
           << (config.offline_refresh_prior_after_ack ? "true" : "false") << ",\n"
           << "  \"min_add_cell_points\": " << config.min_add_cell_points << ",\n"
           << "  \"min_add_keyframes\": " << config.min_add_keyframes << ",\n"
           << "  \"min_add_region_cells\": " << config.min_add_region_cells << ",\n"
           << "  \"add_neighbor_radius_cells\": " << config.add_neighbor_radius_cells << ",\n"
           << "  \"add_b_only_neighbor_cells\": "
           << (config.add_b_only_neighbor_cells ? "true" : "false") << ",\n"
           << "  \"add_surface_percentile\": " << config.add_surface_percentile << ",\n"
           << "  \"add_surface_band_m\": " << config.add_surface_band_m << ",\n"
           << "  \"add_surface_regularize_output\": false,\n"
           << "  \"add_surface_fill_holes\": "
           << (config.add_surface_fill_holes ? "true" : "false") << ",\n"
           << "  \"add_surface_fill_enclosed_holes\": "
           << (config.add_surface_fill_enclosed_holes ? "true" : "false") << ",\n"
           << "  \"add_surface_resample_observed_cells\": false,\n"
           << "  \"add_surface_fill_grid_m\": 0.20,\n"
           << "  \"add_surface_local_low_radius_cells\": 8,\n"
           << "  \"add_surface_max_above_local_low_m\": 0.45,\n"
           << "  \"add_surface_fill_closing_radius_cells\": "
           << config.add_surface_fill_closing_radius_cells << ",\n"
           << "  \"add_surface_fill_support_radius_cells\": "
           << config.add_surface_fill_support_radius_cells << ",\n"
           << "  \"add_surface_fill_min_support_cells\": "
           << config.add_surface_fill_min_support_cells << ",\n"
           << "  \"add_surface_fill_max_component_cells\": "
           << config.add_surface_fill_max_component_cells << ",\n"
           << "  \"add_surface_fill_max_height_range_m\": "
           << config.add_surface_fill_max_height_range_m << ",\n"
           << "  \"add_surface_fill_max_new_points_ratio\": "
           << config.add_surface_fill_max_new_points_ratio << ",\n"
           << "  \"add_weak_hole_max_prior_points\": "
           << config.add_weak_hole_max_prior_points << ",\n"
           << "  \"add_weak_hole_max_prior_to_current_ratio\": "
           << config.add_weak_hole_max_prior_to_current_ratio << ",\n"
           << "  \"add_hole_remove_support_radius_cells\": "
           << config.add_hole_remove_support_radius_cells << ",\n"
           << "  \"add_surface_min_secondary_component_cells\": 80,\n"
           << "  \"add_surface_secondary_max_above_primary_m\": 0.50,\n"
           << "  \"add_surface_neighbor_consistency_radius_cells\": "
           << config.add_surface_neighbor_consistency_radius_cells << ",\n"
           << "  \"add_surface_neighbor_consistency_min_cells\": "
           << config.add_surface_neighbor_consistency_min_cells << ",\n"
           << "  \"add_surface_neighbor_reference_percentile\": "
           << config.add_surface_neighbor_reference_percentile << ",\n"
           << "  \"add_surface_max_above_neighbor_low_m\": "
           << config.add_surface_max_above_neighbor_low_m << ",\n"
           << "  \"merged_add_surface_max_above_local_low_m\": 1.0,\n"
           << "  \"merged_add_surface_height_iterations\": "
           << config.merged_add_surface_height_iterations << ",\n"
           << "  \"add_surface_temporal_min_support_batches\": "
           << config.add_surface_temporal_min_support_batches << ",\n"
           << "  \"add_surface_temporal_match_tolerance_m\": "
           << config.add_surface_temporal_match_tolerance_m << ",\n"
           << "  \"add_surface_temporal_anchor_radius_cells\": "
           << config.add_surface_temporal_anchor_radius_cells << ",\n"
           << "  \"add_surface_temporal_anchor_min_cells\": "
           << config.add_surface_temporal_anchor_min_cells << ",\n"
           << "  \"add_surface_temporal_anchor_percentile\": "
           << config.add_surface_temporal_anchor_percentile << ",\n"
           << "  \"add_surface_max_above_temporal_anchor_m\": "
           << config.add_surface_max_above_temporal_anchor_m << ",\n"
           << "  \"protect_direct_remove_slope_cells\": "
           << (config.protect_direct_remove_slope_cells ? "true" : "false") << ",\n"
           << "  \"direct_remove_slope_radius_cells\": "
           << config.direct_remove_slope_radius_cells << ",\n"
           << "  \"direct_remove_slope_min_cells\": "
           << config.direct_remove_slope_min_cells << ",\n"
           << "  \"direct_remove_slope_max_plane_rmse_m\": "
           << config.direct_remove_slope_max_plane_rmse_m << ",\n"
           << "  \"direct_remove_slope_max_residual_m\": "
           << config.direct_remove_slope_max_residual_m << ",\n"
           << "  \"require_line_of_sight_for_remove\": false,\n"
           << "  \"ray_visibility_radius_m\": 0.60,\n"
           << "  \"ray_clearance_m\": 0.20,\n"
           << "  \"prior_crop_enabled\": " << (config.no_prior_crop ? "false" : "true") << ",\n"
           << "  \"prior_crop_margin_m\": " << config.prior_crop_margin_m << ",\n"
           << "  \"prior_crop_height_margin_m\": " << config.prior_crop_height_margin_m << ",\n"
           << "  \"keyframe_leaf_size_m\": " << config.keyframe_leaf_size_m << ",\n"
           << "  \"add_observation_leaf_size_m\": "
           << config.add_observation_leaf_size_m << ",\n"
           << "  \"excluded_intensity_values\": [";
    for (std::size_t i = 0; i < config.excluded_intensity_values.size(); ++i) {
        if (i > 0) output << ", ";
        output << config.excluded_intensity_values[i];
    }
    output << "],\n"
           << "  \"bag_start_time\": " << stats.bag_start_time << ",\n"
           << "  \"bag_stop_time\": " << stats.bag_stop_time << ",\n"
           << "  \"crop_bounds\": {\n"
           << "    \"min_x\": " << crop_bounds.min.x << ", \"max_x\": " << crop_bounds.max.x << ",\n"
           << "    \"min_y\": " << crop_bounds.min.y << ", \"max_y\": " << crop_bounds.max.y << ",\n"
           << "    \"min_z\": " << crop_bounds.min.z << ", \"max_z\": " << crop_bounds.max.z << "\n"
           << "  },\n"
           << "  \"odometry_count\": " << stats.odometry_count << ",\n"
           << "  \"odometry_count_in_window\": " << stats.odometry_count_in_window << ",\n"
           << "  \"prior_points_read\": " << stats.prior_points_read << ",\n"
           << "  \"prior_points_used\": " << stats.prior_points_used << ",\n"
           << "  \"cloud_messages_read\": " << stats.cloud_messages_read << ",\n"
           << "  \"cloud_messages_in_window\": " << stats.cloud_messages_in_window << ",\n"
           << "  \"keyframes_saved\": " << stats.keyframes_saved << ",\n"
           << "  \"raw_points_seen\": " << stats.raw_points_seen << ",\n"
           << "  \"raw_points_intensity_filtered\": " << stats.raw_points_intensity_filtered << ",\n"
           << "  \"raw_points_range_filtered\": " << stats.raw_points_range_filtered << ",\n"
           << "  \"raw_points_motion_compensation_filtered\": "
           << stats.raw_points_motion_compensation_filtered << ",\n"
           << "  \"point_time_field_found\": " << (stats.point_time_field_found ? "true" : "false") << ",\n"
           << "  \"max_motion_compensation_time_diff_s\": "
           << stats.max_motion_compensation_time_diff_s << ",\n"
           << "  \"keyframe_points_kept\": " << stats.keyframe_points_kept << ",\n"
           << "  \"add_observation_points_kept\": "
           << stats.add_observation_points_kept << ",\n"
           << "  \"detections_run\": " << stats.detections_run << ",\n"
           << "  \"detection_total_support_refine_candidate_cells\": "
           << stats.support_refine_candidate_cells << ",\n"
           << "  \"detection_total_support_refine_neighbor_cells\": "
           << stats.support_refine_neighbor_cells << ",\n"
           << "  \"detection_total_support_refine_confirmed_cells\": "
           << stats.support_refine_confirmed_cells << ",\n"
           << "  \"detection_total_boundary_refine_candidate_cells\": "
           << stats.boundary_refine_candidate_cells << ",\n"
           << "  \"detection_total_boundary_refine_cells\": "
           << stats.boundary_refine_cells << ",\n"
           << "  \"detection_total_boundary_refine_remove_updates\": "
           << stats.boundary_refine_remove_updates << ",\n"
           << "  \"detection_total_boundary_refine_add_cells\": "
           << stats.boundary_refine_add_cells << ",\n"
           << "  \"detection_total_residual_cleanup_candidate_cells\": "
           << stats.residual_cleanup_candidate_cells << ",\n"
           << "  \"detection_total_residual_cleanup_accepted_cells\": "
           << stats.residual_cleanup_accepted_cells << ",\n"
           << "  \"detection_total_residual_cleanup_remove_updates\": "
           << stats.residual_cleanup_remove_updates << ",\n"
           << "  \"detection_total_residual_cleanup_add_cells\": "
           << stats.residual_cleanup_add_cells << ",\n"
           << "  \"detection_total_stable_slope_protected_cells\": "
           << stats.stable_slope_protected_cells << ",\n"
           << "  \"detection_total_stable_slope_protected_remove_points\": "
           << stats.stable_slope_protected_remove_points << ",\n"
           << "  \"detection_total_local_surface_overlap_protected_cells\": "
           << stats.local_surface_overlap_protected_cells << ",\n"
           << "  \"detection_total_local_surface_overlap_protected_remove_points\": "
           << stats.local_surface_overlap_protected_remove_points << ",\n"
           << "  \"detection_total_prior_low_support_protected_cells\": "
           << stats.prior_low_support_protected_cells << ",\n"
           << "  \"detection_total_prior_low_support_protected_remove_points\": "
           << stats.prior_low_support_protected_remove_points << ",\n"
           << "  \"detection_total_add_recent_observation_cells\": "
           << stats.add_recent_observation_cells << ",\n"
           << "  \"detection_total_add_observation_points_scanned\": "
           << stats.add_observation_points_scanned << ",\n"
           << "  \"detection_total_add_observation_points_in_domain\": "
           << stats.add_observation_points_in_domain << ",\n"
           << "  \"detection_total_add_observation_cells\": "
           << stats.add_observation_cells << ",\n"
           << "  \"detection_total_add_sparse_remove_cells\": "
           << stats.add_sparse_remove_cells << ",\n"
           << "  \"detection_total_add_neighbor_support_cells\": "
           << stats.add_neighbor_support_cells << ",\n"
           << "  \"detection_total_add_b_only_neighbor_cells\": "
           << stats.add_b_only_neighbor_cells << ",\n"
           << "  \"detection_total_add_enclosed_hole_candidate_cells\": "
           << stats.add_enclosed_hole_candidate_cells << ",\n"
           << "  \"detection_total_add_enclosed_hole_cells\": "
           << stats.add_enclosed_hole_cells << ",\n"
           << "  \"detection_total_add_weak_hole_candidate_cells\": "
           << stats.add_weak_hole_candidate_cells << ",\n"
           << "  \"detection_total_add_weak_hole_height_rejected_cells\": "
           << stats.add_weak_hole_height_rejected_cells << ",\n"
           << "  \"detection_total_add_weak_hole_cells\": "
           << stats.add_weak_hole_cells << ",\n"
           << "  \"detection_total_add_hole_remove_updates\": "
           << stats.add_hole_remove_updates << ",\n"
           << "  \"detection_total_add_hole_add_updates\": "
           << stats.add_hole_add_updates << ",\n"
           << "  \"batch_id\": " << batch.batch_id << ",\n"
           << "  \"batch_start_time\": " << batch.start_time << ",\n"
           << "  \"batch_end_time\": " << batch.end_time << ",\n"
           << "  \"removed_points\": " << batch.removed_points.size() << ",\n"
           << "  \"added_points\": " << batch.added_points.size() << ",\n"
           << "  \"add_surface_raw_points\": " << batch.add_surface_raw_points << ",\n"
           << "  \"add_observed_input_points\": " << batch.add_surface_raw_points << ",\n"
           << "  \"add_observed_output_points\": "
           << batch.add_surface_regularized_points << ",\n"
           << "  \"add_observed_xy_duplicates_discarded\": "
           << batch.add_surface_xy_duplicates_discarded << ",\n"
           << "  \"add_synthetic_points\": 0,\n"
           << "  \"add_coordinates_adjusted_points\": 0,\n"
           << "  \"add_surface_regularized_points\": "
           << batch.add_surface_regularized_points << ",\n"
           << "  \"add_surface_resampled_points\": 0,\n"
           << "  \"add_surface_fill_candidate_cells\": "
           << batch.add_surface_fill_candidate_cells << ",\n"
           << "  \"add_surface_fill_rejected_cells\": "
           << batch.add_surface_fill_rejected_cells << ",\n"
           << "  \"add_surface_fill_points\": " << batch.add_surface_fill_points << ",\n"
           << "  \"add_observed_hole_fill_points\": "
           << batch.add_surface_fill_points << ",\n"
           << "  \"add_surface_rejected_floating_points\": "
           << batch.add_surface_rejected_floating_points << ",\n"
           << "  \"add_surface_xy_duplicates_discarded\": "
           << batch.add_surface_xy_duplicates_discarded << ",\n"
           << "  \"add_surface_protected_replacement_cells\": 0,\n"
           << "  \"add_surface_adjusted_replacement_cells\": 0,\n"
           << "  \"add_surface_max_replacement_height_adjustment_m\": 0,\n"
           << "  \"removed_semantic\": \"Initial prior-map high-layer points whose stale-old weight crossed the remove threshold inside accepted temporal excavation cells or supported residual components; historical vehicle keyframes are temporal evidence only\",\n"
           << "  \"added_semantic\": \"Real vehicle-keyframe observations selected on primary replacement surfaces or restore-notebook hole cells; every point has same-cell or bounded-neighborhood exported-remove support, coordinates and provenance are preserved, and no synthetic fill or height adjustment is allowed\"\n"
           << "}\n";
}

std::string batchElapsedLabel(const TerrainChangeBatch& batch, double bag_start_time) {
    const double elapsed_s = std::max(0.0, batch.end_time - bag_start_time);
    const long rounded_s = static_cast<long>(std::llround(elapsed_s));
    std::ostringstream label;
    if (rounded_s % 60L == 0L) {
        label << std::setw(3) << std::setfill('0') << (rounded_s / 60L) << "min";
    } else {
        label << std::setw(6) << std::setfill('0') << rounded_s << "s";
    }
    return label.str();
}

std::vector<BatchOutputRecord> writeMultiBatchOutputs(
    const fs::path& output_dir,
    const Config& config,
    const CropBounds& crop_bounds,
    const RunStatistics& stats,
    const std::vector<TerrainChangeBatch>& batches) {
    fs::create_directories(output_dir);

    std::vector<fs::path> stale_single_batch_paths{
        output_dir / "removed_points.pcd",
        output_dir / "remove_metadata.jsonl",
        output_dir / "added_points.pcd",
        output_dir / "add_metadata.jsonl",
    };
    for (const fs::path& stale_path : stale_single_batch_paths) {
        std::error_code remove_error;
        fs::remove(stale_path, remove_error);
        if (remove_error) {
            std::cerr << "[WARN] failed to remove stale output "
                      << stale_path << ": " << remove_error.message() << '\n';
        }
    }

    std::vector<BatchOutputRecord> outputs;
    outputs.reserve(batches.size());
    for (const TerrainChangeBatch& batch : batches) {
        const std::string label = batchElapsedLabel(batch, stats.bag_start_time);
        const fs::path removed_pcd = output_dir / ("removed_points_" + label + ".pcd");
        const fs::path remove_metadata = output_dir / ("remove_metadata_" + label + ".jsonl");
        const fs::path added_pcd = output_dir / ("added_points_" + label + ".pcd");
        const fs::path add_metadata = output_dir / ("add_metadata_" + label + ".jsonl");
        const fs::path summary_json = output_dir / ("summary_" + label + ".json");

        writePcdBinaryXyz(removed_pcd, batch.removed_points);
        writeRemoveMetadataJsonl(remove_metadata, batch.remove_metadata);
        writePcdBinaryXyz(added_pcd, batch.added_points);
        writeAddMetadataJsonl(add_metadata, batch.add_metadata);

        Config batch_config = config;
        batch_config.output_dir = output_dir.string();
        writeSummaryJson(summary_json, batch_config, crop_bounds, stats, batch);

        BatchOutputRecord record;
        record.batch_id = batch.batch_id;
        record.start_time = batch.start_time;
        record.end_time = batch.end_time;
        record.label = label;
        record.removed_points = batch.removed_points.size();
        record.added_points = batch.added_points.size();
        record.add_surface_raw_points = batch.add_surface_raw_points;
        record.add_surface_regularized_points = batch.add_surface_regularized_points;
        record.add_surface_fill_candidate_cells = batch.add_surface_fill_candidate_cells;
        record.add_surface_fill_rejected_cells = batch.add_surface_fill_rejected_cells;
        record.add_surface_fill_points = batch.add_surface_fill_points;
        record.add_surface_rejected_floating_points = batch.add_surface_rejected_floating_points;
        record.add_surface_xy_duplicates_discarded =
            batch.add_surface_xy_duplicates_discarded;
        record.removed_pcd = removed_pcd;
        record.remove_metadata = remove_metadata;
        record.added_pcd = added_pcd;
        record.add_metadata = add_metadata;
        record.summary_json = summary_json;
        outputs.push_back(std::move(record));
    }
    return outputs;
}

std::vector<BatchOutputRecord> writeMergedRootOutputsWithDebugBatches(
    const fs::path& output_dir,
    const Config& config,
    const CropBounds& crop_bounds,
    const RunStatistics& stats,
    const std::vector<TerrainChangeBatch>& batches,
    std::size_t& merged_removed_count,
    std::size_t& merged_added_count,
    std::size_t& merged_observed_hole_fill_count,
    std::size_t& discarded_temporal_add_layers,
    std::size_t& merged_rejected_floating_points,
    std::size_t& merged_rejected_surface_cells,
    std::size_t& merged_temporally_supported_surface_cells,
    std::size_t& merged_rejected_temporal_surface_cells,
    std::size_t& merged_rejected_temporal_candidates,
    std::size_t& merged_direct_remove_surface_cells,
    std::size_t& merged_protected_direct_remove_slope_cells,
    std::size_t& merged_protected_direct_remove_slope_candidates,
    std::size_t& merged_height_adjusted_cells,
    double& merged_max_height_adjustment_m) {
    fs::create_directories(output_dir);
    const fs::path debug_batch_dir = output_dir / "debug_batches";
    fs::create_directories(debug_batch_dir);

    std::vector<PointXYZ> merged_removed;
    std::vector<RemoveMetadata> merged_remove_metadata;
    std::size_t removed_reserve = 0;
    std::size_t remove_metadata_reserve = 0;
    for (const TerrainChangeBatch& batch : batches) {
        removed_reserve += batch.removed_points.size();
        remove_metadata_reserve += batch.remove_metadata.size();
    }
    merged_removed.reserve(removed_reserve);
    merged_remove_metadata.reserve(remove_metadata_reserve);

    std::vector<BatchOutputRecord> outputs;
    outputs.reserve(batches.size());
    for (const TerrainChangeBatch& batch : batches) {
        merged_removed.insert(
            merged_removed.end(),
            batch.removed_points.begin(),
            batch.removed_points.end());
        merged_remove_metadata.insert(
            merged_remove_metadata.end(),
            batch.remove_metadata.begin(),
            batch.remove_metadata.end());

        const std::string label = batchElapsedLabel(batch, stats.bag_start_time);
        const fs::path removed_pcd = debug_batch_dir / ("removed_points_" + label + ".pcd");
        const fs::path remove_metadata = debug_batch_dir / ("remove_metadata_" + label + ".jsonl");
        const fs::path added_pcd = debug_batch_dir / ("added_points_" + label + ".pcd");
        const fs::path add_metadata = debug_batch_dir / ("add_metadata_" + label + ".jsonl");
        const fs::path summary_json = debug_batch_dir / ("summary_" + label + ".json");

        writePcdBinaryXyz(removed_pcd, batch.removed_points);
        writeRemoveMetadataJsonl(remove_metadata, batch.remove_metadata);
        writePcdBinaryXyz(added_pcd, batch.added_points);
        writeAddMetadataJsonl(add_metadata, batch.add_metadata);

        Config batch_config = config;
        batch_config.output_dir = debug_batch_dir.string();
        writeSummaryJson(summary_json, batch_config, crop_bounds, stats, batch);

        BatchOutputRecord record;
        record.batch_id = batch.batch_id;
        record.start_time = batch.start_time;
        record.end_time = batch.end_time;
        record.label = label;
        record.removed_points = batch.removed_points.size();
        record.added_points = batch.added_points.size();
        record.add_surface_raw_points = batch.add_surface_raw_points;
        record.add_surface_regularized_points = batch.add_surface_regularized_points;
        record.add_surface_fill_candidate_cells = batch.add_surface_fill_candidate_cells;
        record.add_surface_fill_rejected_cells = batch.add_surface_fill_rejected_cells;
        record.add_surface_fill_points = batch.add_surface_fill_points;
        record.add_surface_rejected_floating_points = batch.add_surface_rejected_floating_points;
        record.add_surface_xy_duplicates_discarded =
            batch.add_surface_xy_duplicates_discarded;
        record.removed_pcd = removed_pcd;
        record.remove_metadata = remove_metadata;
        record.added_pcd = added_pcd;
        record.add_metadata = add_metadata;
        record.summary_json = summary_json;
        outputs.push_back(std::move(record));
    }

    car_detection::ConsolidatedObservedAdd merged_add_surface =
        car_detection::consolidateObservedAddBatches(
            batches,
            observedAddPostProcessConfig(config));
    merged_removed_count = merged_removed.size();
    merged_added_count = merged_add_surface.points.size();
    merged_observed_hole_fill_count = static_cast<std::size_t>(std::count_if(
        merged_add_surface.metadata.begin(),
        merged_add_surface.metadata.end(),
        [](const AddMetadata& metadata) { return metadata.observed_hole_fill; }));
    discarded_temporal_add_layers =
        merged_add_surface.discarded_duplicate_or_older_points;
    merged_rejected_floating_points =
        merged_add_surface.rejected_floating_points;
    merged_rejected_surface_cells =
        merged_add_surface.rejected_surface_cells;
    merged_temporally_supported_surface_cells =
        merged_add_surface.temporally_supported_surface_cells;
    merged_rejected_temporal_surface_cells =
        merged_add_surface.rejected_temporal_surface_cells;
    merged_rejected_temporal_candidates =
        merged_add_surface.rejected_temporal_candidates;
    merged_direct_remove_surface_cells =
        merged_add_surface.direct_remove_surface_cells;
    merged_protected_direct_remove_slope_cells =
        merged_add_surface.protected_direct_remove_slope_cells;
    merged_protected_direct_remove_slope_candidates =
        merged_add_surface.protected_direct_remove_slope_candidates;
    merged_height_adjusted_cells = 0U;
    merged_max_height_adjustment_m = 0.0;

    writePcdBinaryXyz(output_dir / "removed_points.pcd", merged_removed);
    writeRemoveMetadataJsonl(output_dir / "remove_metadata.jsonl", merged_remove_metadata);
    writePcdBinaryXyz(output_dir / "added_points.pcd", merged_add_surface.points);
    writeAddMetadataJsonl(output_dir / "add_metadata.jsonl", merged_add_surface.metadata);

    return outputs;
}

void writeRunSummaryJson(
    const fs::path& path,
    const Config& config,
    const CropBounds& crop_bounds,
    const RunStatistics& stats,
    const std::vector<BatchOutputRecord>& outputs,
    std::size_t merged_root_removed_points = 0U,
    std::size_t merged_root_added_points = 0U,
    std::size_t merged_root_observed_hole_fill_points = 0U,
    std::size_t discarded_temporal_add_layers = 0U,
    std::size_t merged_rejected_floating_points = 0U,
    std::size_t merged_rejected_surface_cells = 0U,
    std::size_t merged_temporally_supported_surface_cells = 0U,
    std::size_t merged_rejected_temporal_surface_cells = 0U,
    std::size_t merged_rejected_temporal_candidates = 0U,
    std::size_t merged_direct_remove_surface_cells = 0U,
    std::size_t merged_protected_direct_remove_slope_cells = 0U,
    std::size_t merged_protected_direct_remove_slope_candidates = 0U,
    std::size_t merged_height_adjusted_cells = 0U,
    double merged_max_height_adjustment_m = 0.0) {
    fs::create_directories(path.parent_path());
    std::ofstream output(path);
    if (!output) throw std::runtime_error("failed to open run summary: " + path.string());

    std::size_t total_removed = 0;
    std::size_t total_added = 0;
    std::size_t total_add_surface_raw_points = 0;
    std::size_t total_add_surface_regularized_points = 0;
    std::size_t total_add_surface_fill_points = 0;
    std::size_t total_add_surface_rejected_floating_points = 0;
    std::size_t total_add_surface_xy_duplicates_discarded = 0;
    for (const BatchOutputRecord& record : outputs) {
        total_removed += record.removed_points;
        total_added += record.added_points;
        total_add_surface_raw_points += record.add_surface_raw_points;
        total_add_surface_regularized_points += record.add_surface_regularized_points;
        total_add_surface_fill_points += record.add_surface_fill_points;
        total_add_surface_rejected_floating_points += record.add_surface_rejected_floating_points;
        total_add_surface_xy_duplicates_discarded +=
            record.add_surface_xy_duplicates_discarded;
    }

    output << std::setprecision(17)
           << "{\n"
           << "  \"schema_version\": \"car_detection_offline_multi_batch_v1\",\n"
           << "  \"detector_mode\": \"" << kDetectorMode << "\",\n"
           << "  \"prior_ply\": \"" << config.prior_ply << "\",\n"
           << "  \"bag_path\": \"" << config.bag_path << "\",\n"
           << "  \"cloud_topic\": \"" << config.cloud_topic << "\",\n"
           << "  \"odom_topic\": \"" << config.odom_topic << "\",\n"
           << "  \"odom_child_frame\": \"" << stats.odom_child_frame << "\",\n"
           << "  \"cloud_frame\": \"" << stats.cloud_frame << "\",\n"
           << "  \"lidar_extrinsic_mode\": \"tf\",\n"
           << "  \"sensor_extrinsic_found\": " << (stats.sensor_extrinsic_found ? "true" : "false") << ",\n"
           << "  \"sensor_extrinsic_translation\": {"
           << "\"x\": " << stats.sensor_extrinsic_translation.x
           << ", \"y\": " << stats.sensor_extrinsic_translation.y
           << ", \"z\": " << stats.sensor_extrinsic_translation.z << "},\n"
           << "  \"sensor_extrinsic_rotation_row_major\": ["
           << stats.sensor_extrinsic_rotation[0] << ", "
           << stats.sensor_extrinsic_rotation[1] << ", "
           << stats.sensor_extrinsic_rotation[2] << ", "
           << stats.sensor_extrinsic_rotation[3] << ", "
           << stats.sensor_extrinsic_rotation[4] << ", "
           << stats.sensor_extrinsic_rotation[5] << ", "
           << stats.sensor_extrinsic_rotation[6] << ", "
           << stats.sensor_extrinsic_rotation[7] << ", "
           << stats.sensor_extrinsic_rotation[8] << "],\n"
           << "  \"target_metadata_path\": \"" << config.target_metadata_path << "\",\n"
           << "  \"target_map_id\": \"" << config.target_map_id << "\",\n"
           << "  \"target_version_id\": \"" << config.target_version_id << "\",\n"
           << "  \"target_coordinate_alignment\": {\n"
           << "    \"point_coordinate_snap_enabled\": false,\n"
           << "    \"voxel_size\": " << config.target_voxel_size << ",\n"
           << "    \"origin_x\": " << config.target_origin_x << ",\n"
           << "    \"origin_y\": " << config.target_origin_y << ",\n"
           << "    \"origin_z\": " << config.target_origin_z << "\n"
           << "  },\n"
           << "  \"output_dir\": \"" << config.output_dir << "\",\n"
           << "  \"multi_batch_output\": " << (config.multi_batch_output ? "true" : "false") << ",\n"
           << "  \"single_output_merged\": "
           << (config.single_output_merged ? "true" : "false") << ",\n"
           << "  \"world_x_offset_m\": " << config.world_x_offset_m << ",\n"
           << "  \"world_y_offset_m\": " << config.world_y_offset_m << ",\n"
           << "  \"world_z_offset_m\": " << config.world_z_offset_m << ",\n"
           << "  \"world_z_offset_applied_m\": " << stats.world_z_offset_applied_m << ",\n"
           << "  \"auto_z_alignment_enabled\": "
           << (config.auto_z_alignment_enabled ? "true" : "false") << ",\n"
           << "  \"alignment_check_enabled\": "
           << (config.alignment_check_enabled ? "true" : "false") << ",\n"
           << "  \"alignment_check\": {\n"
           << "    \"run\": " << (stats.alignment_check_run ? "true" : "false") << ",\n"
           << "    \"passed\": " << (stats.alignment_check_passed ? "true" : "false") << ",\n"
           << "    \"auto_z_applied\": "
           << (stats.alignment_auto_z_applied ? "true" : "false") << ",\n"
           << "    \"initial_median_dz_m\": " << stats.alignment_initial_median_dz_m << ",\n"
           << "    \"estimated_z_offset_m\": " << stats.alignment_estimated_z_offset_m << ",\n"
           << "    \"sampled_points\": " << stats.alignment_sampled_points << ",\n"
           << "    \"matched_points\": " << stats.alignment_matched_points << ",\n"
           << "    \"matched_ratio\": " << stats.alignment_matched_ratio << ",\n"
           << "    \"median_dz_m\": " << stats.alignment_median_dz_m << ",\n"
           << "    \"abs_median_dz_m\": " << stats.alignment_abs_median_dz_m << ",\n"
           << "    \"p05_dz_m\": " << stats.alignment_p05_dz_m << ",\n"
           << "    \"p95_dz_m\": " << stats.alignment_p95_dz_m << ",\n"
           << "    \"below_prior_min_ratio\": "
           << stats.alignment_below_prior_min_ratio << ",\n"
           << "    \"above_prior_max_ratio\": "
           << stats.alignment_above_prior_max_ratio << "\n"
           << "  },\n"
           << "  \"start_offset_s\": " << config.start_offset_s << ",\n"
           << "  \"duration_s\": " << config.duration_s << ",\n"
           << "  \"bag_start_time\": " << stats.bag_start_time << ",\n"
           << "  \"bag_stop_time\": " << stats.bag_stop_time << ",\n"
           << "  \"detection_interval_s\": " << config.detection_interval_s << ",\n"
           << "  \"export_interval_s\": " << config.export_interval_s << ",\n"
           << "  \"backend_auto_update\": "
           << (config.backend_auto_update ? "true" : "false") << ",\n"
           << "  \"vehicle_id\": \"" << config.vehicle_id << "\",\n"
           << "  \"backend_upload_lead_s\": "
           << config.backend_upload_lead_s << ",\n"
           << "  \"accelerated_demo_source_window_s\": "
           << config.accelerated_demo_source_window_s << ",\n"
           << "  \"window_processing_deadline_s\": "
           << config.window_processing_deadline_s << ",\n"
           << "  \"export_final_incomplete\": " << (config.export_final_incomplete ? "true" : "false") << ",\n"
           << "  \"keyframe_distance_m\": " << config.keyframe_distance_m << ",\n"
           << "  \"keyframe_angle_rad\": " << config.keyframe_angle_rad << ",\n"
           << "  \"keyframe_time_interval_s\": " << config.keyframe_time_interval_s << ",\n"
           << "  \"save_every_cloud_as_keyframe\": "
           << (config.save_every_cloud_as_keyframe ? "true" : "false") << ",\n"
           << "  \"remove_weight_threshold\": " << config.remove_weight_threshold << ",\n"
           << "  \"remove_stale_weight_threshold\": " << config.remove_stale_weight_threshold << ",\n"
           << "  \"remove_stale_weight_threshold_explicit\": "
           << (config.remove_stale_weight_threshold_explicit ? "true" : "false") << ",\n"
           << "  \"min_remove_confirmations\": " << config.min_remove_confirmations << ",\n"
           << "  \"min_add_confirmations\": " << config.min_add_confirmations << ",\n"
           << "  \"remove_output_prior_map_only\": "
           << (config.detector_parameters.remove_output_prior_map_only ? "true" : "false") << ",\n"
           << "  \"strict_add_requires_exported_remove_support\": true,\n"
           << "  \"add_postprocess_mode\": \"observed_keyframe_surface_selection_xy_dedupe\",\n"
           << "  \"add_output_observed_points_only\": true,\n"
           << "  \"add_output_coordinates_preserved\": true,\n"
           << "  \"add_output_coordinate_frame\": \"motion_compensated_map_frame_after_configured_global_offset\",\n"
           << "  \"add_output_synthetic_points\": 0,\n"
           << "  \"legacy_synthetic_add_options_inactive\": true,\n"
           << "  \"add_hole_fill_mode\": \"observed_restore_notebook_remove_supported_neighbors_enclosed_and_weak_holes\",\n"
           << "  \"residual_cleanup_mode\": \"remove_and_same_cell_observed_add_near_refined_change\",\n"
           << "  \"add_output_unique_per_target_xy_voxel\": true,\n"
           << "  \"add_output_voxel_deduplicated\": true,\n"
           << "  \"remove_clearance_m\": " << config.remove_clearance_m << ",\n"
           << "  \"min_current_support_points\": " << config.min_current_support_points << ",\n"
           << "  \"min_current_support_keyframes\": " << config.min_current_support_keyframes << ",\n"
           << "  \"min_removed_points_per_cell\": " << config.min_removed_points_per_cell << ",\n"
           << "  \"min_removed_ratio_per_cell\": " << config.min_removed_ratio_per_cell << ",\n"
           << "  \"remove_support_neighbor_cells\": "
           << config.remove_support_neighbor_cells << ",\n"
           << "  \"remove_support_surface_percentile\": "
           << config.remove_support_surface_percentile << ",\n"
           << "  \"boundary_refine_cells\": " << config.boundary_refine_cells << ",\n"
           << "  \"residual_cleanup_enabled\": "
           << (config.residual_cleanup_enabled ? "true" : "false") << ",\n"
           << "  \"residual_cleanup_near_change_cells\": "
           << config.residual_cleanup_near_change_cells << ",\n"
           << "  \"residual_cleanup_min_region_cells\": "
           << config.residual_cleanup_min_region_cells << ",\n"
           << "  \"stable_slope_remove_protection\": "
           << (config.stable_slope_remove_protection ? "true" : "false") << ",\n"
           << "  \"stable_slope_remove_radius_cells\": "
           << config.stable_slope_remove_radius_cells << ",\n"
           << "  \"stable_slope_remove_min_cells\": "
           << config.stable_slope_remove_min_cells << ",\n"
           << "  \"stable_slope_remove_max_plane_rmse_m\": "
           << config.stable_slope_remove_max_plane_rmse_m << ",\n"
           << "  \"stable_slope_remove_max_residual_m\": "
           << config.stable_slope_remove_max_residual_m << ",\n"
           << "  \"stable_slope_remove_min_protected_ratio\": "
           << config.stable_slope_remove_min_protected_ratio << ",\n"
           << "  \"local_surface_overlap_remove_protection\": "
           << (config.local_surface_overlap_remove_protection ? "true" : "false") << ",\n"
           << "  \"local_surface_overlap_radius_cells\": "
           << config.local_surface_overlap_radius_cells << ",\n"
           << "  \"local_surface_overlap_min_samples\": "
           << config.local_surface_overlap_min_samples << ",\n"
           << "  \"local_surface_overlap_min_keyframes\": "
           << config.local_surface_overlap_min_keyframes << ",\n"
           << "  \"local_surface_overlap_max_distance_m\": "
           << config.local_surface_overlap_max_distance_m << ",\n"
           << "  \"local_surface_overlap_min_protected_ratio\": "
           << config.local_surface_overlap_min_protected_ratio << ",\n"
           << "  \"max_prior_low_support_points_per_remove_cell\": "
           << config.max_prior_low_support_points_per_remove_cell << ",\n"
           << "  \"max_prior_low_support_ratio_per_remove_cell\": "
           << config.max_prior_low_support_ratio_per_remove_cell << ",\n"
           << "  \"offline_refresh_prior_after_ack\": "
           << (config.offline_refresh_prior_after_ack ? "true" : "false") << ",\n"
           << "  \"min_add_cell_points\": " << config.min_add_cell_points << ",\n"
           << "  \"min_add_keyframes\": " << config.min_add_keyframes << ",\n"
           << "  \"min_add_region_cells\": " << config.min_add_region_cells << ",\n"
           << "  \"add_neighbor_radius_cells\": " << config.add_neighbor_radius_cells << ",\n"
           << "  \"add_b_only_neighbor_cells\": "
           << (config.add_b_only_neighbor_cells ? "true" : "false") << ",\n"
           << "  \"add_surface_percentile\": " << config.add_surface_percentile << ",\n"
           << "  \"add_surface_band_m\": " << config.add_surface_band_m << ",\n"
           << "  \"add_surface_regularize_output\": false,\n"
           << "  \"add_surface_fill_holes\": "
           << (config.add_surface_fill_holes ? "true" : "false") << ",\n"
           << "  \"add_surface_fill_enclosed_holes\": "
           << (config.add_surface_fill_enclosed_holes ? "true" : "false") << ",\n"
           << "  \"add_surface_resample_observed_cells\": false,\n"
           << "  \"add_surface_fill_grid_m\": 0.20,\n"
           << "  \"add_surface_local_low_radius_cells\": 8,\n"
           << "  \"add_surface_max_above_local_low_m\": 0.45,\n"
           << "  \"add_surface_fill_closing_radius_cells\": "
           << config.add_surface_fill_closing_radius_cells << ",\n"
           << "  \"add_surface_fill_support_radius_cells\": "
           << config.add_surface_fill_support_radius_cells << ",\n"
           << "  \"add_surface_fill_min_support_cells\": "
           << config.add_surface_fill_min_support_cells << ",\n"
           << "  \"add_surface_fill_max_component_cells\": "
           << config.add_surface_fill_max_component_cells << ",\n"
           << "  \"add_surface_fill_max_height_range_m\": "
           << config.add_surface_fill_max_height_range_m << ",\n"
           << "  \"add_surface_fill_max_new_points_ratio\": "
           << config.add_surface_fill_max_new_points_ratio << ",\n"
           << "  \"add_weak_hole_max_prior_points\": "
           << config.add_weak_hole_max_prior_points << ",\n"
           << "  \"add_weak_hole_max_prior_to_current_ratio\": "
           << config.add_weak_hole_max_prior_to_current_ratio << ",\n"
           << "  \"add_hole_remove_support_radius_cells\": "
           << config.add_hole_remove_support_radius_cells << ",\n"
           << "  \"add_surface_min_secondary_component_cells\": 80,\n"
           << "  \"add_surface_secondary_max_above_primary_m\": 0.50,\n"
           << "  \"add_surface_neighbor_consistency_radius_cells\": "
           << config.add_surface_neighbor_consistency_radius_cells << ",\n"
           << "  \"add_surface_neighbor_consistency_min_cells\": "
           << config.add_surface_neighbor_consistency_min_cells << ",\n"
           << "  \"add_surface_neighbor_reference_percentile\": "
           << config.add_surface_neighbor_reference_percentile << ",\n"
           << "  \"add_surface_max_above_neighbor_low_m\": "
           << config.add_surface_max_above_neighbor_low_m << ",\n"
           << "  \"merged_add_surface_max_above_local_low_m\": 1.0,\n"
           << "  \"merged_add_surface_height_iterations\": "
           << config.merged_add_surface_height_iterations << ",\n"
           << "  \"add_surface_temporal_min_support_batches\": "
           << config.add_surface_temporal_min_support_batches << ",\n"
           << "  \"add_surface_temporal_match_tolerance_m\": "
           << config.add_surface_temporal_match_tolerance_m << ",\n"
           << "  \"add_surface_temporal_anchor_radius_cells\": "
           << config.add_surface_temporal_anchor_radius_cells << ",\n"
           << "  \"add_surface_temporal_anchor_min_cells\": "
           << config.add_surface_temporal_anchor_min_cells << ",\n"
           << "  \"add_surface_temporal_anchor_percentile\": "
           << config.add_surface_temporal_anchor_percentile << ",\n"
           << "  \"add_surface_max_above_temporal_anchor_m\": "
           << config.add_surface_max_above_temporal_anchor_m << ",\n"
           << "  \"protect_direct_remove_slope_cells\": "
           << (config.protect_direct_remove_slope_cells ? "true" : "false") << ",\n"
           << "  \"direct_remove_slope_radius_cells\": "
           << config.direct_remove_slope_radius_cells << ",\n"
           << "  \"direct_remove_slope_min_cells\": "
           << config.direct_remove_slope_min_cells << ",\n"
           << "  \"direct_remove_slope_max_plane_rmse_m\": "
           << config.direct_remove_slope_max_plane_rmse_m << ",\n"
           << "  \"direct_remove_slope_max_residual_m\": "
           << config.direct_remove_slope_max_residual_m << ",\n"
           << "  \"require_line_of_sight_for_remove\": false,\n"
           << "  \"ray_visibility_radius_m\": 0.60,\n"
           << "  \"ray_clearance_m\": 0.20,\n"
           << "  \"prior_crop_enabled\": " << (config.no_prior_crop ? "false" : "true") << ",\n"
           << "  \"keyframe_leaf_size_m\": " << config.keyframe_leaf_size_m << ",\n"
           << "  \"add_observation_leaf_size_m\": "
           << config.add_observation_leaf_size_m << ",\n"
           << "  \"prior_points_read\": " << stats.prior_points_read << ",\n"
           << "  \"prior_points_used\": " << stats.prior_points_used << ",\n"
           << "  \"cloud_messages_in_window\": " << stats.cloud_messages_in_window << ",\n"
           << "  \"keyframes_saved\": " << stats.keyframes_saved << ",\n"
           << "  \"detections_run\": " << stats.detections_run << ",\n"
           << "  \"detection_total_support_refine_candidate_cells\": "
           << stats.support_refine_candidate_cells << ",\n"
           << "  \"detection_total_support_refine_neighbor_cells\": "
           << stats.support_refine_neighbor_cells << ",\n"
           << "  \"detection_total_support_refine_confirmed_cells\": "
           << stats.support_refine_confirmed_cells << ",\n"
           << "  \"detection_total_boundary_refine_candidate_cells\": "
           << stats.boundary_refine_candidate_cells << ",\n"
           << "  \"detection_total_boundary_refine_cells\": "
           << stats.boundary_refine_cells << ",\n"
           << "  \"detection_total_boundary_refine_remove_updates\": "
           << stats.boundary_refine_remove_updates << ",\n"
           << "  \"detection_total_boundary_refine_add_cells\": "
           << stats.boundary_refine_add_cells << ",\n"
           << "  \"detection_total_residual_cleanup_candidate_cells\": "
           << stats.residual_cleanup_candidate_cells << ",\n"
           << "  \"detection_total_residual_cleanup_accepted_cells\": "
           << stats.residual_cleanup_accepted_cells << ",\n"
           << "  \"detection_total_residual_cleanup_remove_updates\": "
           << stats.residual_cleanup_remove_updates << ",\n"
           << "  \"detection_total_residual_cleanup_add_cells\": "
           << stats.residual_cleanup_add_cells << ",\n"
           << "  \"detection_total_stable_slope_protected_cells\": "
           << stats.stable_slope_protected_cells << ",\n"
           << "  \"detection_total_stable_slope_protected_remove_points\": "
           << stats.stable_slope_protected_remove_points << ",\n"
           << "  \"detection_total_local_surface_overlap_protected_cells\": "
           << stats.local_surface_overlap_protected_cells << ",\n"
           << "  \"detection_total_local_surface_overlap_protected_remove_points\": "
           << stats.local_surface_overlap_protected_remove_points << ",\n"
           << "  \"detection_total_prior_low_support_protected_cells\": "
           << stats.prior_low_support_protected_cells << ",\n"
           << "  \"detection_total_prior_low_support_protected_remove_points\": "
           << stats.prior_low_support_protected_remove_points << ",\n"
           << "  \"detection_total_add_recent_observation_cells\": "
           << stats.add_recent_observation_cells << ",\n"
           << "  \"detection_total_add_observation_points_scanned\": "
           << stats.add_observation_points_scanned << ",\n"
           << "  \"detection_total_add_observation_points_in_domain\": "
           << stats.add_observation_points_in_domain << ",\n"
           << "  \"detection_total_add_observation_cells\": "
           << stats.add_observation_cells << ",\n"
           << "  \"detection_total_add_sparse_remove_cells\": "
           << stats.add_sparse_remove_cells << ",\n"
           << "  \"detection_total_add_neighbor_support_cells\": "
           << stats.add_neighbor_support_cells << ",\n"
           << "  \"detection_total_add_b_only_neighbor_cells\": "
           << stats.add_b_only_neighbor_cells << ",\n"
           << "  \"detection_total_add_enclosed_hole_candidate_cells\": "
           << stats.add_enclosed_hole_candidate_cells << ",\n"
           << "  \"detection_total_add_enclosed_hole_cells\": "
           << stats.add_enclosed_hole_cells << ",\n"
           << "  \"detection_total_add_weak_hole_candidate_cells\": "
           << stats.add_weak_hole_candidate_cells << ",\n"
           << "  \"detection_total_add_weak_hole_height_rejected_cells\": "
           << stats.add_weak_hole_height_rejected_cells << ",\n"
           << "  \"detection_total_add_weak_hole_cells\": "
           << stats.add_weak_hole_cells << ",\n"
           << "  \"detection_total_add_hole_remove_updates\": "
           << stats.add_hole_remove_updates << ",\n"
           << "  \"detection_total_add_hole_add_updates\": "
           << stats.add_hole_add_updates << ",\n"
           << "  \"keyframe_points_kept\": " << stats.keyframe_points_kept << ",\n"
           << "  \"add_observation_points_kept\": "
           << stats.add_observation_points_kept << ",\n"
           << "  \"raw_points_seen\": " << stats.raw_points_seen << ",\n"
           << "  \"raw_points_intensity_filtered\": " << stats.raw_points_intensity_filtered << ",\n"
           << "  \"point_time_field_found\": " << (stats.point_time_field_found ? "true" : "false") << ",\n"
           << "  \"total_batches\": " << outputs.size() << ",\n"
           << "  \"total_removed_points\": " << total_removed << ",\n"
           << "  \"total_added_points\": " << total_added << ",\n"
           << "  \"total_add_surface_raw_points\": " << total_add_surface_raw_points << ",\n"
           << "  \"total_add_observed_input_points\": "
           << total_add_surface_raw_points << ",\n"
           << "  \"total_add_observed_batch_output_points\": "
           << total_add_surface_regularized_points << ",\n"
           << "  \"total_add_observed_xy_duplicates_discarded\": "
           << total_add_surface_xy_duplicates_discarded << ",\n"
           << "  \"total_add_synthetic_points\": 0,\n"
           << "  \"total_add_coordinates_adjusted_points\": 0,\n"
           << "  \"total_add_surface_regularized_points\": "
           << total_add_surface_regularized_points << ",\n"
           << "  \"total_add_surface_resampled_points\": 0,\n"
           << "  \"total_add_surface_fill_points\": " << total_add_surface_fill_points << ",\n"
           << "  \"total_add_observed_hole_fill_points\": "
           << total_add_surface_fill_points << ",\n"
           << "  \"total_add_surface_rejected_floating_points\": "
           << total_add_surface_rejected_floating_points << ",\n"
           << "  \"total_add_surface_protected_replacement_cells\": 0,\n"
           << "  \"total_add_surface_adjusted_replacement_cells\": 0,\n"
           << "  \"max_add_surface_replacement_height_adjustment_m\": 0,\n"
           << "  \"merged_root_removed_points\": "
           << merged_root_removed_points << ",\n"
           << "  \"merged_root_added_points\": "
           << merged_root_added_points << ",\n"
           << "  \"merged_root_observed_hole_fill_points\": "
           << merged_root_observed_hole_fill_points << ",\n"
           << "  \"discarded_temporal_add_layers\": "
           << discarded_temporal_add_layers << ",\n"
           << "  \"merged_add_rejected_floating_points\": "
           << merged_rejected_floating_points << ",\n"
           << "  \"merged_add_rejected_surface_cells\": "
           << merged_rejected_surface_cells << ",\n"
           << "  \"merged_add_temporally_supported_surface_cells\": "
           << merged_temporally_supported_surface_cells << ",\n"
           << "  \"merged_add_rejected_temporal_surface_cells\": "
           << merged_rejected_temporal_surface_cells << ",\n"
           << "  \"merged_add_rejected_temporal_candidates\": "
           << merged_rejected_temporal_candidates << ",\n"
           << "  \"merged_add_direct_remove_surface_cells\": "
           << merged_direct_remove_surface_cells << ",\n"
           << "  \"merged_add_protected_direct_remove_slope_cells\": "
           << merged_protected_direct_remove_slope_cells << ",\n"
           << "  \"merged_add_protected_direct_remove_slope_candidates\": "
           << merged_protected_direct_remove_slope_candidates << ",\n"
           << "  \"merged_height_adjusted_cells\": "
           << merged_height_adjusted_cells << ",\n"
           << "  \"merged_max_height_adjustment_m\": "
           << merged_max_height_adjustment_m << ",\n"
           << "  \"merged_add_policy\": \""
           << (config.single_output_merged
                   ? (config.add_surface_neighbor_consistency_radius_cells > 0
                          ? "latest-per-cell observed surface band, optional iterative flat-site neighbor rejection, single-batch upper-layer rejection against multi-batch stable terrain, then nearest real observation per target XY voxel column"
                          : "latest-per-cell observed surface band, single-batch upper-layer rejection against multi-batch stable terrain, then nearest real observation per target XY voxel column")
                   : "not_applicable")
           << "\",\n"
           << "  \"removed_semantic\": \"Initial prior-map high-layer points whose stale-old weight crossed the remove threshold inside accepted temporal excavation cells or supported residual components; historical vehicle keyframes are temporal evidence only\",\n"
           << "  \"added_semantic\": \"Real vehicle-keyframe observations selected on primary replacement surfaces or restore-notebook hole cells; every point has same-cell or bounded-neighborhood exported-remove support, coordinates and provenance are preserved, and no synthetic fill or height adjustment is allowed\",\n"
           << "  \"crop_bounds\": {\n"
           << "    \"min_x\": " << crop_bounds.min.x << ", \"max_x\": " << crop_bounds.max.x << ",\n"
           << "    \"min_y\": " << crop_bounds.min.y << ", \"max_y\": " << crop_bounds.max.y << ",\n"
           << "    \"min_z\": " << crop_bounds.min.z << ", \"max_z\": " << crop_bounds.max.z << "\n"
           << "  },\n"
           << "  \"batches\": [\n";
    for (std::size_t i = 0; i < outputs.size(); ++i) {
        const BatchOutputRecord& record = outputs[i];
        output << "    {\n"
               << "      \"batch_id\": " << record.batch_id << ",\n"
               << "      \"label\": \"" << record.label << "\",\n"
               << "      \"batch_start_time\": " << record.start_time << ",\n"
               << "      \"batch_end_time\": " << record.end_time << ",\n"
               << "      \"removed_points\": " << record.removed_points << ",\n"
               << "      \"added_points\": " << record.added_points << ",\n"
               << "      \"add_surface_raw_points\": " << record.add_surface_raw_points << ",\n"
               << "      \"add_surface_regularized_points\": "
               << record.add_surface_regularized_points << ",\n"
               << "      \"add_surface_resampled_points\": 0,\n"
               << "      \"add_surface_fill_candidate_cells\": "
               << record.add_surface_fill_candidate_cells << ",\n"
               << "      \"add_surface_fill_rejected_cells\": "
               << record.add_surface_fill_rejected_cells << ",\n"
               << "      \"add_surface_fill_points\": "
               << record.add_surface_fill_points << ",\n"
               << "      \"add_surface_rejected_floating_points\": "
               << record.add_surface_rejected_floating_points << ",\n"
               << "      \"add_surface_xy_duplicates_discarded\": "
               << record.add_surface_xy_duplicates_discarded << ",\n"
               << "      \"add_surface_protected_replacement_cells\": 0,\n"
               << "      \"add_surface_adjusted_replacement_cells\": 0,\n"
               << "      \"add_surface_max_replacement_height_adjustment_m\": 0,\n"
               << "      \"removed_pcd\": \"" << record.removed_pcd.string() << "\",\n"
               << "      \"remove_metadata\": \"" << record.remove_metadata.string() << "\",\n"
               << "      \"added_pcd\": \"" << record.added_pcd.string() << "\",\n"
               << "      \"add_metadata\": \"" << record.add_metadata.string() << "\",\n"
               << "      \"summary_json\": \"" << record.summary_json.string() << "\"\n"
               << "    }";
        if (i + 1U < outputs.size()) output << ',';
        output << '\n';
    }
    output << "  ]\n"
           << "}\n";
}

} // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "run_car_detection_bag", ros::init_options::AnonymousName);

    try {
        Config config = parseArguments(argc, argv);
        if (!fs::exists(config.bag_path)) throw std::runtime_error("bag does not exist");
        const bool automatic_initial_prior = config.prior_ply.empty();
        const std::string requested_map_id = config.target_map_id;
        const std::string requested_version_id = config.target_version_id;
        fs::create_directories(config.output_dir);

        RunStatistics stats;
        const std::vector<OdomPose> odoms = loadOdometry(config, stats);
        if (odoms.empty()) throw std::runtime_error("no odometry read from bag");

        std::optional<BackendMapClient> backend_client;
        std::optional<BackendUpdateWindow> backend_window;
        auto synchronizeBackendWindow = [&](const std::string& map_id,
                                            const std::string& version_id) {
            BackendMapClientConfig backend_config;
            backend_config.mqtt_host = config.mqtt_host;
            backend_config.mqtt_port = config.mqtt_port;
            backend_config.mqtt_client_id = "openpit-car-" +
                (config.vehicle_id.empty() ? std::string("window-sync") : config.vehicle_id);
            backend_client.emplace(backend_config);
            backend_window.emplace();
            std::string backend_error;
            if (!backend_client->requestCurrentUpdateWindow(
                    map_id, version_id, *backend_window, backend_error)) {
                throw std::runtime_error(
                    "failed to synchronize backend update window: " + backend_error);
            }
            if (config.backend_auto_update &&
                config.accelerated_demo_source_window_s <= 0.0 &&
                config.backend_upload_lead_s >=
                    backend_window->duration_minutes * 60.0) {
                throw std::runtime_error(
                    "--backend_upload_lead must be shorter than the backend window");
            }
            config.export_interval_s = backend_window->duration_minutes * 60.0;
            if (config.accelerated_demo_source_window_s > 0.0) {
                config.export_interval_s = config.accelerated_demo_source_window_s;
            } else if (config.backend_auto_update) {
                const double now = std::chrono::duration<double>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                config.export_interval_s = std::max(
                    1.0, backend_window->end_time -
                    std::max(now, backend_window->start_time) -
                    config.backend_upload_lead_s);
            }
            config.duration_s = std::max(config.duration_s, config.export_interval_s);
            config.detector_parameters.export_interval_s = config.export_interval_s;
            refreshOdometryWindowStats(config, odoms, stats);
            std::cout << "backend update window synchronized: "
                      << backend_window->window_id << " ("
                      << backend_window->duration_minutes << " minutes)\n";
        };

        if (automatic_initial_prior) {
            synchronizeBackendWindow(requested_map_id, requested_version_id);
            const OdomPose& initial_odom = firstProcessingOdom(odoms, stats);
            const double prior_radius = automaticInitialPriorRadius(
                config, odoms, stats, initial_odom);
            const fs::path bootstrap_dir =
                fs::path(config.output_dir) / "backend_initial_prior";
            const fs::path prior_path = bootstrap_dir / "prior_map.ply";
            const fs::path metadata_path = bootstrap_dir / "metadata.json";
            const fs::path report_path = bootstrap_dir / "query_report.json";
            std::string query_task_id;
            std::string backend_error;
            BackendTaskState query_state;
            if (!backend_client->requestLocalPrior(
                    requested_map_id, requested_version_id,
                    initial_odom.pose.translation.x,
                    initial_odom.pose.translation.y,
                    initial_odom.pose.translation.z,
                    prior_radius, query_task_id, backend_error) ||
                !backend_client->waitForTask(query_task_id, query_state, backend_error) ||
                !backend_client->downloadTaskArtifact(
                    query_task_id, "point_cloud", prior_path, backend_error) ||
                !backend_client->downloadTaskArtifact(
                    query_task_id, "metadata", metadata_path, backend_error) ||
                !backend_client->downloadTaskArtifact(
                    query_task_id, "query_report", report_path, backend_error)) {
                throw std::runtime_error(
                    "automatic initial-prior query failed: " + backend_error);
            }
            config.prior_ply = prior_path.string();
            config.target_metadata_path = metadata_path.string();
            std::cout << "automatic initial prior downloaded: " << prior_path
                      << " (center=[" << initial_odom.pose.translation.x << ", "
                      << initial_odom.pose.translation.y << ", "
                      << initial_odom.pose.translation.z << "], radius="
                      << prior_radius << " m, task=" << query_task_id << ")\n";
        } else if (!fs::exists(config.prior_ply)) {
            throw std::runtime_error("prior PLY does not exist");
        }

        const std::optional<fs::path> resolved_metadata_path = resolveTargetMetadataPath(config);
        if (!resolved_metadata_path.has_value()) {
            throw std::runtime_error(
                "target VDB metadata is required for strict initial_vdb_builder alignment; "
                "pass --target_metadata or keep the vdb_query *_report.json beside --prior_ply");
        }
        if (!fs::exists(*resolved_metadata_path)) {
            throw std::runtime_error(
                "target metadata does not exist: " + resolved_metadata_path->string());
        }
        auto target_contract = std::make_shared<const TargetCoordinateContract>(
            loadTargetCoordinateContract(*resolved_metadata_path));
        if (!requested_map_id.empty() && requested_map_id != target_contract->map_id) {
            throw std::runtime_error(
                "--map_id does not match downloaded/provided metadata map_id");
        }
        if (!requested_version_id.empty() &&
            requested_version_id != target_contract->version_id) {
            throw std::runtime_error(
                "--version_id does not match downloaded/provided metadata version_id");
        }
        config.target_metadata_path = target_contract->metadata_path;
        config.target_map_id = target_contract->map_id;
        config.target_version_id = target_contract->version_id;
        config.target_voxel_size = target_contract->voxel_size;
        config.target_origin_x = target_contract->origin_x;
        config.target_origin_y = target_contract->origin_y;
        config.target_origin_z = target_contract->origin_z;
        std::unique_ptr<BackendAutoUpdateSession> backend_session;
        if (config.sync_backend_window) {
            if (!backend_client || !backend_window) {
                synchronizeBackendWindow(
                    config.target_map_id, config.target_version_id);
            }
            if (config.backend_auto_update) {
                backend_session = std::make_unique<BackendAutoUpdateSession>(
                    std::move(*backend_client), std::move(*backend_window), config);
                std::cout << "backend automatic update enabled for vehicle: "
                          << config.vehicle_id << '\n';
                if (config.accelerated_demo_source_window_s > 0.0) {
                    std::cout << "accelerated single-vehicle demo: source window "
                              << config.accelerated_demo_source_window_s
                              << " s -> logical backend window "
                              << backend_session->window.duration_minutes * 60
                              << " s; processing deadline "
                              << config.window_processing_deadline_s << " s\n";
                }
            }
        }
        // Vehicle keyframe points are already motion-compensated into the map
        // frame. Keep those observed coordinates unchanged; target VDB metadata
        // is used only for voxel identity and alignment validation.
        config.detector_parameters.world_point_aligner = {};

        std::cout << "bag: " << config.bag_path << '\n'
                  << "prior ply: " << config.prior_ply << '\n'
                  << "target metadata: " << config.target_metadata_path << '\n'
                  << "target map/version: " << config.target_map_id
                  << "/" << config.target_version_id << '\n'
                  << "target voxel_size/origin: " << config.target_voxel_size
                  << " / [" << config.target_origin_x
                  << ", " << config.target_origin_y
                  << ", " << config.target_origin_z << "]\n"
                  << "output dir: " << config.output_dir << '\n'
                  << "detector mode: " << kDetectorMode << '\n'
                  << "lidar extrinsic mode: tf\n"
                  << "save every cloud as keyframe: "
                  << (config.save_every_cloud_as_keyframe ? "true" : "false") << '\n'
                  << "keyframe distance: " << config.keyframe_distance_m << " m\n"
                  << "keyframe angle: " << config.keyframe_angle_rad << " rad\n"
                  << "keyframe time fallback: " << config.keyframe_time_interval_s << " s\n"
                  << "start offset: " << config.start_offset_s << " s\n"
                  << "detection/add observation leaf: "
                  << config.keyframe_leaf_size_m << "/"
                  << config.add_observation_leaf_size_m << " m\n"
                  << "detection interval: " << config.detection_interval_s << " s\n"
                  << "export interval: " << config.export_interval_s << " s\n"
                  << "accelerated demo source window: "
                  << config.accelerated_demo_source_window_s << " s\n"
                  << "window processing deadline: "
                  << config.window_processing_deadline_s << " s\n";
        if (!config.excluded_intensity_values.empty()) {
            std::cout << "excluded intensity values:";
            for (const double value : config.excluded_intensity_values) {
                std::cout << ' ' << value;
            }
            std::cout << '\n';
        }

        CropBounds crop_bounds;
        if (!config.no_prior_crop) {
            crop_bounds = buildCropBounds(odoms, config, stats);
            if (!crop_bounds.valid) throw std::runtime_error("failed to build crop bounds from odometry");
        }
        if (crop_bounds.valid) {
            std::cout << "crop x:[" << crop_bounds.min.x << ", " << crop_bounds.max.x
                      << "] y:[" << crop_bounds.min.y << ", " << crop_bounds.max.y
                      << "] z:[" << crop_bounds.min.z << ", " << crop_bounds.max.z << "]\n";
        } else {
            std::cout << "prior crop: disabled; reading full prior PLY\n";
        }

        const std::vector<PointXYZ> prior_points = readBinaryPlyXYZ(config.prior_ply, crop_bounds, stats);
        std::cout << "prior points read: " << stats.prior_points_read
                  << ", prior points used: " << stats.prior_points_used << '\n';
        if (prior_points.empty()) throw std::runtime_error("prior map is empty");

        stats.world_z_offset_applied_m = config.world_z_offset_m;
        if (config.alignment_check_enabled || config.auto_z_alignment_enabled) {
            const AlignmentCheckResult initial_alignment = runPriorAlignmentCheck(
                config,
                odoms,
                prior_points,
                *target_contract,
                stats);
            storeAlignmentCheckResult(initial_alignment, stats);
            stats.alignment_initial_median_dz_m = initial_alignment.median_dz_m;
            std::cout << "alignment check initial: matched=" << initial_alignment.matched_points
                      << "/" << initial_alignment.sampled_points
                      << ", median dz=" << initial_alignment.median_dz_m
                      << " m, p05/p95=[" << initial_alignment.p05_dz_m
                      << ", " << initial_alignment.p95_dz_m << "]"
                      << ", below/above ratios=[" << initial_alignment.below_prior_min_ratio
                      << ", " << initial_alignment.above_prior_max_ratio << "]\n";

            if (config.auto_z_alignment_enabled) {
                if (initial_alignment.matched_points < config.alignment_check_min_matched_points) {
                    throw std::runtime_error(
                        "auto z alignment cannot estimate a stable offset: not enough matched points");
                }
                const double z_offset_delta = -initial_alignment.median_dz_m;
                config.world_z_offset_m += z_offset_delta;
                stats.alignment_auto_z_applied = true;
                stats.alignment_estimated_z_offset_m = z_offset_delta;
                stats.world_z_offset_applied_m = config.world_z_offset_m;
                std::cout << "auto z alignment: applying offset delta "
                          << z_offset_delta << " m, final world_z_offset="
                          << config.world_z_offset_m << " m\n";

                const AlignmentCheckResult corrected_alignment = runPriorAlignmentCheck(
                    config,
                    odoms,
                    prior_points,
                    *target_contract,
                    stats);
                storeAlignmentCheckResult(corrected_alignment, stats);
                std::cout << "alignment check corrected: matched="
                          << corrected_alignment.matched_points
                          << "/" << corrected_alignment.sampled_points
                          << ", median dz=" << corrected_alignment.median_dz_m
                          << " m, p05/p95=[" << corrected_alignment.p05_dz_m
                          << ", " << corrected_alignment.p95_dz_m << "]"
                          << ", below/above ratios=["
                          << corrected_alignment.below_prior_min_ratio
                          << ", " << corrected_alignment.above_prior_max_ratio << "]\n";
            }

            if (!stats.alignment_check_passed) {
                std::ostringstream error;
                error << "keyframe/prior alignment check failed"
                      << ": matched=" << stats.alignment_matched_points
                      << ", median_dz=" << stats.alignment_median_dz_m
                      << " m, abs_median_dz=" << stats.alignment_abs_median_dz_m
                      << " m, below_prior_min_ratio="
                      << stats.alignment_below_prior_min_ratio
                      << ", above_prior_max_ratio="
                      << stats.alignment_above_prior_max_ratio
                      << ". Refuse to export remove because static terrain is not aligned.";
                throw std::runtime_error(error.str());
            }
        }

        std::vector<TerrainChangeBatch> batches = processBag(
            config, odoms, prior_points, stats, backend_session.get());
        if (batches.empty()) {
            throw std::runtime_error("no terrain change batch was produced");
        }

        const fs::path output_dir(config.output_dir);
        if (config.single_output_merged) {
            std::size_t merged_removed = 0U;
            std::size_t merged_added = 0U;
            std::size_t merged_observed_hole_fill = 0U;
            std::size_t discarded_temporal_add_layers = 0U;
            std::size_t merged_rejected_floating_points = 0U;
            std::size_t merged_rejected_surface_cells = 0U;
            std::size_t merged_temporally_supported_surface_cells = 0U;
            std::size_t merged_rejected_temporal_surface_cells = 0U;
            std::size_t merged_rejected_temporal_candidates = 0U;
            std::size_t merged_direct_remove_surface_cells = 0U;
            std::size_t merged_protected_direct_remove_slope_cells = 0U;
            std::size_t merged_protected_direct_remove_slope_candidates = 0U;
            std::size_t merged_height_adjusted_cells = 0U;
            double merged_max_height_adjustment_m = 0.0;
            const std::vector<BatchOutputRecord> outputs =
                writeMergedRootOutputsWithDebugBatches(
                    output_dir,
                    config,
                    crop_bounds,
                    stats,
                    batches,
                    merged_removed,
                    merged_added,
                    merged_observed_hole_fill,
                    discarded_temporal_add_layers,
                    merged_rejected_floating_points,
                    merged_rejected_surface_cells,
                    merged_temporally_supported_surface_cells,
                    merged_rejected_temporal_surface_cells,
                    merged_rejected_temporal_candidates,
                    merged_direct_remove_surface_cells,
                    merged_protected_direct_remove_slope_cells,
                    merged_protected_direct_remove_slope_candidates,
                    merged_height_adjusted_cells,
                    merged_max_height_adjustment_m);
            writeRunSummaryJson(
                output_dir / "summary.json",
                config,
                crop_bounds,
                stats,
                outputs,
                merged_removed,
                merged_added,
                merged_observed_hole_fill,
                discarded_temporal_add_layers,
                merged_rejected_floating_points,
                merged_rejected_surface_cells,
                merged_temporally_supported_surface_cells,
                merged_rejected_temporal_surface_cells,
                merged_rejected_temporal_candidates,
                merged_direct_remove_surface_cells,
                merged_protected_direct_remove_slope_cells,
                merged_protected_direct_remove_slope_candidates,
                merged_height_adjusted_cells,
                merged_max_height_adjustment_m);

            std::cout << "merged output batches: " << outputs.size() << '\n'
                      << "removed points: " << merged_removed << '\n'
                      << "added final-surface points: " << merged_added << '\n'
                      << "observed hole-fill points: "
                      << merged_observed_hole_fill << '\n'
                      << "discarded temporal add layers: "
                      << discarded_temporal_add_layers << '\n'
                      << "rejected floating add points/cells: "
                      << merged_rejected_floating_points << "/"
                      << merged_rejected_surface_cells << '\n'
                      << "temporal stable/rejected cells, rejected candidates: "
                      << merged_temporally_supported_surface_cells << "/"
                      << merged_rejected_temporal_surface_cells << ", "
                      << merged_rejected_temporal_candidates << '\n'
                      << "direct-remove/protected slope cells, candidates: "
                      << merged_direct_remove_surface_cells << "/"
                      << merged_protected_direct_remove_slope_cells << ", "
                      << merged_protected_direct_remove_slope_candidates << '\n'
                      << "merged height-adjusted cells: "
                      << merged_height_adjusted_cells
                      << ", max adjustment: "
                      << merged_max_height_adjustment_m << " m\n"
                      << "removed PCD: " << (output_dir / "removed_points.pcd") << '\n'
                      << "added PCD: " << (output_dir / "added_points.pcd") << '\n'
                      << "debug batch dir: " << (output_dir / "debug_batches") << '\n';
        } else if (config.multi_batch_output || batches.size() > 1U) {
            const std::vector<BatchOutputRecord> outputs =
                writeMultiBatchOutputs(output_dir, config, crop_bounds, stats, batches);
            writeRunSummaryJson(output_dir / "summary.json", config, crop_bounds, stats, outputs);
            std::cout << "batches exported: " << outputs.size() << '\n';
            for (const BatchOutputRecord& record : outputs) {
                std::cout << "batch " << record.batch_id
                          << " (" << record.label << ") removed points: "
                          << record.removed_points
                          << ", added points: " << record.added_points
                          << ", remove PCD: " << record.removed_pcd
                          << ", add PCD: " << record.added_pcd << '\n';
            }
        } else {
            const TerrainChangeBatch& batch = batches.front();
            writePcdBinaryXyz(output_dir / "removed_points.pcd", batch.removed_points);
            writeRemoveMetadataJsonl(output_dir / "remove_metadata.jsonl", batch.remove_metadata);
            writePcdBinaryXyz(output_dir / "added_points.pcd", batch.added_points);
            writeAddMetadataJsonl(output_dir / "add_metadata.jsonl", batch.add_metadata);
            std::vector<fs::path> stale_paths{
                output_dir / "debug_stable_detection.json",
            };
            for (const fs::path& stale_add_path : stale_paths) {
                std::error_code remove_error;
                fs::remove(stale_add_path, remove_error);
                if (remove_error) {
                    std::cerr << "[WARN] failed to remove stale output "
                              << stale_add_path << ": " << remove_error.message() << '\n';
                }
            }
            writeSummaryJson(output_dir / "summary.json", config, crop_bounds, stats, batch);

            std::cout << "batch id: " << batch.batch_id << '\n'
                      << "batch window: [" << batch.start_time << ", " << batch.end_time << "]\n"
                      << "removed points: " << batch.removed_points.size() << '\n'
                      << "added points: " << batch.added_points.size() << '\n'
                      << "removed PCD: " << (output_dir / "removed_points.pcd") << '\n'
                      << "added PCD: " << (output_dir / "added_points.pcd") << '\n';
        }
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << '\n';
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
