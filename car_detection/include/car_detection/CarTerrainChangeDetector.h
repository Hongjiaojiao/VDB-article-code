#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace car_detection {

enum class TerrainKeyframeSource {
    PriorMap,
    VehicleLidar,
};

enum class CloudType {
    Full,
    Corner,
    Surf,
};

enum class OldPointState {
    Active,
    StaleOld,
    RejectedNonTerrain,
};

enum class HeightAxis {
    X,
    NegativeX,
    Y,
    NegativeY,
    Z,
    NegativeZ,
};

struct PointXYZ {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    std::uint8_t rgb_r{255};
    std::uint8_t rgb_g{255};
    std::uint8_t rgb_b{255};
    bool has_rgb{false};
};

struct Pose3D {
    std::array<double, 9> rotation{1.0, 0.0, 0.0,
                                   0.0, 1.0, 0.0,
                                   0.0, 0.0, 1.0};
    PointXYZ translation;

    static Pose3D identity();
    static Pose3D fromYaw(double yaw_radians, PointXYZ translation = {});
    PointXYZ transformPoint(const PointXYZ& point) const;
};

struct Bounds3D {
    PointXYZ min;
    PointXYZ max;
    bool valid{false};
};

struct GridIndex {
    int u{0};
    int v{0};

    bool operator==(const GridIndex& other) const {
        return u == other.u && v == other.v;
    }
    bool operator<(const GridIndex& other) const {
        if (u != other.u) return u < other.u;
        return v < other.v;
    }
};

struct GridIndexHash {
    std::size_t operator()(const GridIndex& index) const;
};

struct OldPointKey {
    int keyframe_id{0};
    CloudType cloud_type{CloudType::Full};
    std::size_t point_index{0};

    bool operator==(const OldPointKey& other) const {
        return keyframe_id == other.keyframe_id
            && cloud_type == other.cloud_type
            && point_index == other.point_index;
    }
    bool operator<(const OldPointKey& other) const {
        if (keyframe_id != other.keyframe_id) return keyframe_id < other.keyframe_id;
        if (cloud_type != other.cloud_type) {
            return static_cast<int>(cloud_type) < static_cast<int>(other.cloud_type);
        }
        return point_index < other.point_index;
    }
};

struct OldPointKeyHash {
    std::size_t operator()(const OldPointKey& key) const;
};

struct TerrainChangeRoiDebugRecord {
    int snapshot_id{0};
    double observation_time{0.0};
    GridIndex cell;
    double h_recent{0.0};
    double h_history{0.0};
    double lower_time{0.0};
    double upper_time{0.0};
    std::size_t lower_source_count{0};
    std::size_t upper_source_count{0};
    std::size_t lower_vehicle_points{0};
    std::size_t lower_vehicle_keyframes{0};
    std::size_t removed_count{0};
    std::size_t old_count{0};
    bool residual_cleanup{false};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::PriorMap};
    int keyframe_id{0};
    std::size_t point_index{0};
    PointXYZ point;
    double point_weight{1.0};
    std::size_t point_confirmations{0};
    double suggested_weight{1.0};
};

struct TerrainChangeParameters {
    double keyframe_distance_m{1.0};
    double keyframe_angle_degrees{5.0};
    double keyframe_time_interval_s{0.0};
    double detection_interval_s{5.0};
    double export_interval_s{300.0};
    double recent_time_window_s{10.0};
    double surrounding_keyframe_search_radius_m{50.0};

    double grid_resolution_m{1.0};
    HeightAxis height_axis{HeightAxis::Z};
    double tau_down_m{0.25};
    double layer_band_m{0.15};
    double write_band_m{0.15};
    double min_layer_time_separation_s{1.0};

    std::size_t min_vehicle_keyframes{1};
    std::size_t min_active_keyframes{2};
    std::size_t min_cell_points{2};
    std::size_t min_layer_points{5};
    std::size_t min_current_support_points{1};
    std::size_t min_current_support_keyframes{1};
    std::size_t required_cell_confirmations{2};
    std::size_t min_region_cells{10};
    double min_region_area_m2{0.0};
    std::size_t min_removed_points_per_cell{1};
    double min_removed_ratio_per_cell{0.0};
    double remove_clearance_m{0.0};
    int remove_support_neighbor_cells{1};
    double remove_support_surface_percentile{20.0};
    int boundary_refine_cells{2};
    bool residual_cleanup_enabled{true};
    int residual_cleanup_near_change_cells{4};
    std::size_t residual_cleanup_min_region_cells{1};
    bool stable_slope_remove_protection_enabled{true};
    int stable_slope_remove_radius_cells{5};
    std::size_t stable_slope_remove_min_cells{6};
    double stable_slope_remove_max_plane_rmse_m{0.50};
    double stable_slope_remove_max_residual_m{0.50};
    double stable_slope_remove_min_protected_ratio{0.60};
    bool local_surface_overlap_remove_protection_enabled{true};
    int local_surface_overlap_radius_cells{1};
    std::size_t local_surface_overlap_min_samples{8};
    std::size_t local_surface_overlap_min_keyframes{2};
    double local_surface_overlap_max_distance_m{0.75};
    double local_surface_overlap_min_protected_ratio{0.45};
    std::size_t max_prior_low_support_points_per_remove_cell{8};
    double max_prior_low_support_ratio_per_remove_cell{0.30};
    // map_update removes exact voxels from the loaded prior VDB. Historical
    // vehicle keyframes remain temporal evidence, but are not valid remove
    // output unless a caller explicitly opts into pseudocode-only behavior.
    bool remove_output_prior_map_only{true};

    std::function<PointXYZ(const PointXYZ&)> world_point_aligner;
    std::function<void(const TerrainChangeRoiDebugRecord&)> debug_roi_callback;

    double weight_drop_per_confirmation{0.10};
    double remove_output_weight_max{0.90};
    double remove_stale_weight_max{std::numeric_limits<double>::quiet_NaN()};
    double min_feature_weight{0.0};
    std::size_t min_remove_confirmations{2};
    std::size_t min_add_confirmations{1};
    std::size_t min_add_cell_points{2};
    std::size_t min_add_keyframes{1};
    std::size_t min_add_region_cells{1};
    // Observed hole filling mirrors the restore notebook: enclosed prior-map
    // holes and sparse-prior weak holes may contribute real vehicle points
    // near an accepted change region. It never synthesizes coordinates.
    int add_neighbor_radius_cells{1};
    bool add_b_only_neighbor_cells{false};
    double add_surface_percentile{20.0};
    double add_surface_band_m{0.35};
    bool add_observed_hole_fill_enabled{true};
    bool add_weak_hole_fill_enabled{true};
    bool add_enclosed_hole_fill_enabled{true};
    int add_hole_closing_radius_cells{0};
    int add_hole_support_radius_cells{4};
    std::size_t add_hole_min_directional_support_cells{4};
    std::size_t add_hole_min_prior_support_points{8};
    std::size_t add_hole_max_component_cells{400};
    double add_hole_height_tolerance_m{0.75};
    double add_hole_max_new_cells_ratio{4.0};
    std::size_t add_weak_hole_max_prior_points{4};
    double add_weak_hole_max_prior_to_current_ratio{0.25};
    int add_hole_remove_support_radius_cells{2};

    double candidate_timeout_s{60.0};

    std::string odometry_frame{"map"};
};

struct TerrainKeyframe {
    int keyframe_id{0};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};
    double time{0.0};
    Pose3D pose{Pose3D::identity()};

    std::vector<PointXYZ> full_cloud;
    // Detection may use a coarser cloud, while add output must retain denser
    // real observations. Indices in add metadata refer to this cache.
    std::vector<PointXYZ> add_observation_cloud;
    std::unordered_map<GridIndex, std::vector<std::size_t>, GridIndexHash>
        add_observation_indices_by_cell;
    std::vector<PointXYZ> corner_cloud;
    std::vector<PointXYZ> surf_cloud;

    Bounds3D map_bounds;
    std::string frame_id{"map"};
    bool fixed_reference{false};
    bool cloud_in_map_frame{false};
};

struct OldPointMaintenance {
    OldPointKey key;
    TerrainKeyframeSource source_type{TerrainKeyframeSource::PriorMap};
    PointXYZ point;
    double time{0.0};

    OldPointState state{OldPointState::Active};
    double valid_weight{1.0};
    std::size_t remove_confirmations{0};
    int last_update_epoch{-1};
    double last_remove_evidence_time{0.0};
    double remove_threshold_cross_time{-1.0};
    bool remove_exported{false};
    int pending_remove_batch_id{-1};

    std::string change_type{"CHANGE_NONE"};
    std::string change_role{"ROLE_NONE"};
    int region_id{-1};
};

struct CandidateCellTrack {
    std::size_t count{0};
    int last_snapshot_id{-1};
    double last_observed_time{0.0};
};

struct SnapshotPoint {
    int keyframe_id{0};
    std::size_t point_index{0};
    CloudType cloud_type{CloudType::Full};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};

    PointXYZ point;
    double time{0.0};
    OldPointState state{OldPointState::Active};
    double weight{1.0};
    std::size_t confirmations{0};
};

struct TerrainChangeDiagnostics {
    int snapshot_id{0};
    double stamp{0.0};
    std::size_t active_keyframes{0};
    std::size_t snapshot_points{0};
    std::size_t full_points{0};
    std::size_t grid_cells{0};
    std::size_t support_cells{0};
    std::size_t cells_considered{0};
    std::size_t cells_height_gap_pass{0};
    std::size_t cells_without_support{0};
    std::size_t cells_insufficient_removed{0};
    std::size_t cells_waiting_confirmation{0};
    std::size_t raw_candidate_cells{0};
    std::size_t confirmed_cells{0};
    std::size_t regions_total{0};
    std::size_t regions_accepted{0};
    std::size_t accepted_cells{0};
    std::size_t support_refine_candidate_cells{0};
    std::size_t support_refine_neighbor_cells{0};
    std::size_t support_refine_confirmed_cells{0};
    std::size_t boundary_refine_candidate_cells{0};
    std::size_t boundary_refine_cells{0};
    std::size_t boundary_refine_remove_updates{0};
    std::size_t boundary_refine_add_cells{0};
    std::size_t residual_cleanup_candidate_cells{0};
    std::size_t residual_cleanup_regions{0};
    std::size_t residual_cleanup_accepted_regions{0};
    std::size_t residual_cleanup_cells{0};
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
    std::size_t remove_updates{0};
    std::size_t add_candidate_cells{0};
    std::size_t add_output_cells{0};
    std::size_t add_rejected_small_region_cells{0};
    std::size_t add_updates{0};
};

struct TerrainChangeSnapshot {
    int snapshot_id{0};
    int current_keyframe_id{-1};
    double stamp{0.0};
    std::vector<SnapshotPoint> points;
    std::vector<int> active_vehicle_keyframe_ids;
};

struct RemoveEvidenceUpdate {
    int keyframe_id{0};
    std::size_t point_index{0};
    CloudType cloud_type{CloudType::Full};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::PriorMap};
    PointXYZ point;
    double point_time{0.0};
    int region_id{-1};
    std::string change_type{"CHANGE_EXCAVATION"};
    int confirmation_delta{1};
    double suggested_weight{1.0};
    int snapshot_id{0};
    double observation_time{0.0};
};

struct AddEvidenceUpdate {
    int keyframe_id{0};
    std::size_t point_index{0};
    CloudType cloud_type{CloudType::Full};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};
    PointXYZ point;
    double point_time{0.0};
    int region_id{-1};
    std::string change_type{"CHANGE_EXCAVATION"};
    std::string change_role{"ROLE_NEW_SURFACE"};
    bool replacement_for_remove{false};
    bool observed_hole_fill{false};
    int remove_support_radius_cells{0};
    int confirmation_delta{1};
    int snapshot_id{0};
    double observation_time{0.0};
};

struct TerrainChangeEvidenceUpdateArray {
    int snapshot_id{0};
    double observation_time{0.0};
    std::vector<RemoveEvidenceUpdate> remove_updates;
    std::vector<AddEvidenceUpdate> add_updates;
};

struct RemoveMetadata {
    TerrainKeyframeSource source_type{TerrainKeyframeSource::PriorMap};
    int keyframe_id{0};
    std::size_t point_index{0};
    double valid_weight{1.0};
    double remove_confidence{0.0};
    std::size_t confirmations{0};
    std::size_t independent_keyframes{0};
    double point_time{0.0};
    double last_evidence_time{0.0};
    int region_id{-1};
};

struct AddMetadata {
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};
    int keyframe_id{0};
    std::size_t point_index{0};
    std::size_t confirmations{0};
    double point_time{0.0};
    double first_evidence_time{0.0};
    double last_evidence_time{0.0};
    int region_id{-1};
    std::string change_type{"CHANGE_EXCAVATION"};
    std::string change_role{"ROLE_NEW_SURFACE"};
    bool replacement_for_remove{false};
    std::size_t supported_remove_points{0};
    bool observed_hole_fill{false};
    int remove_support_radius_cells{0};
};

struct AddPointMaintenance {
    OldPointKey key;
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};
    PointXYZ point;
    double time{0.0};

    std::size_t add_confirmations{0};
    int last_update_epoch{-1};
    double first_add_evidence_time{0.0};
    double last_add_evidence_time{0.0};
    double add_threshold_cross_time{-1.0};
    bool add_exported{false};
    int pending_add_batch_id{-1};

    std::string change_type{"CHANGE_EXCAVATION"};
    std::string change_role{"ROLE_NEW_SURFACE"};
    bool replacement_for_remove{false};
    bool observed_hole_fill{false};
    int remove_support_radius_cells{0};
    int region_id{-1};
};

struct TerrainChangeBatch {
    int batch_id{0};
    double start_time{0.0};
    double end_time{0.0};
    std::vector<PointXYZ> removed_points;
    std::vector<RemoveMetadata> remove_metadata;
    std::vector<OldPointKey> remove_keys;
    std::vector<PointXYZ> added_points;
    std::vector<AddMetadata> add_metadata;
    std::vector<OldPointKey> add_keys;
    // Observed-only post-processing counters. The legacy "regularized" name is
    // retained for the report schema, but the output remains an observed subset.
    std::size_t add_surface_raw_points{0};
    std::size_t add_surface_regularized_points{0};
    std::size_t add_surface_fill_candidate_cells{0};
    std::size_t add_surface_fill_rejected_cells{0};
    std::size_t add_surface_fill_points{0};
    std::size_t add_surface_rejected_floating_points{0};
    std::size_t add_surface_xy_duplicates_discarded{0};
};

struct BackendAckResult {
    bool known_batch{false};
    bool retry_required{false};
    bool refresh_prior_required{false};
};

class TerrainChangeFrontEnd {
public:
    explicit TerrainChangeFrontEnd(TerrainChangeParameters parameters = {});

    bool initializeSession(
        const std::vector<PointXYZ>& prior_map_cloud,
        double map_snapshot_time,
        const std::string& frame_id);

    void clear();
    bool ready() const { return terrain_change_ready_; }

    bool shouldSaveVehicleTerrainKeyframe(const Pose3D& current_pose) const;
    bool shouldSaveVehicleTerrainKeyframe(const Pose3D& current_pose, double current_time) const;
    int saveVehicleTerrainKeyframe(
        const std::vector<PointXYZ>& full_cloud,
        const std::vector<PointXYZ>& corner_cloud,
        const std::vector<PointXYZ>& surf_cloud,
        const Pose3D& current_pose,
        double current_time,
        bool cloud_already_in_map_frame = false,
        const std::vector<PointXYZ>& add_observation_cloud = {});

    std::optional<TerrainChangeEvidenceUpdateArray> detectIfNeeded();
    bool processDetectionIfNeeded();
    void applyEvidence(const TerrainChangeEvidenceUpdateArray& evidence_array);

    std::optional<TerrainChangeBatch> exportBatchIfNeeded(double current_time, bool force = false);
    BackendAckResult acknowledgeBatch(int batch_id, bool success);
    void setExportIntervalSeconds(double export_interval_s);

    const TerrainChangeParameters& parameters() const { return parameters_; }
    const std::vector<TerrainKeyframe>& keyframes() const { return terrain_change_keyframes_; }
    const std::unordered_map<OldPointKey, OldPointMaintenance, OldPointKeyHash>&
    oldPointMaintenance() const { return old_point_maintenance_; }
    const std::unordered_map<OldPointKey, AddPointMaintenance, OldPointKeyHash>&
    addPointMaintenance() const { return add_point_maintenance_; }
    std::size_t pendingBatchCount() const { return pending_batches_.size(); }
    const TerrainChangeDiagnostics& lastDiagnostics() const { return last_diagnostics_; }

private:
    struct HeightProjection {
        double h{0.0};
        double a{0.0};
        double b{0.0};
    };

    TerrainKeyframe buildPriorMapKeyframe(
        const std::vector<PointXYZ>& prior_map_cloud,
        double map_snapshot_time,
        const std::string& frame_id) const;
    void initializePriorPointStates(const TerrainKeyframe& prior_keyframe);
    std::vector<int> selectTerrainChangeActiveKeyframes(int current_vehicle_keyframe_id) const;
    bool canRunTerrainChangeDetection(const std::vector<int>& active_keyframes) const;
    TerrainChangeSnapshot buildTerrainChangeSnapshot(const std::vector<int>& active_keyframes);
    void appendPriorMapCloud(TerrainChangeSnapshot& snapshot, const TerrainKeyframe& prior_keyframe) const;
    void appendTerrainSnapshotCloud(
        TerrainChangeSnapshot& snapshot,
        int keyframe_id,
        CloudType cloud_type,
        const std::vector<PointXYZ>& cloud,
        const Pose3D& transform,
        bool cloud_in_map_frame) const;

    TerrainChangeEvidenceUpdateArray detectSnapshot(const TerrainChangeSnapshot& snapshot);
    void applyRemoveEvidence(
        const std::vector<RemoveEvidenceUpdate>& remove_updates,
        int current_epoch,
        int region_id,
        std::set<OldPointKey>& updated_keys);
    void applyAddEvidence(
        const std::vector<AddEvidenceUpdate>& add_updates,
        int current_epoch,
        int region_id,
        std::set<OldPointKey>& updated_keys);

    HeightProjection convertByHeightAxis(const PointXYZ& point) const;
    PointXYZ alignWorldPoint(const PointXYZ& point) const;
    Bounds3D computeAlignedTransformedBounds(
        const std::vector<PointXYZ>& points,
        const Pose3D& pose) const;
    GridIndex gridIndexForPoint(const PointXYZ& point) const;
    OldPointState pointStateAt(int keyframe_id, CloudType cloud_type, std::size_t point_index) const;
    double pointWeightAt(int keyframe_id, CloudType cloud_type, std::size_t point_index) const;
    std::size_t pointConfirmationAt(int keyframe_id, CloudType cloud_type, std::size_t point_index) const;
    bool oldPointStateParticipates(OldPointState state) const;

    TerrainChangeParameters parameters_;
    bool terrain_change_ready_{false};
    std::vector<TerrainKeyframe> terrain_change_keyframes_;
    std::unordered_map<OldPointKey, OldPointMaintenance, OldPointKeyHash> old_point_maintenance_;
    std::unordered_map<OldPointKey, AddPointMaintenance, OldPointKeyHash> add_point_maintenance_;
    std::unordered_map<GridIndex, CandidateCellTrack, GridIndexHash> candidate_cell_tracks_;
    std::unordered_map<int, TerrainChangeBatch> pending_batches_;
    TerrainChangeDiagnostics last_diagnostics_;

    int latest_vehicle_keyframe_id_{-1};
    int last_detection_vehicle_keyframe_id_{-1};
    double last_detection_time_{0.0};
    double batch_start_time_{0.0};
    int next_snapshot_id_{1};
    int next_region_id_{1};
    int next_batch_id_{1};
    int terrain_change_epoch_{0};
};

} // namespace car_detection
