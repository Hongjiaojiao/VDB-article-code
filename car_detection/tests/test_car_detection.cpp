#include "car_detection/CarTerrainChangeDetector.h"
#include "car_detection/ObservedAddPostProcessor.h"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

using namespace car_detection;

namespace {

TerrainChangeParameters pseudocodeParameters() {
    TerrainChangeParameters parameters;
    parameters.detection_interval_s = 0.0;
    parameters.export_interval_s = 0.0;
    parameters.recent_time_window_s = 100.0;
    parameters.surrounding_keyframe_search_radius_m = 20.0;
    parameters.grid_resolution_m = 1.0;
    parameters.tau_down_m = 0.5;
    parameters.layer_band_m = 0.05;
    parameters.write_band_m = 0.10;
    parameters.min_layer_time_separation_s = 0.1;
    parameters.required_cell_confirmations = 1;
    parameters.min_region_cells = 1;
    parameters.min_region_area_m2 = 0.0;
    parameters.min_cell_points = 2;
    parameters.min_layer_points = 1;
    parameters.min_active_keyframes = 2;
    parameters.min_vehicle_keyframes = 1;
    parameters.weight_drop_per_confirmation = 0.20;
    parameters.remove_output_weight_max = 0.90;
    parameters.min_remove_confirmations = 1;
    return parameters;
}

std::vector<PointXYZ> highLayer(double jitter = 0.0) {
    return {
        {0.10 + jitter, 0.10 + jitter, 1.0},
        {0.20 + jitter, 0.20 + jitter, 1.0},
    };
}

std::vector<PointXYZ> lowLayer(double jitter = 0.0) {
    return {
        {0.10 + jitter, 0.10 + jitter, 0.0},
        {0.20 + jitter, 0.20 + jitter, 0.0},
    };
}

bool samePoint(const PointXYZ& lhs, const PointXYZ& rhs) {
    return std::abs(lhs.x - rhs.x) < 1e-9
        && std::abs(lhs.y - rhs.y) < 1e-9
        && std::abs(lhs.z - rhs.z) < 1e-9;
}

AddMetadata observedAddMetadata(
    int keyframe_id,
    std::size_t point_index,
    double point_time,
    std::size_t supported_remove_points = 3U) {
    AddMetadata metadata;
    metadata.source_type = TerrainKeyframeSource::VehicleLidar;
    metadata.keyframe_id = keyframe_id;
    metadata.point_index = point_index;
    metadata.point_time = point_time;
    metadata.first_evidence_time = point_time;
    metadata.last_evidence_time = point_time;
    metadata.replacement_for_remove = true;
    metadata.supported_remove_points = supported_remove_points;
    return metadata;
}

void testObservedAddPostProcessPreservesCoordinates() {
    TerrainChangeBatch batch;
    batch.end_time = 20.0;
    const PointXYZ older{0.024, 0.026, 10.123456};
    const PointXYZ newer{0.026, 0.024, 7.654321};
    const PointXYZ other{0.126, 0.124, 3.141592};
    batch.added_points = {older, newer, other};
    batch.add_metadata = {
        observedAddMetadata(4, 10U, 10.0),
        observedAddMetadata(5, 20U, 11.0),
        observedAddMetadata(6, 30U, 12.0),
    };

    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.origin_x = 0.025;
    config.origin_y = 0.025;
    config.surface_band_m = 10.0;
    retainObservedAddPointsByXyVoxel(batch, config);

    assert(batch.add_surface_raw_points == 3U);
    assert(batch.added_points.size() == 2U);
    assert(batch.add_metadata.size() == 2U);
    assert(std::any_of(
        batch.added_points.begin(),
        batch.added_points.end(),
        [&newer](const PointXYZ& point) { return samePoint(point, newer); }));
    assert(std::any_of(
        batch.added_points.begin(),
        batch.added_points.end(),
        [&other](const PointXYZ& point) { return samePoint(point, other); }));
    assert(std::none_of(
        batch.added_points.begin(),
        batch.added_points.end(),
        [&older](const PointXYZ& point) { return samePoint(point, older); }));
    assert(batch.add_surface_fill_points == 0U);
    for (const AddMetadata& metadata : batch.add_metadata) {
        assert(metadata.keyframe_id > 0);
        assert(metadata.change_role == "ROLE_NEW_SURFACE");
    }
}

void testObservedAddPostProcessRejectsSyntheticOrUnsupportedPoints() {
    ObservedAddPostProcessConfig config;
    TerrainChangeBatch synthetic;
    synthetic.added_points = {{1.0, 2.0, 3.0}};
    synthetic.add_metadata = {observedAddMetadata(-1, 0U, 1.0)};
    bool synthetic_rejected = false;
    try {
        retainObservedAddPointsByXyVoxel(synthetic, config);
    } catch (const std::runtime_error&) {
        synthetic_rejected = true;
    }
    assert(synthetic_rejected);

    TerrainChangeBatch unsupported;
    unsupported.added_points = {{1.0, 2.0, 3.0}};
    unsupported.add_metadata = {observedAddMetadata(1, 0U, 1.0, 0U)};
    bool unsupported_rejected = false;
    try {
        retainObservedAddPointsByXyVoxel(unsupported, config);
    } catch (const std::runtime_error&) {
        unsupported_rejected = true;
    }
    assert(unsupported_rejected);

    TerrainChangeBatch inconsistent_hole;
    inconsistent_hole.added_points = {{1.0, 2.0, 3.0}};
    AddMetadata inconsistent_metadata = observedAddMetadata(1, 0U, 1.0);
    inconsistent_metadata.observed_hole_fill = true;
    inconsistent_metadata.remove_support_radius_cells = 1;
    inconsistent_hole.add_metadata = {inconsistent_metadata};
    bool inconsistent_hole_rejected = false;
    try {
        retainObservedAddPointsByXyVoxel(inconsistent_hole, config);
    } catch (const std::runtime_error&) {
        inconsistent_hole_rejected = true;
    }
    assert(inconsistent_hole_rejected);
}

void testObservedAddConsolidationKeepsObservedLowerSurface() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.origin_x = 0.025;
    config.origin_y = 0.025;
    config.surface_band_m = 10.0;
    config.neighbor_radius_cells = 0;

    TerrainChangeBatch first;
    first.end_time = 10.0;
    const PointXYZ first_point{0.024, 0.026, 4.125};
    first.added_points = {first_point};
    first.add_metadata = {observedAddMetadata(2, 1U, 10.0)};

    TerrainChangeBatch second;
    second.end_time = 20.0;
    const PointXYZ second_point{0.026, 0.024, 8.875};
    second.added_points = {second_point};
    second.add_metadata = {observedAddMetadata(7, 9U, 20.0)};

    ConsolidatedObservedAdd merged = consolidateObservedAddBatches(
        {first, second},
        config);
    assert(merged.points.size() == 1U);
    assert(merged.metadata.size() == 1U);
    assert(samePoint(merged.points.front(), first_point));
    assert(merged.metadata.front().keyframe_id == 2);
    assert(merged.metadata.front().point_index == 1U);
    assert(merged.discarded_duplicate_or_older_points == 1U);
}

void testObservedAddDedupeMatchesFloatPcdCoordinates() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.origin_x = 0.025;
    config.origin_y = 0.025;

    TerrainChangeBatch batch;
    batch.end_time = 20.0;
    const PointXYZ older{-4000.00001, 3800.0, 4.0};
    const PointXYZ newer{-3999.99999, 3800.0, 4.0};
    assert(static_cast<float>(older.x) == static_cast<float>(newer.x));
    batch.added_points = {older, newer};
    batch.add_metadata = {
        observedAddMetadata(2, 1U, 10.0),
        observedAddMetadata(3, 2U, 11.0),
    };

    retainObservedAddPointsByXyVoxel(batch, config);
    assert(batch.added_points.size() == 1U);
    assert(batch.add_metadata.size() == 1U);
    assert(samePoint(batch.added_points.front(), newer));
    assert(batch.add_metadata.front().keyframe_id == 3);
}

void testObservedAddRejectsUpperLayerAndPreservesActualPoints() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.surface_resolution = 0.5;
    config.surface_percentile = 20.0;
    config.surface_band_m = 0.35;

    TerrainChangeBatch batch;
    batch.end_time = 20.0;
    for (int index = 0; index < 10; ++index) {
        const double x = 0.02 + 0.04 * static_cast<double>(index % 5);
        const double y = 0.02 + 0.04 * static_cast<double>(index / 5);
        batch.added_points.push_back({x, y, 1.0 + 0.01 * index});
        batch.add_metadata.push_back(observedAddMetadata(index + 1, index, 10.0 + index));
    }
    const PointXYZ floating_a{0.22, 0.12, 3.5};
    const PointXYZ floating_b{0.27, 0.17, 3.6};
    batch.added_points.push_back(floating_a);
    batch.added_points.push_back(floating_b);
    batch.add_metadata.push_back(observedAddMetadata(20, 20U, 30.0));
    batch.add_metadata.push_back(observedAddMetadata(21, 21U, 31.0));
    const std::vector<PointXYZ> inputs = batch.added_points;

    retainObservedAddPointsByXyVoxel(batch, config);

    assert(batch.added_points.size() == 10U);
    assert(batch.add_surface_rejected_floating_points == 2U);
    assert(batch.add_surface_xy_duplicates_discarded == 0U);
    assert(std::none_of(
        batch.added_points.begin(),
        batch.added_points.end(),
        [&floating_a, &floating_b](const PointXYZ& point) {
            return samePoint(point, floating_a) || samePoint(point, floating_b);
        }));
    for (const PointXYZ& output : batch.added_points) {
        assert(std::any_of(
            inputs.begin(),
            inputs.end(),
            [&output](const PointXYZ& input) { return samePoint(input, output); }));
    }
}

void testObservedAddNeighborFilterRejectsFloatingCellButKeepsSlope() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.surface_resolution = 1.0;
    config.surface_band_m = 0.35;
    config.neighbor_radius_cells = 2;
    config.neighbor_min_cells = 6U;
    config.neighbor_reference_percentile = 75.0;
    config.max_above_neighbor_surface_m = 0.75;
    config.height_filter_iterations = 4;

    TerrainChangeBatch batch;
    batch.end_time = 20.0;
    std::vector<PointXYZ> terrain_points;
    PointXYZ floating_point;
    for (int x = 0; x < 7; ++x) {
        for (int y = 0; y < 7; ++y) {
            PointXYZ point{
                static_cast<double>(x) + 0.25,
                static_cast<double>(y) + 0.25,
                0.20 * static_cast<double>(x),
            };
            if (x == 3 && y == 3) {
                point.z += 3.0;
                floating_point = point;
            } else {
                terrain_points.push_back(point);
            }
            batch.added_points.push_back(point);
            batch.add_metadata.push_back(observedAddMetadata(
                x * 7 + y + 1,
                static_cast<std::size_t>(x * 7 + y),
                10.0 + x * 7 + y));
        }
    }

    ConsolidatedObservedAdd merged = consolidateObservedAddBatches({batch}, config);
    assert(merged.rejected_surface_cells == 1U);
    assert(merged.rejected_floating_points == 1U);
    assert(merged.points.size() == terrain_points.size());
    assert(std::none_of(
        merged.points.begin(),
        merged.points.end(),
        [&floating_point](const PointXYZ& point) {
            return samePoint(point, floating_point);
        }));
    for (const PointXYZ& expected : terrain_points) {
        assert(std::any_of(
            merged.points.begin(),
            merged.points.end(),
            [&expected](const PointXYZ& point) { return samePoint(point, expected); }));
    }
}

TerrainChangeBatch temporalSurfaceBatch(
    double end_time,
    bool include_center,
    bool elevated_center,
    int keyframe_offset) {
    TerrainChangeBatch batch;
    batch.end_time = end_time;
    for (int x = 0; x < 9; ++x) {
        for (int y = 0; y < 9; ++y) {
            const bool center = x >= 2 && x <= 6 && y >= 2 && y <= 6;
            if (center && !include_center) continue;
            const double terrain_height = 0.10 * static_cast<double>(x);
            const PointXYZ point{
                static_cast<double>(x) + 0.25,
                static_cast<double>(y) + 0.25,
                center && elevated_center ? terrain_height + 4.0 : terrain_height,
            };
            const std::size_t point_index = static_cast<std::size_t>(x * 9 + y);
            batch.added_points.push_back(point);
            batch.add_metadata.push_back(observedAddMetadata(
                keyframe_offset + x * 9 + y + 1,
                point_index,
                end_time + 0.001 * static_cast<double>(point_index)));
        }
    }
    return batch;
}

void testObservedAddTemporalAnchorRejectsSingleBatchPlateauButKeepsRepeatedSlope() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.surface_resolution = 1.0;
    config.surface_band_m = 0.35;
    config.neighbor_radius_cells = 0;
    config.temporal_min_support_batches = 2U;
    config.temporal_surface_match_tolerance_m = 0.35;
    config.temporal_anchor_radius_cells = 4;
    config.temporal_anchor_min_cells = 6U;
    config.temporal_anchor_reference_percentile = 75.0;
    config.max_above_temporal_anchor_m = 0.75;

    const TerrainChangeBatch floating = temporalSurfaceBatch(10.0, true, true, 0);
    const TerrainChangeBatch stable_ring = temporalSurfaceBatch(20.0, false, false, 100);
    const std::vector<PointXYZ> input_points = floating.added_points;
    ConsolidatedObservedAdd filtered = consolidateObservedAddBatches(
        {floating, stable_ring},
        config);
    assert(filtered.temporally_supported_surface_cells == 56U);
    assert(filtered.rejected_temporal_surface_cells == 25U);
    assert(filtered.rejected_temporal_candidates == 25U);
    assert(filtered.points.size() == 56U);
    assert(std::none_of(
        filtered.points.begin(),
        filtered.points.end(),
        [](const PointXYZ& point) {
            return point.x >= 2.0 && point.x < 7.0
                && point.y >= 2.0 && point.y < 7.0;
        }));
    for (const PointXYZ& output : filtered.points) {
        assert(std::any_of(
            input_points.begin(),
            input_points.end(),
            [&output](const PointXYZ& input) { return samePoint(input, output); }));
    }

    const TerrainChangeBatch repeated_first = temporalSurfaceBatch(10.0, true, true, 0);
    const TerrainChangeBatch repeated_second = temporalSurfaceBatch(20.0, true, true, 100);
    ConsolidatedObservedAdd repeated = consolidateObservedAddBatches(
        {repeated_first, repeated_second},
        config);
    assert(repeated.temporally_supported_surface_cells == 81U);
    assert(repeated.rejected_temporal_surface_cells == 0U);
    assert(repeated.points.size() == 81U);
    assert(std::count_if(
        repeated.points.begin(),
        repeated.points.end(),
        [](const PointXYZ& point) { return point.z > 4.0; }) == 25);

    ConsolidatedObservedAdd one_batch = consolidateObservedAddBatches(
        {repeated_first},
        config);
    assert(one_batch.temporally_supported_surface_cells == 0U);
    assert(one_batch.rejected_temporal_surface_cells == 0U);
    assert(one_batch.points.size() == 81U);
}

TerrainChangeBatch steepTemporalSlopeBatch(
    double end_time,
    bool include_single_batch_target,
    int keyframe_offset) {
    TerrainChangeBatch batch;
    batch.end_time = end_time;
    for (int x = 0; x <= 8; ++x) {
        for (int y = 0; y < 5; ++y) {
            const bool target = x == 8 && y == 2;
            if (target && !include_single_batch_target) continue;
            const PointXYZ point{
                static_cast<double>(x) + 0.25,
                static_cast<double>(y) + 0.25,
                static_cast<double>(x),
            };
            const std::size_t point_index = static_cast<std::size_t>(x * 5 + y);
            batch.added_points.push_back(point);
            batch.add_metadata.push_back(observedAddMetadata(
                keyframe_offset + x * 5 + y + 1,
                point_index,
                end_time + 0.001 * static_cast<double>(point_index)));
        }
    }
    return batch;
}

void testObservedAddProtectsDirectSingleBatchPointOnStableSlope() {
    ObservedAddPostProcessConfig config;
    config.xy_resolution = 0.05;
    config.surface_resolution = 1.0;
    config.surface_band_m = 0.35;
    config.neighbor_radius_cells = 0;
    config.temporal_min_support_batches = 2U;
    config.temporal_surface_match_tolerance_m = 0.35;
    config.temporal_anchor_radius_cells = 5;
    config.temporal_anchor_min_cells = 6U;
    config.temporal_anchor_reference_percentile = 75.0;
    config.max_above_temporal_anchor_m = 0.75;
    config.direct_remove_slope_radius_cells = 5;
    config.direct_remove_slope_min_cells = 6U;
    config.direct_remove_slope_max_plane_rmse_m = 0.01;
    config.direct_remove_slope_max_residual_m = 0.01;

    const TerrainChangeBatch first = steepTemporalSlopeBatch(10.0, true, 0);
    const TerrainChangeBatch second = steepTemporalSlopeBatch(20.0, false, 100);
    const PointXYZ target{8.25, 2.25, 8.0};

    config.protect_direct_remove_slope_cells = false;
    const ConsolidatedObservedAdd unprotected = consolidateObservedAddBatches(
        {first, second},
        config);
    assert(unprotected.rejected_temporal_surface_cells == 1U);
    assert(unprotected.protected_direct_remove_slope_cells == 0U);
    assert(std::none_of(
        unprotected.points.begin(),
        unprotected.points.end(),
        [&target](const PointXYZ& point) { return samePoint(point, target); }));

    config.protect_direct_remove_slope_cells = true;
    const ConsolidatedObservedAdd protected_result = consolidateObservedAddBatches(
        {first, second},
        config);
    assert(protected_result.rejected_temporal_surface_cells == 0U);
    assert(protected_result.protected_direct_remove_slope_cells == 1U);
    assert(protected_result.protected_direct_remove_slope_candidates == 1U);
    assert(protected_result.points.size() == 45U);
    assert(std::any_of(
        protected_result.points.begin(),
        protected_result.points.end(),
        [&target](const PointXYZ& point) { return samePoint(point, target); }));
}

void testDenseAddObservationCacheDoesNotAlterRemoveDetection() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;

    const std::vector<PointXYZ> detection_cloud = lowLayer();
    const std::vector<PointXYZ> dense_observations{
        {0.10, 0.10, 0.0},
        {0.20, 0.20, 0.0},
        {0.30, 0.30, 0.0},
        {0.40, 0.40, 0.0},
        {0.45, 0.15, 0.0},
    };

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));
    assert(detector.saveVehicleTerrainKeyframe(
        detection_cloud,
        {},
        {},
        Pose3D::identity(),
        5.0,
        true,
        dense_observations) == 1);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.remove_updates == 2U);
    assert(diagnostics.add_observation_points_scanned == dense_observations.size());
    assert(diagnostics.add_observation_points_in_domain == dense_observations.size());
    assert(diagnostics.add_observation_cells == 1U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2U);
    assert(batch->added_points.size() == dense_observations.size());
    for (const PointXYZ& point : batch->added_points) {
        assert(std::any_of(
            dense_observations.begin(),
            dense_observations.end(),
            [&point](const PointXYZ& observed) { return samePoint(point, observed); }));
    }
}

void testPseudocodeOldHighNewLowOutputsRemove() {
    TerrainChangeFrontEnd detector(pseudocodeParameters());
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    assert(detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, Pose3D::identity(), 5.0) == 1);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.support_cells == 1);
    assert(diagnostics.cells_height_gap_pass == 1);
    assert(diagnostics.raw_candidate_cells == 1);
    assert(diagnostics.accepted_cells == 1);
    assert(diagnostics.remove_updates == 2);
    assert(diagnostics.add_updates == 2);

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    assert(batch->added_points.size() == 2);
    for (const RemoveMetadata& record : batch->remove_metadata) {
        assert(record.source_type == TerrainKeyframeSource::PriorMap);
        assert(record.keyframe_id == 0);
        assert(record.confirmations == 1);
        assert(record.valid_weight <= 0.90);
    }
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.source_type == TerrainKeyframeSource::VehicleLidar);
        assert(record.keyframe_id == 1);
        assert(record.confirmations == 1);
        assert(record.change_role == "ROLE_NEW_SURFACE");
    }
}

void testAddOutputUsesCurrentVehicleLowerLayerOnly() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(
        lowLayer(),
        highLayer(),
        highLayer(),
        Pose3D::identity(),
        5.0);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    assert(batch->added_points.size() == 2);
    for (const PointXYZ& point : batch->added_points) {
        assert(point.z == 0.0);
    }
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.source_type == TerrainKeyframeSource::VehicleLidar);
        assert(record.keyframe_id == 1);
        assert(record.change_type == "CHANGE_EXCAVATION");
        assert(record.change_role == "ROLE_NEW_SURFACE");
    }
}

void testAddOutputRejectsFloatingHighResidue() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.add_surface_percentile = 20.0;
    parameters.add_surface_band_m = 0.10;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(
        {
            {0.10, 0.10, 0.0},
            {0.20, 0.20, 0.0},
            {0.30, 0.30, 0.8},
        },
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    assert(batch->added_points.size() == 2);
    for (const PointXYZ& point : batch->added_points) {
        assert(point.z == 0.0);
    }
}

void testAddOutputExcludesHistoricalVehicleLayerOutsideRecentWindow() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.recent_time_window_s = 10.0;
    parameters.add_surface_percentile = 20.0;
    parameters.add_surface_band_m = 0.10;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    std::vector<PointXYZ> historical_high;
    for (int index = 0; index < 20; ++index) {
        historical_high.push_back({
            0.05 + 0.02 * static_cast<double>(index % 5),
            0.05 + 0.02 * static_cast<double>(index / 5),
            1.0,
        });
    }
    detector.saveVehicleTerrainKeyframe(
        historical_high,
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(detector.processDetectionIfNeeded());

    detector.saveVehicleTerrainKeyframe(
        lowLayer(),
        {},
        {},
        Pose3D::identity(),
        20.0,
        true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(20.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2U);
    assert(batch->added_points.size() == 2U);
    for (const PointXYZ& point : batch->added_points) {
        assert(point.z == 0.0);
    }
    for (const AddMetadata& metadata : batch->add_metadata) {
        assert(metadata.keyframe_id == 2);
        assert(metadata.point_time == 20.0);
    }
}

void testAddSettingsDoNotAlterRemoveDetection() {
    TerrainChangeParameters baseline_parameters = pseudocodeParameters();
    baseline_parameters.remove_output_prior_map_only = true;

    TerrainChangeFrontEnd baseline_detector(baseline_parameters);
    assert(baseline_detector.initializeSession(highLayer(), 0.0, "map"));
    baseline_detector.saveVehicleTerrainKeyframe(
        lowLayer(),
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(baseline_detector.processDetectionIfNeeded());
    const TerrainChangeDiagnostics baseline_diagnostics =
        baseline_detector.lastDiagnostics();
    assert(baseline_diagnostics.accepted_cells == 1);
    assert(baseline_diagnostics.remove_updates == 2);
    assert(baseline_diagnostics.add_updates == 2);

    TerrainChangeParameters no_add_parameters = baseline_parameters;
    no_add_parameters.min_add_cell_points = 1000;
    TerrainChangeFrontEnd no_add_detector(no_add_parameters);
    assert(no_add_detector.initializeSession(highLayer(), 0.0, "map"));
    no_add_detector.saveVehicleTerrainKeyframe(
        lowLayer(),
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(no_add_detector.processDetectionIfNeeded());
    const TerrainChangeDiagnostics no_add_diagnostics =
        no_add_detector.lastDiagnostics();
    assert(no_add_diagnostics.accepted_cells == baseline_diagnostics.accepted_cells);
    assert(no_add_diagnostics.remove_updates == baseline_diagnostics.remove_updates);
    assert(no_add_diagnostics.add_updates == 0);

    std::optional<TerrainChangeBatch> baseline_batch =
        baseline_detector.exportBatchIfNeeded(5.0);
    std::optional<TerrainChangeBatch> no_add_batch =
        no_add_detector.exportBatchIfNeeded(5.0);
    assert(baseline_batch.has_value());
    assert(no_add_batch.has_value());
    assert(baseline_batch->removed_points.size() == no_add_batch->removed_points.size());
    assert(baseline_batch->added_points.size() == 2);
    assert(no_add_batch->added_points.empty());
}

void testRemoveRatioUsesOldReferencePointsOnly() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.min_removed_ratio_per_cell = 0.50;
    parameters.add_surface_band_m = 0.10;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    std::vector<PointXYZ> dense_low_layer;
    dense_low_layer.reserve(22);
    dense_low_layer.push_back({0.10, 0.10, 0.0});
    dense_low_layer.push_back({0.20, 0.20, 0.0});
    for (int i = 0; i < 20; ++i) {
        dense_low_layer.push_back({
            0.05 + 0.01 * static_cast<double>(i % 10),
            0.30 + 0.01 * static_cast<double>(i / 10),
            0.0,
        });
    }

    detector.saveVehicleTerrainKeyframe(
        dense_low_layer,
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.accepted_cells == 1);
    assert(diagnostics.cells_insufficient_removed == 0);

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
}

void testResidualCleanupRecoversNearbyRemoveAndObservedAdd() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.min_region_cells = 2;
    parameters.boundary_refine_cells = 1;
    parameters.residual_cleanup_enabled = true;
    parameters.residual_cleanup_near_change_cells = 2;
    parameters.residual_cleanup_min_region_cells = 1;

    const std::vector<PointXYZ> prior_points{
        {0.10, 0.10, 1.0}, {0.20, 0.20, 1.0},
        {1.10, 0.10, 1.0}, {1.20, 0.20, 1.0},
        {3.10, 0.10, 1.0}, {3.20, 0.20, 1.0},
        {5.10, 0.10, 1.0}, {5.20, 0.20, 1.0},
    };
    const std::vector<PointXYZ> current_points{
        {0.10, 0.10, 0.0}, {0.20, 0.20, 0.0},
        {1.10, 0.10, 0.0}, {1.20, 0.20, 0.0},
        {3.10, 0.10, 0.0}, {3.20, 0.20, 0.0},
        {5.10, 0.10, 0.0}, {5.20, 0.20, 0.0},
    };

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        current_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.accepted_cells == 2);
    assert(diagnostics.residual_cleanup_candidate_cells == 2);
    assert(diagnostics.residual_cleanup_regions == 2);
    assert(diagnostics.residual_cleanup_accepted_regions == 1);
    assert(diagnostics.residual_cleanup_cells == 1);
    assert(diagnostics.residual_cleanup_remove_updates == 2);
    assert(diagnostics.residual_cleanup_add_cells == 1);
    assert(diagnostics.remove_updates == 6);
    assert(diagnostics.add_updates == 6);

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 6);
    assert(batch->added_points.size() == 6);
    assert(batch->add_metadata.size() == batch->added_points.size());
    assert(std::all_of(
        batch->add_metadata.begin(),
        batch->add_metadata.end(),
        [](const AddMetadata& metadata) { return metadata.replacement_for_remove; }));
    for (const PointXYZ& point : batch->removed_points) {
        assert(point.x < 4.0);
    }

    parameters.residual_cleanup_enabled = false;
    TerrainChangeFrontEnd disabled_detector(parameters);
    assert(disabled_detector.initializeSession(prior_points, 0.0, "map"));
    disabled_detector.saveVehicleTerrainKeyframe(
        current_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(disabled_detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> disabled_batch =
        disabled_detector.exportBatchIfNeeded(5.0);
    assert(disabled_batch.has_value());
    assert(disabled_batch->removed_points.size() == 4);
    assert(disabled_batch->added_points.size() == 4);
}

void testBoundaryRefineRecoversSparsePriorAndObservedAdd() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.min_region_cells = 2;
    parameters.min_removed_points_per_cell = 2;
    parameters.min_removed_ratio_per_cell = 0.25;
    parameters.boundary_refine_cells = 1;
    parameters.residual_cleanup_enabled = false;

    const std::vector<PointXYZ> prior_points{
        {0.10, 0.10, 1.0}, {0.20, 0.20, 1.0},
        {1.10, 0.10, 1.0}, {1.20, 0.20, 1.0},
        {2.10, 0.10, 1.0},
    };
    const std::vector<PointXYZ> current_points{
        {0.10, 0.10, 0.0}, {0.20, 0.20, 0.0},
        {1.10, 0.10, 0.0}, {1.20, 0.20, 0.0},
        {2.10, 0.10, 0.0}, {2.20, 0.20, 0.0},
    };

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        current_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.accepted_cells == 2U);
    assert(diagnostics.boundary_refine_candidate_cells == 1U);
    assert(diagnostics.boundary_refine_cells == 1U);
    assert(diagnostics.boundary_refine_remove_updates == 1U);
    assert(diagnostics.boundary_refine_add_cells == 1U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 5U);
    assert(batch->added_points.size() == 6U);
    assert(std::any_of(
        batch->removed_points.begin(),
        batch->removed_points.end(),
        [](const PointXYZ& point) { return point.x > 2.0; }));
    assert(std::any_of(
        batch->added_points.begin(),
        batch->added_points.end(),
        [](const PointXYZ& point) { return point.x > 2.0; }));
}

void testNeighborCurrentSurfaceSupportsRemoveAndObservedAdd() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.remove_support_neighbor_cells = 1;
    parameters.remove_support_surface_percentile = 80.0;
    parameters.add_b_only_neighbor_cells = true;
    parameters.add_neighbor_radius_cells = 1;
    parameters.boundary_refine_cells = 0;
    parameters.residual_cleanup_enabled = false;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(
        {{0.10, 0.10, 1.0}, {0.20, 0.20, 1.0}},
        0.0,
        "map"));
    detector.saveVehicleTerrainKeyframe(
        {{1.10, 0.10, 0.0}, {1.20, 0.20, 0.0}},
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.support_refine_candidate_cells == 1U);
    assert(diagnostics.support_refine_neighbor_cells == 1U);
    assert(diagnostics.support_refine_confirmed_cells == 1U);
    assert(diagnostics.accepted_cells == 1U);
    assert(diagnostics.add_b_only_neighbor_cells == 1U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2U);
    assert(batch->added_points.size() == 2U);
    for (std::size_t index = 0U; index < batch->added_points.size(); ++index) {
        assert(batch->added_points[index].x > 1.0);
        assert(batch->add_metadata[index].observed_hole_fill);
        assert(batch->add_metadata[index].supported_remove_points == 2U);
    }
}

void testStableSlopeProtectionRejectsTerrainSamplingOffsetRemove() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.stable_slope_remove_protection_enabled = true;
    parameters.stable_slope_remove_radius_cells = 2;
    parameters.stable_slope_remove_min_cells = 4;
    parameters.stable_slope_remove_max_plane_rmse_m = 0.05;
    parameters.stable_slope_remove_max_residual_m = 0.15;
    parameters.stable_slope_remove_min_protected_ratio = 1.0;

    const std::vector<PointXYZ> prior_points{
        {0.80, 0.10, 0.80},
        {0.85, 0.20, 0.85},
    };
    const std::vector<PointXYZ> current_slope_points{
        {0.10, 0.10, 0.10},
        {0.20, 0.20, 0.20},
        {1.10, 0.10, 1.10},
        {1.20, 0.20, 1.20},
        {-0.90, 0.10, -0.90},
        {0.10, 1.10, 0.10},
        {0.10, -0.90, 0.10},
    };

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        current_slope_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.stable_slope_protected_cells == 1U);
    assert(diagnostics.stable_slope_protected_remove_points == 2U);
    assert(diagnostics.accepted_cells == 0U);
    assert(diagnostics.remove_updates == 0U);

    const std::optional<TerrainChangeBatch> batch =
        detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.empty());
    assert(batch->added_points.empty());
}

void testLocalSurfaceOverlapProtectionRejectsStableSteepWallRemove() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.stable_slope_remove_protection_enabled = false;
    parameters.local_surface_overlap_remove_protection_enabled = true;
    parameters.local_surface_overlap_radius_cells = 0;
    parameters.local_surface_overlap_min_samples = 2;
    parameters.local_surface_overlap_min_keyframes = 1;
    parameters.local_surface_overlap_max_distance_m = 0.20;
    parameters.local_surface_overlap_min_protected_ratio = 1.0;

    const std::vector<PointXYZ> prior_wall_points{
        {0.10, 0.10, 2.00},
        {0.20, 0.20, 2.00},
    };
    const std::vector<PointXYZ> current_wall_points{
        {0.10, 0.10, 0.00},
        {0.12, 0.12, 2.02},
        {0.22, 0.22, 2.02},
    };

    TerrainChangeFrontEnd protected_detector(parameters);
    assert(protected_detector.initializeSession(prior_wall_points, 0.0, "map"));
    protected_detector.saveVehicleTerrainKeyframe(
        current_wall_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(protected_detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& protected_diagnostics =
        protected_detector.lastDiagnostics();
    assert(protected_diagnostics.local_surface_overlap_protected_cells == 1U);
    assert(protected_diagnostics.local_surface_overlap_protected_remove_points == 2U);
    assert(protected_diagnostics.accepted_cells == 0U);
    assert(protected_diagnostics.remove_updates == 0U);

    const std::optional<TerrainChangeBatch> protected_batch =
        protected_detector.exportBatchIfNeeded(5.0);
    assert(protected_batch.has_value());
    assert(protected_batch->removed_points.empty());
    assert(protected_batch->added_points.empty());

    TerrainChangeParameters excavation_parameters = parameters;
    TerrainChangeFrontEnd excavation_detector(excavation_parameters);
    assert(excavation_detector.initializeSession(prior_wall_points, 0.0, "map"));
    excavation_detector.saveVehicleTerrainKeyframe(
        lowLayer(), {}, {}, Pose3D::identity(), 5.0, true);
    assert(excavation_detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& excavation_diagnostics =
        excavation_detector.lastDiagnostics();
    assert(excavation_diagnostics.local_surface_overlap_protected_cells == 0U);
    assert(excavation_diagnostics.accepted_cells == 1U);

    const std::optional<TerrainChangeBatch> excavation_batch =
        excavation_detector.exportBatchIfNeeded(5.0);
    assert(excavation_batch.has_value());
    assert(excavation_batch->removed_points.size() == prior_wall_points.size());
}

void testPriorLowSupportRejectsMultiLayerTerrainRemove() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.stable_slope_remove_protection_enabled = false;
    parameters.local_surface_overlap_remove_protection_enabled = false;
    parameters.max_prior_low_support_points_per_remove_cell = 1U;
    parameters.max_prior_low_support_ratio_per_remove_cell = 0.25;

    std::vector<PointXYZ> multi_layer_prior{
        {0.10, 0.10, 0.00},
        {0.20, 0.10, 0.00},
        {0.30, 0.10, 0.00},
        {0.10, 0.20, 1.00},
        {0.20, 0.20, 1.00},
        {0.30, 0.20, 1.00},
    };
    std::vector<PointXYZ> current_low{
        {0.10, 0.10, 0.00},
        {0.20, 0.10, 0.00},
        {0.30, 0.10, 0.00},
    };

    TerrainChangeFrontEnd protected_detector(parameters);
    assert(protected_detector.initializeSession(multi_layer_prior, 0.0, "map"));
    protected_detector.saveVehicleTerrainKeyframe(
        current_low, {}, {}, Pose3D::identity(), 5.0, true);
    assert(protected_detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& protected_diagnostics =
        protected_detector.lastDiagnostics();
    assert(protected_diagnostics.prior_low_support_protected_cells == 1U);
    assert(protected_diagnostics.prior_low_support_protected_remove_points == 3U);
    assert(protected_diagnostics.accepted_cells == 0U);
    assert(protected_diagnostics.remove_updates == 0U);

    const std::optional<TerrainChangeBatch> protected_batch =
        protected_detector.exportBatchIfNeeded(5.0);
    assert(protected_batch.has_value());
    assert(protected_batch->removed_points.empty());
    assert(protected_batch->added_points.empty());

    TerrainChangeFrontEnd remove_detector(parameters);
    assert(remove_detector.initializeSession(
        {{0.10, 0.20, 1.00},
         {0.20, 0.20, 1.00},
         {0.30, 0.20, 1.00}},
        0.0,
        "map"));
    remove_detector.saveVehicleTerrainKeyframe(
        current_low, {}, {}, Pose3D::identity(), 5.0, true);
    assert(remove_detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& remove_diagnostics =
        remove_detector.lastDiagnostics();
    assert(remove_diagnostics.prior_low_support_protected_cells == 0U);
    assert(remove_diagnostics.accepted_cells == 1U);

    const std::optional<TerrainChangeBatch> remove_batch =
        remove_detector.exportBatchIfNeeded(5.0);
    assert(remove_batch.has_value());
    assert(remove_batch->removed_points.size() == 3U);
}

std::vector<PointXYZ> twoPointsInCell(int u, int v, double z) {
    return {
        {static_cast<double>(u) + 0.10, static_cast<double>(v) + 0.10, z},
        {static_cast<double>(u) + 0.20, static_cast<double>(v) + 0.20, z},
    };
}

std::vector<PointXYZ> threePointsInCell(int u, int v, double z) {
    std::vector<PointXYZ> points = twoPointsInCell(u, v, z);
    points.push_back({
        static_cast<double>(u) + 0.30,
        static_cast<double>(v) + 0.30,
        z,
    });
    return points;
}

void appendPoints(std::vector<PointXYZ>& destination, const std::vector<PointXYZ>& source) {
    destination.insert(destination.end(), source.begin(), source.end());
}

void testObservedEnclosedHoleFillUsesVehiclePoints() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.add_observed_hole_fill_enabled = true;
    parameters.add_weak_hole_fill_enabled = false;
    parameters.add_enclosed_hole_fill_enabled = true;
    parameters.add_neighbor_radius_cells = 1;
    parameters.add_hole_closing_radius_cells = 0;
    parameters.add_hole_max_component_cells = 10;
    parameters.add_hole_max_new_cells_ratio = 1.0;
    parameters.add_hole_remove_support_radius_cells = 1;

    std::vector<PointXYZ> prior_points;
    std::vector<PointXYZ> current_points;
    for (int u = -1; u <= 1; ++u) {
        for (int v = -1; v <= 1; ++v) {
            if (u == 0 && v == 0) continue;
            appendPoints(prior_points, twoPointsInCell(u, v, 1.0));
            appendPoints(current_points, twoPointsInCell(u, v, 0.0));
        }
    }
    const std::vector<PointXYZ> center_observations = twoPointsInCell(0, 0, 0.0);
    appendPoints(current_points, center_observations);

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        current_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.add_enclosed_hole_candidate_cells == 1U);
    assert(diagnostics.add_enclosed_hole_cells == 1U);
    assert(diagnostics.add_hole_add_updates == 2U);
    assert(diagnostics.add_hole_remove_updates == 0U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 16U);
    assert(batch->added_points.size() == 18U);
    std::size_t observed_hole_points = 0U;
    for (std::size_t i = 0; i < batch->added_points.size(); ++i) {
        const AddMetadata& metadata = batch->add_metadata[i];
        if (!metadata.observed_hole_fill) continue;
        ++observed_hole_points;
        assert(metadata.source_type == TerrainKeyframeSource::VehicleLidar);
        assert(metadata.keyframe_id == 1);
        assert(metadata.supported_remove_points > 0U);
        assert(metadata.remove_support_radius_cells == 1);
        assert(metadata.change_role == "ROLE_NEW_SURFACE_HOLE_FILL");
        assert(std::any_of(
            center_observations.begin(),
            center_observations.end(),
            [&batch, i](const PointXYZ& point) {
                return samePoint(point, batch->added_points[i]);
            }));
    }
    assert(observed_hole_points == 2U);
}

void testObservedWeakHoleReplacesSparsePrior() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.add_observed_hole_fill_enabled = true;
    parameters.add_weak_hole_fill_enabled = true;
    parameters.add_enclosed_hole_fill_enabled = false;
    parameters.add_neighbor_radius_cells = 1;
    parameters.add_hole_support_radius_cells = 1;
    parameters.add_hole_min_directional_support_cells = 4;
    parameters.add_hole_min_prior_support_points = 2;
    parameters.add_hole_max_component_cells = 10;
    parameters.add_hole_max_new_cells_ratio = 1.0;
    parameters.add_weak_hole_max_prior_points = 1;
    parameters.add_weak_hole_max_prior_to_current_ratio = 0.50;
    parameters.add_hole_height_tolerance_m = 0.10;
    parameters.add_hole_remove_support_radius_cells = 1;

    std::vector<PointXYZ> prior_points;
    std::vector<PointXYZ> current_points;
    for (int u = -1; u <= 1; ++u) {
        for (int v = -1; v <= 1; ++v) {
            if (u == 0 && v == 0) continue;
            appendPoints(prior_points, twoPointsInCell(u, v, 1.0));
            appendPoints(current_points, twoPointsInCell(u, v, 0.0));
        }
    }
    const PointXYZ sparse_prior{0.10, 0.10, 1.0};
    prior_points.push_back(sparse_prior);
    const std::vector<PointXYZ> center_observations = twoPointsInCell(0, 0, 1.0);
    appendPoints(current_points, center_observations);

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        current_points, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.add_weak_hole_candidate_cells == 1U);
    assert(diagnostics.add_weak_hole_height_rejected_cells == 0U);
    assert(diagnostics.add_weak_hole_cells == 1U);
    assert(diagnostics.add_hole_remove_updates == 1U);
    assert(diagnostics.add_hole_add_updates == 2U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 17U);
    assert(std::any_of(
        batch->removed_points.begin(),
        batch->removed_points.end(),
        [&sparse_prior](const PointXYZ& point) { return samePoint(point, sparse_prior); }));
    assert(batch->added_points.size() == 18U);
    assert(std::count_if(
        batch->add_metadata.begin(),
        batch->add_metadata.end(),
        [](const AddMetadata& metadata) { return metadata.observed_hole_fill; }) == 2);
    assert(std::all_of(
        batch->add_metadata.begin(),
        batch->add_metadata.end(),
        [](const AddMetadata& metadata) {
            return !metadata.observed_hole_fill
                || metadata.change_role == "ROLE_NEW_SURFACE_HOLE_FILL";
        }));
}

void testDenseAddCacheDoesNotCreateAdditionalWeakHoleRemove() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.min_add_cell_points = 3U;
    parameters.add_observed_hole_fill_enabled = true;
    parameters.add_weak_hole_fill_enabled = true;
    parameters.add_enclosed_hole_fill_enabled = false;
    parameters.add_neighbor_radius_cells = 1;
    parameters.add_hole_support_radius_cells = 1;
    parameters.add_hole_min_directional_support_cells = 4U;
    parameters.add_hole_min_prior_support_points = 2U;
    parameters.add_hole_max_component_cells = 10U;
    parameters.add_hole_max_new_cells_ratio = 1.0;
    parameters.add_weak_hole_max_prior_points = 1U;
    parameters.add_weak_hole_max_prior_to_current_ratio = 0.50;
    parameters.add_hole_height_tolerance_m = 0.10;

    std::vector<PointXYZ> prior_points;
    std::vector<PointXYZ> detection_points;
    for (int u = -1; u <= 1; ++u) {
        for (int v = -1; v <= 1; ++v) {
            if (u == 0 && v == 0) continue;
            appendPoints(prior_points, twoPointsInCell(u, v, 1.0));
            appendPoints(detection_points, threePointsInCell(u, v, 0.0));
        }
    }
    const PointXYZ sparse_prior{0.10, 0.10, 1.0};
    prior_points.push_back(sparse_prior);
    const std::vector<PointXYZ> sparse_center = twoPointsInCell(0, 0, 1.0);
    appendPoints(detection_points, sparse_center);

    std::vector<PointXYZ> dense_observations = detection_points;
    dense_observations.push_back({0.30, 0.10, 1.0});
    dense_observations.push_back({0.10, 0.30, 1.0});

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(prior_points, 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        detection_points,
        {},
        {},
        Pose3D::identity(),
        5.0,
        true,
        dense_observations);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.add_weak_hole_candidate_cells == 0U);
    assert(diagnostics.add_weak_hole_cells == 0U);
    assert(diagnostics.add_hole_remove_updates == 0U);

    const std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 16U);
    assert(std::none_of(
        batch->removed_points.begin(),
        batch->removed_points.end(),
        [&sparse_prior](const PointXYZ& point) { return samePoint(point, sparse_prior); }));
}

void testPseudocodeNewHighIsIgnored() {
    TerrainChangeFrontEnd detector(pseudocodeParameters());
    assert(detector.initializeSession(lowLayer(), 0.0, "map"));

    assert(detector.saveVehicleTerrainKeyframe(highLayer(), {}, {}, Pose3D::identity(), 5.0) == 1);
    assert(detector.processDetectionIfNeeded());

    const TerrainChangeDiagnostics& diagnostics = detector.lastDiagnostics();
    assert(diagnostics.cells_height_gap_pass == 1);
    assert(diagnostics.raw_candidate_cells == 0);
    assert(diagnostics.remove_updates == 0);
    assert(diagnostics.add_updates == 0);

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.empty());
}

void testVehicleKeyframeCanBeRemoved() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = false;
    parameters.remove_output_weight_max = 0.90;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession({{10.0, 10.0, 0.0}}, 0.0, "map"));

    assert(detector.saveVehicleTerrainKeyframe(highLayer(), {}, {}, Pose3D::identity(), 1.0) == 1);
    assert(detector.processDetectionIfNeeded());
    assert(detector.lastDiagnostics().remove_updates == 0);

    assert(detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, Pose3D::identity(), 5.0) == 2);
    assert(detector.processDetectionIfNeeded());
    assert(detector.lastDiagnostics().remove_updates == 2);

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    for (const RemoveMetadata& record : batch->remove_metadata) {
        assert(record.source_type == TerrainKeyframeSource::VehicleLidar);
        assert(record.keyframe_id == 1);
    }
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.replacement_for_remove);
        assert(record.supported_remove_points == 2);
    }
}

void testPseudocodeRemovesPriorAndHistoricalVehicleHighLayers() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = false;
    parameters.min_removed_ratio_per_cell = 0.90;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        highLayer(0.01), {}, {}, Pose3D::identity(), 1.0, true);
    assert(detector.processDetectionIfNeeded());

    std::vector<PointXYZ> dense_low = lowLayer();
    for (int i = 0; i < 20; ++i) {
        dense_low.push_back({
            0.05 + 0.01 * static_cast<double>(i % 10),
            0.30 + 0.01 * static_cast<double>(i / 10),
            0.0,
        });
    }
    detector.saveVehicleTerrainKeyframe(
        dense_low, {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 4);
    std::size_t prior_remove_points = 0;
    std::size_t vehicle_remove_points = 0;
    for (const RemoveMetadata& record : batch->remove_metadata) {
        if (record.source_type == TerrainKeyframeSource::PriorMap) {
            ++prior_remove_points;
        } else if (record.source_type == TerrainKeyframeSource::VehicleLidar) {
            ++vehicle_remove_points;
        }
    }
    assert(prior_remove_points == 2);
    assert(vehicle_remove_points == 2);
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.replacement_for_remove);
        assert(record.supported_remove_points == 4);
    }
}

void testPriorOnlyOutputExcludesHistoricalVehicleHighLayers() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.remove_output_prior_map_only = true;
    parameters.min_removed_ratio_per_cell = 0.90;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        highLayer(0.01), {}, {}, Pose3D::identity(), 1.0, true);
    assert(detector.processDetectionIfNeeded());

    detector.saveVehicleTerrainKeyframe(
        lowLayer(), {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    for (const RemoveMetadata& record : batch->remove_metadata) {
        assert(record.source_type == TerrainKeyframeSource::PriorMap);
        assert(record.keyframe_id == 0);
    }
    assert(!batch->added_points.empty());
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.replacement_for_remove);
        assert(record.supported_remove_points == 2);
    }
}

void testAddWaitsForExportQualifiedRemoveSupport() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.weight_drop_per_confirmation = 0.10;
    parameters.remove_output_weight_max = 0.80;
    parameters.remove_stale_weight_max = 0.80;
    parameters.min_remove_confirmations = 2;
    parameters.min_add_confirmations = 1;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(
        lowLayer(0.00), {}, {}, Pose3D::identity(), 5.0, true);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> first_batch = detector.exportBatchIfNeeded(5.0);
    assert(first_batch.has_value());
    assert(first_batch->removed_points.empty());
    assert(first_batch->added_points.empty());

    detector.saveVehicleTerrainKeyframe(
        lowLayer(0.01), {}, {}, Pose3D::identity(), 10.0, true);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> second_batch = detector.exportBatchIfNeeded(10.0);
    assert(second_batch.has_value());
    assert(second_batch->removed_points.size() == 2);
    assert(!second_batch->added_points.empty());
    for (const AddMetadata& record : second_batch->add_metadata) {
        assert(record.replacement_for_remove);
        assert(record.supported_remove_points == 2);
    }
}

void testAddExpandsIntoRemoveSupportedBOnlyNeighborCells() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.add_b_only_neighbor_cells = true;
    parameters.add_neighbor_radius_cells = 1;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(
        {
            {0.10, 0.10, 0.0},
            {0.20, 0.20, 0.0},
            {1.10, 0.10, 0.0},
            {1.20, 0.20, 0.0},
        },
        {},
        {},
        Pose3D::identity(),
        5.0,
        true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    assert(batch->added_points.size() == 4);
    assert(std::any_of(
        batch->added_points.begin(),
        batch->added_points.end(),
        [](const PointXYZ& point) { return point.x > 1.0; }));
    std::size_t neighbor_points = 0U;
    for (const AddMetadata& record : batch->add_metadata) {
        assert(record.replacement_for_remove);
        assert(record.supported_remove_points == 2);
        if (record.observed_hole_fill) {
            ++neighbor_points;
            assert(record.remove_support_radius_cells > 0);
        }
    }
    assert(neighbor_points == 2U);
}

void testNoRepeatedConfirmationWithoutNewKeyframe() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.weight_drop_per_confirmation = 0.10;
    parameters.remove_output_weight_max = 0.70;
    parameters.min_remove_confirmations = 3;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));
    detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, Pose3D::identity(), 5.0);
    assert(detector.processDetectionIfNeeded());

    OldPointKey key{0, CloudType::Full, 0};
    const std::size_t confirmations =
        detector.oldPointMaintenance().at(key).remove_confirmations;
    assert(confirmations == 1);

    assert(!detector.processDetectionIfNeeded());
    assert(detector.oldPointMaintenance().at(key).remove_confirmations == confirmations);
}

void testThresholdCrossingOutputOnly() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.weight_drop_per_confirmation = 0.10;
    parameters.remove_output_weight_max = 0.70;
    parameters.min_remove_confirmations = 3;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(lowLayer(0.00), {}, {}, Pose3D::identity(), 5.0);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> first_batch = detector.exportBatchIfNeeded(5.0);
    assert(first_batch.has_value());
    assert(first_batch->removed_points.empty());

    detector.saveVehicleTerrainKeyframe(lowLayer(0.01), {}, {}, Pose3D::identity(), 10.0);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> second_batch = detector.exportBatchIfNeeded(10.0);
    assert(second_batch.has_value());
    assert(second_batch->removed_points.empty());

    detector.saveVehicleTerrainKeyframe(lowLayer(0.02), {}, {}, Pose3D::identity(), 15.0);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> crossing_batch = detector.exportBatchIfNeeded(15.0);
    assert(crossing_batch.has_value());
    assert(crossing_batch->removed_points.size() == 2);
    for (const RemoveMetadata& record : crossing_batch->remove_metadata) {
        assert(record.confirmations == 3);
        assert(std::abs(record.valid_weight - 0.70) < 1e-9);
        assert(record.last_evidence_time == 15.0);
    }
}

void testLooseOutputThresholdKeepsRequiredConfirmations() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.weight_drop_per_confirmation = 0.10;
    parameters.remove_output_weight_max = 0.90;
    parameters.remove_stale_weight_max = 0.80;
    parameters.min_remove_confirmations = 2;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(lowLayer(0.00), {}, {}, Pose3D::identity(), 5.0);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> first_batch = detector.exportBatchIfNeeded(5.0);
    assert(first_batch.has_value());
    assert(first_batch->removed_points.empty());
    const OldPointKey first_key{0, CloudType::Full, 0};
    assert(detector.oldPointMaintenance().at(first_key).state == OldPointState::Active);
    assert(detector.oldPointMaintenance().at(first_key).remove_confirmations == 1);

    detector.saveVehicleTerrainKeyframe(lowLayer(0.01), {}, {}, Pose3D::identity(), 10.0);
    assert(detector.processDetectionIfNeeded());
    std::optional<TerrainChangeBatch> second_batch = detector.exportBatchIfNeeded(10.0);
    assert(second_batch.has_value());
    assert(second_batch->removed_points.size() == 2);
    for (const RemoveMetadata& record : second_batch->remove_metadata) {
        assert(record.confirmations == 2);
        assert(std::abs(record.valid_weight - 0.80) < 1e-9);
        assert(record.valid_weight <= parameters.remove_output_weight_max);
    }
}

void testFinalIncompleteExportRequiresForce() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.export_interval_s = 120.0;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, Pose3D::identity(), 5.0);
    assert(detector.processDetectionIfNeeded());
    assert(!detector.exportBatchIfNeeded(5.0).has_value());

    std::optional<TerrainChangeBatch> forced_batch = detector.exportBatchIfNeeded(5.0, true);
    assert(forced_batch.has_value());
    assert(forced_batch->removed_points.size() == 2);
    assert(forced_batch->start_time == 0.0);
    assert(forced_batch->end_time == 5.0);
}

void testRuntimeExportIntervalUpdate() {
    TerrainChangeParameters parameters;
    parameters.export_interval_s = 10.0;
    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession({{0.0, 0.0, 1.0}}, 0.0, "map"));
    detector.setExportIntervalSeconds(20.0);
    assert(!detector.exportBatchIfNeeded(10.0).has_value());
    assert(detector.exportBatchIfNeeded(20.0).has_value());
    bool rejected = false;
    try {
        detector.setExportIntervalSeconds(0.0);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    assert(rejected);
}

void testInvalidInitialPointsAreSkipped() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    TerrainChangeFrontEnd invalid_detector(pseudocodeParameters());
    assert(!invalid_detector.initializeSession({{nan, 0.0, 1.0}}, 0.0, "map"));
    assert(!invalid_detector.ready());

    TerrainChangeFrontEnd detector(pseudocodeParameters());
    assert(detector.initializeSession(
        {
            {nan, 0.0, 1.0},
            {0.10, 0.10, 1.0},
            {0.20, 0.20, 1.0},
        },
        0.0,
        "map"));
    assert(detector.oldPointMaintenance().size() == 2);
}

void testWorldPointAlignerAppliedToSnapshotAndRemoveOutput() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.world_point_aligner = [](const PointXYZ& point) {
        return PointXYZ{
            std::floor(point.x),
            std::floor(point.y),
            std::floor(point.z),
        };
    };

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(
        {
            {0.40, 0.40, 1.40},
            {0.60, 0.60, 1.60},
        },
        0.0,
        "map"));

    detector.saveVehicleTerrainKeyframe(
        {
            {0.40, 0.40, 0.40},
            {0.60, 0.60, 0.60},
        },
        {},
        {},
        Pose3D::identity(),
        5.0);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    for (const PointXYZ& point : batch->removed_points) {
        assert(samePoint(point, {0.0, 0.0, 1.0}));
    }
}

void testMapFrameVehicleCloudIsNotDoubleTransformed() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.surrounding_keyframe_search_radius_m = 100.0;
    parameters.remove_output_prior_map_only = true;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    Pose3D shifted_pose = Pose3D::identity();
    shifted_pose.translation = {5.0, 0.0, 0.0};
    detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, shifted_pose, 5.0, true);
    assert(detector.processDetectionIfNeeded());

    std::optional<TerrainChangeBatch> batch = detector.exportBatchIfNeeded(5.0);
    assert(batch.has_value());
    assert(batch->removed_points.size() == 2);
    for (const RemoveMetadata& record : batch->remove_metadata) {
        assert(record.source_type == TerrainKeyframeSource::PriorMap);
    }
}

void testStationaryKeyframeTimeFallback() {
    TerrainChangeParameters parameters = pseudocodeParameters();
    parameters.keyframe_distance_m = 0.5;
    parameters.keyframe_angle_degrees = 10.0;
    parameters.keyframe_time_interval_s = 2.0;

    TerrainChangeFrontEnd detector(parameters);
    assert(detector.initializeSession(highLayer(), 0.0, "map"));

    const Pose3D pose = Pose3D::identity();
    assert(detector.shouldSaveVehicleTerrainKeyframe(pose, 1.0));
    detector.saveVehicleTerrainKeyframe(lowLayer(), {}, {}, pose, 1.0);

    assert(!detector.shouldSaveVehicleTerrainKeyframe(pose, 2.9));
    assert(detector.shouldSaveVehicleTerrainKeyframe(pose, 3.0));
}

} // namespace

int main(int argc, char** argv) {
    const std::string test_name = argc > 1 ? argv[1] : "all";

    if (test_name == "pseudocode_old_high_new_low_outputs_remove" || test_name == "all") {
        testPseudocodeOldHighNewLowOutputsRemove();
    }
    if (test_name == "observed_add_postprocess_preserves_coordinates" || test_name == "all") {
        testObservedAddPostProcessPreservesCoordinates();
    }
    if (test_name == "observed_add_postprocess_rejects_synthetic_or_unsupported" || test_name == "all") {
        testObservedAddPostProcessRejectsSyntheticOrUnsupportedPoints();
    }
    if (test_name == "observed_add_consolidation_keeps_observed_lower_surface" || test_name == "all") {
        testObservedAddConsolidationKeepsObservedLowerSurface();
    }
    if (test_name == "observed_add_dedupe_matches_float_pcd_coordinates" || test_name == "all") {
        testObservedAddDedupeMatchesFloatPcdCoordinates();
    }
    if (test_name == "observed_add_rejects_upper_layer_and_preserves_actual_points" || test_name == "all") {
        testObservedAddRejectsUpperLayerAndPreservesActualPoints();
    }
    if (test_name == "observed_add_neighbor_filter_rejects_floating_cell_but_keeps_slope" || test_name == "all") {
        testObservedAddNeighborFilterRejectsFloatingCellButKeepsSlope();
    }
    if (test_name == "observed_add_temporal_anchor_rejects_single_batch_plateau_but_keeps_repeated_slope" || test_name == "all") {
        testObservedAddTemporalAnchorRejectsSingleBatchPlateauButKeepsRepeatedSlope();
    }
    if (test_name == "observed_add_protects_direct_single_batch_point_on_stable_slope" || test_name == "all") {
        testObservedAddProtectsDirectSingleBatchPointOnStableSlope();
    }
    if (test_name == "dense_add_observation_cache_does_not_alter_remove_detection" || test_name == "all") {
        testDenseAddObservationCacheDoesNotAlterRemoveDetection();
    }
    if (test_name == "add_output_uses_current_vehicle_lower_layer_only" || test_name == "all") {
        testAddOutputUsesCurrentVehicleLowerLayerOnly();
    }
    if (test_name == "add_output_rejects_floating_high_residue" || test_name == "all") {
        testAddOutputRejectsFloatingHighResidue();
    }
    if (test_name == "add_output_excludes_historical_vehicle_layer_outside_recent_window" || test_name == "all") {
        testAddOutputExcludesHistoricalVehicleLayerOutsideRecentWindow();
    }
    if (test_name == "add_settings_do_not_alter_remove_detection" || test_name == "all") {
        testAddSettingsDoNotAlterRemoveDetection();
    }
    if (test_name == "remove_ratio_uses_old_reference_points_only" || test_name == "all") {
        testRemoveRatioUsesOldReferencePointsOnly();
    }
    if (test_name == "residual_cleanup_recovers_nearby_remove_and_observed_add" || test_name == "all") {
        testResidualCleanupRecoversNearbyRemoveAndObservedAdd();
    }
    if (test_name == "boundary_refine_recovers_sparse_prior_and_observed_add" || test_name == "all") {
        testBoundaryRefineRecoversSparsePriorAndObservedAdd();
    }
    if (test_name == "neighbor_current_surface_supports_remove_and_observed_add" || test_name == "all") {
        testNeighborCurrentSurfaceSupportsRemoveAndObservedAdd();
    }
    if (test_name == "stable_slope_protection_rejects_terrain_sampling_offset_remove" || test_name == "all") {
        testStableSlopeProtectionRejectsTerrainSamplingOffsetRemove();
    }
    if (test_name == "local_surface_overlap_protection_rejects_stable_steep_wall_remove" || test_name == "all") {
        testLocalSurfaceOverlapProtectionRejectsStableSteepWallRemove();
    }
    if (test_name == "prior_low_support_rejects_multi_layer_terrain_remove" || test_name == "all") {
        testPriorLowSupportRejectsMultiLayerTerrainRemove();
    }
    if (test_name == "observed_enclosed_hole_fill_uses_vehicle_points" || test_name == "all") {
        testObservedEnclosedHoleFillUsesVehiclePoints();
    }
    if (test_name == "observed_weak_hole_replaces_sparse_prior" || test_name == "all") {
        testObservedWeakHoleReplacesSparsePrior();
    }
    if (test_name == "dense_add_cache_does_not_create_additional_weak_hole_remove" || test_name == "all") {
        testDenseAddCacheDoesNotCreateAdditionalWeakHoleRemove();
    }
    if (test_name == "pseudocode_new_high_is_ignored" || test_name == "all") {
        testPseudocodeNewHighIsIgnored();
    }
    if (test_name == "vehicle_keyframe_can_be_removed" || test_name == "all") {
        testVehicleKeyframeCanBeRemoved();
    }
    if (test_name == "pseudocode_removes_prior_and_historical_vehicle_high_layers" || test_name == "all") {
        testPseudocodeRemovesPriorAndHistoricalVehicleHighLayers();
    }
    if (test_name == "prior_only_output_excludes_historical_vehicle_high_layers" || test_name == "all") {
        testPriorOnlyOutputExcludesHistoricalVehicleHighLayers();
    }
    if (test_name == "add_waits_for_export_qualified_remove_support" || test_name == "all") {
        testAddWaitsForExportQualifiedRemoveSupport();
    }
    if (test_name == "add_expands_into_remove_supported_b_only_neighbor_cells" || test_name == "all") {
        testAddExpandsIntoRemoveSupportedBOnlyNeighborCells();
    }
    if (test_name == "no_repeated_confirmation_without_new_keyframe" || test_name == "all") {
        testNoRepeatedConfirmationWithoutNewKeyframe();
    }
    if (test_name == "threshold_crossing_output_only" || test_name == "all") {
        testThresholdCrossingOutputOnly();
    }
    if (test_name == "loose_output_threshold_keeps_required_confirmations" || test_name == "all") {
        testLooseOutputThresholdKeepsRequiredConfirmations();
    }
    if (test_name == "final_incomplete_export_requires_force" || test_name == "all") {
        testFinalIncompleteExportRequiresForce();
    }
    if (test_name == "runtime_export_interval_update" || test_name == "all") {
        testRuntimeExportIntervalUpdate();
    }
    if (test_name == "invalid_initial_points_are_skipped" || test_name == "all") {
        testInvalidInitialPointsAreSkipped();
    }
    if (test_name == "world_point_aligner_applied_to_snapshot_and_remove_output" || test_name == "all") {
        testWorldPointAlignerAppliedToSnapshotAndRemoveOutput();
    }
    if (test_name == "map_frame_vehicle_cloud_is_not_double_transformed" || test_name == "all") {
        testMapFrameVehicleCloudIsNotDoubleTransformed();
    }
    if (test_name == "stationary_keyframe_time_fallback" || test_name == "all") {
        testStationaryKeyframeTimeFallback();
    }

    std::cout << "car_detection test passed: " << test_name << "\n";
    return 0;
}
