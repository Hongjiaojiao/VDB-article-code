#pragma once

#include "car_detection/CarTerrainChangeDetector.h"

#include <cstddef>
#include <vector>

namespace car_detection {

struct ObservedAddPostProcessConfig {
    double xy_resolution{0.05};
    double origin_x{0.0};
    double origin_y{0.0};
    double surface_resolution{0.5};
    double surface_percentile{20.0};
    double surface_band_m{0.35};
    // Disabled by default after latest-per-cell B selection. The absolute
    // neighborhood-height filter mistakes steep continuous slopes for
    // floating layers; callers may still enable it for flatter sites.
    int neighbor_radius_cells{0};
    std::size_t neighbor_min_cells{6};
    double neighbor_reference_percentile{75.0};
    double max_above_neighbor_surface_m{0.75};
    int height_filter_iterations{8};
    std::size_t temporal_min_support_batches{2};
    double temporal_surface_match_tolerance_m{0.35};
    int temporal_anchor_radius_cells{8};
    std::size_t temporal_anchor_min_cells{6};
    double temporal_anchor_reference_percentile{75.0};
    double max_above_temporal_anchor_m{1.0};
    // A direct same-cell replacement may be seen in only one batch on a steep
    // slope. Protect it from temporal whole-cell rejection only when nearby
    // stable cells define a well-conditioned, continuous local plane.
    bool protect_direct_remove_slope_cells{true};
    int direct_remove_slope_radius_cells{5};
    std::size_t direct_remove_slope_min_cells{6};
    double direct_remove_slope_max_plane_rmse_m{0.5};
    double direct_remove_slope_max_residual_m{0.5};
};

struct ConsolidatedObservedAdd {
    std::vector<PointXYZ> points;
    std::vector<AddMetadata> metadata;
    std::size_t discarded_duplicate_or_older_points{0};
    std::size_t rejected_floating_points{0};
    std::size_t surface_cells{0};
    std::size_t rejected_surface_cells{0};
    std::size_t temporally_supported_surface_cells{0};
    std::size_t rejected_temporal_surface_cells{0};
    std::size_t rejected_temporal_candidates{0};
    std::size_t direct_remove_surface_cells{0};
    std::size_t protected_direct_remove_slope_cells{0};
    std::size_t protected_direct_remove_slope_candidates{0};
};

// Selects the observed lower surface in each detector-grid cell, then keeps
// one real vehicle observation per target XY voxel column. Point coordinates
// and provenance metadata are copied without snapping, interpolation, or
// height adjustment.
void retainObservedAddPointsByXyVoxel(
    TerrainChangeBatch& batch,
    const ObservedAddPostProcessConfig& config);

// Across batches, removes spatially unsupported upper layers, then rejects
// single-batch upper layers that sit above nearby multi-batch stable terrain.
// The output remains a subset of the original observations.
ConsolidatedObservedAdd consolidateObservedAddBatches(
    const std::vector<TerrainChangeBatch>& batches,
    const ObservedAddPostProcessConfig& config);

} // namespace car_detection
