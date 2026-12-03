#include "car_detection/ObservedAddPostProcessor.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace car_detection {
namespace {

using XyKey = std::pair<long long, long long>;
using SurfaceKey = std::pair<long long, long long>;

struct Candidate {
    PointXYZ point;
    AddMetadata metadata;
    double batch_end_time{0.0};
};

struct SurfaceCell {
    std::vector<std::size_t> candidate_indices;
    double height{0.0};
    std::size_t temporal_support_batches{0};
    bool has_direct_remove_support{false};
    bool active{true};
};

struct SurfaceSelection {
    std::vector<PointXYZ> points;
    std::vector<AddMetadata> metadata;
    std::size_t input_points{0};
    std::size_t surface_cells{0};
    std::size_t rejected_surface_cells{0};
    std::size_t rejected_floating_points{0};
    std::size_t discarded_duplicate_points{0};
    std::size_t temporally_supported_surface_cells{0};
    std::size_t rejected_temporal_surface_cells{0};
    std::size_t rejected_temporal_candidates{0};
    std::size_t direct_remove_surface_cells{0};
    std::size_t protected_direct_remove_slope_cells{0};
    std::size_t protected_direct_remove_slope_candidates{0};
};

void validateConfig(const ObservedAddPostProcessConfig& config) {
    if (!std::isfinite(config.xy_resolution) || config.xy_resolution <= 0.0) {
        throw std::invalid_argument("observed add XY resolution must be finite and > 0");
    }
    if (!std::isfinite(config.origin_x) || !std::isfinite(config.origin_y)) {
        throw std::invalid_argument("observed add XY origin must be finite");
    }
    if (!std::isfinite(config.surface_resolution)
        || config.surface_resolution <= 0.0) {
        throw std::invalid_argument(
            "observed add surface resolution must be finite and > 0");
    }
    if (!std::isfinite(config.surface_percentile)
        || config.surface_percentile < 0.0
        || config.surface_percentile > 100.0) {
        throw std::invalid_argument(
            "observed add surface percentile must be in [0, 100]");
    }
    if (!std::isfinite(config.surface_band_m) || config.surface_band_m < 0.0) {
        throw std::invalid_argument(
            "observed add surface band must be finite and >= 0");
    }
    if (config.neighbor_radius_cells < 0 || config.neighbor_min_cells == 0U) {
        throw std::invalid_argument(
            "observed add neighborhood must have non-negative radius and positive support");
    }
    if (!std::isfinite(config.neighbor_reference_percentile)
        || config.neighbor_reference_percentile < 0.0
        || config.neighbor_reference_percentile > 100.0) {
        throw std::invalid_argument(
            "observed add neighbor reference percentile must be in [0, 100]");
    }
    if (!std::isfinite(config.max_above_neighbor_surface_m)
        || config.max_above_neighbor_surface_m < 0.0) {
        throw std::invalid_argument(
            "observed add neighbor height tolerance must be finite and >= 0");
    }
    if (config.height_filter_iterations < 1) {
        throw std::invalid_argument(
            "observed add height filter iterations must be >= 1");
    }
    if (config.temporal_min_support_batches < 1U) {
        throw std::invalid_argument(
            "observed add temporal support batches must be >= 1");
    }
    if (!std::isfinite(config.temporal_surface_match_tolerance_m)
        || config.temporal_surface_match_tolerance_m < 0.0) {
        throw std::invalid_argument(
            "observed add temporal surface tolerance must be finite and >= 0");
    }
    if (config.temporal_anchor_radius_cells < 0
        || config.temporal_anchor_min_cells == 0U) {
        throw std::invalid_argument(
            "observed add temporal anchor neighborhood is invalid");
    }
    if (!std::isfinite(config.temporal_anchor_reference_percentile)
        || config.temporal_anchor_reference_percentile < 0.0
        || config.temporal_anchor_reference_percentile > 100.0) {
        throw std::invalid_argument(
            "observed add temporal anchor percentile must be in [0, 100]");
    }
    if (!std::isfinite(config.max_above_temporal_anchor_m)
        || config.max_above_temporal_anchor_m < 0.0) {
        throw std::invalid_argument(
            "observed add temporal anchor height tolerance must be finite and >= 0");
    }
    if (config.direct_remove_slope_radius_cells < 0
        || config.direct_remove_slope_min_cells < 3U) {
        throw std::invalid_argument(
            "observed add direct-remove slope neighborhood is invalid");
    }
    if (!std::isfinite(config.direct_remove_slope_max_plane_rmse_m)
        || config.direct_remove_slope_max_plane_rmse_m < 0.0
        || !std::isfinite(config.direct_remove_slope_max_residual_m)
        || config.direct_remove_slope_max_residual_m < 0.0) {
        throw std::invalid_argument(
            "observed add direct-remove slope tolerances must be finite and >= 0");
    }
}

bool isFinite(const PointXYZ& point) {
    return std::isfinite(point.x)
        && std::isfinite(point.y)
        && std::isfinite(point.z);
}

XyKey xyKey(const PointXYZ& point, const ObservedAddPostProcessConfig& config) {
    // The public PCD contract stores XYZ as float32. Build the identity from
    // the serialized representation so two observations cannot become a
    // duplicate XY column only after writing the file.
    const double output_x = static_cast<double>(static_cast<float>(point.x));
    const double output_y = static_cast<double>(static_cast<float>(point.y));
    return {
        static_cast<long long>(
            std::floor((output_x - config.origin_x) / config.xy_resolution + 0.5)),
        static_cast<long long>(
            std::floor((output_y - config.origin_y) / config.xy_resolution + 0.5)),
    };
}

SurfaceKey surfaceKey(
    const PointXYZ& point,
    const ObservedAddPostProcessConfig& config) {
    const double output_x = static_cast<double>(static_cast<float>(point.x));
    const double output_y = static_cast<double>(static_cast<float>(point.y));
    return {
        static_cast<long long>(std::floor(output_x / config.surface_resolution)),
        static_cast<long long>(std::floor(output_y / config.surface_resolution)),
    };
}

double percentile(std::vector<double> values, double percentile_value) {
    if (values.empty()) {
        throw std::runtime_error("cannot compute an observed add percentile without values");
    }
    std::sort(values.begin(), values.end());
    const double rank = (percentile_value / 100.0)
        * static_cast<double>(values.size() - 1U);
    const std::size_t low = static_cast<std::size_t>(std::floor(rank));
    const std::size_t high = static_cast<std::size_t>(std::ceil(rank));
    if (low == high) return values[low];
    const double fraction = rank - static_cast<double>(low);
    return values[low] * (1.0 - fraction) + values[high] * fraction;
}

bool solveThreeByThree(double matrix[3][4], double solution[3]) {
    for (int column = 0; column < 3; ++column) {
        int pivot = column;
        for (int row = column + 1; row < 3; ++row) {
            if (std::abs(matrix[row][column]) > std::abs(matrix[pivot][column])) {
                pivot = row;
            }
        }
        if (std::abs(matrix[pivot][column]) <= 1.0e-10) return false;
        if (pivot != column) {
            for (int item = column; item < 4; ++item) {
                std::swap(matrix[column][item], matrix[pivot][item]);
            }
        }
        const double divisor = matrix[column][column];
        for (int item = column; item < 4; ++item) {
            matrix[column][item] /= divisor;
        }
        for (int row = 0; row < 3; ++row) {
            if (row == column) continue;
            const double factor = matrix[row][column];
            for (int item = column; item < 4; ++item) {
                matrix[row][item] -= factor * matrix[column][item];
            }
        }
    }
    for (int row = 0; row < 3; ++row) solution[row] = matrix[row][3];
    return true;
}

bool followsStableLocalSlope(
    const SurfaceKey& key,
    const SurfaceCell& cell,
    const std::map<SurfaceKey, SurfaceCell>& cells,
    const ObservedAddPostProcessConfig& config) {
    if (!config.protect_direct_remove_slope_cells
        || !cell.has_direct_remove_support
        || config.direct_remove_slope_radius_cells <= 0) {
        return false;
    }

    struct Sample {
        double x{0.0};
        double y{0.0};
        double z{0.0};
    };
    std::vector<Sample> samples;
    for (int dx = -config.direct_remove_slope_radius_cells;
         dx <= config.direct_remove_slope_radius_cells;
         ++dx) {
        for (int dy = -config.direct_remove_slope_radius_cells;
             dy <= config.direct_remove_slope_radius_cells;
             ++dy) {
            if (dx == 0 && dy == 0) continue;
            const auto neighbor = cells.find({key.first + dx, key.second + dy});
            if (neighbor == cells.end()
                || !neighbor->second.active
                || neighbor->second.temporal_support_batches
                    < config.temporal_min_support_batches) {
                continue;
            }
            samples.push_back({
                static_cast<double>(dx) * config.surface_resolution,
                static_cast<double>(dy) * config.surface_resolution,
                neighbor->second.height,
            });
        }
    }
    if (samples.size() < config.direct_remove_slope_min_cells) return false;

    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    double sum_xx = 0.0;
    double sum_xy = 0.0;
    double sum_yy = 0.0;
    double sum_xz = 0.0;
    double sum_yz = 0.0;
    for (const Sample& sample : samples) {
        sum_x += sample.x;
        sum_y += sample.y;
        sum_z += sample.z;
        sum_xx += sample.x * sample.x;
        sum_xy += sample.x * sample.y;
        sum_yy += sample.y * sample.y;
        sum_xz += sample.x * sample.z;
        sum_yz += sample.y * sample.z;
    }
    double normal[3][4]{
        {sum_xx, sum_xy, sum_x, sum_xz},
        {sum_xy, sum_yy, sum_y, sum_yz},
        {sum_x, sum_y, static_cast<double>(samples.size()), sum_z},
    };
    double plane[3]{};
    if (!solveThreeByThree(normal, plane)) return false;

    double squared_error = 0.0;
    for (const Sample& sample : samples) {
        const double predicted =
            plane[0] * sample.x + plane[1] * sample.y + plane[2];
        const double residual = sample.z - predicted;
        squared_error += residual * residual;
    }
    const double rmse = std::sqrt(
        squared_error / static_cast<double>(samples.size()));
    return rmse <= config.direct_remove_slope_max_plane_rmse_m + 1.0e-9
        && std::abs(cell.height - plane[2])
            <= config.direct_remove_slope_max_residual_m + 1.0e-9;
}

void validateObservedAdd(const PointXYZ& point, const AddMetadata& metadata) {
    if (!isFinite(point)) {
        throw std::runtime_error("observed add contains a non-finite point");
    }
    if (metadata.source_type != TerrainKeyframeSource::VehicleLidar
        || metadata.keyframe_id <= 0) {
        throw std::runtime_error(
            "observed add must retain a real vehicle keyframe provenance");
    }
    if (!metadata.replacement_for_remove || metadata.supported_remove_points == 0U) {
        throw std::runtime_error(
            "observed add does not have an export-qualified remove support");
    }
    if (metadata.observed_hole_fill && metadata.remove_support_radius_cells <= 0) {
        throw std::runtime_error(
            "observed hole-fill add does not declare its remove support radius");
    }
    const bool has_hole_fill_role =
        metadata.change_role == "ROLE_NEW_SURFACE_HOLE_FILL";
    if (metadata.observed_hole_fill != has_hole_fill_role) {
        throw std::runtime_error(
            "observed hole-fill add flag and change role are inconsistent");
    }
}

bool shouldReplace(const Candidate& current, const Candidate& incoming) {
    if (incoming.metadata.point_time != current.metadata.point_time) {
        return incoming.metadata.point_time > current.metadata.point_time;
    }
    if (incoming.batch_end_time != current.batch_end_time) {
        return incoming.batch_end_time > current.batch_end_time;
    }
    if (incoming.point.z != current.point.z) {
        return incoming.point.z < current.point.z;
    }
    if (incoming.metadata.keyframe_id != current.metadata.keyframe_id) {
        return incoming.metadata.keyframe_id > current.metadata.keyframe_id;
    }
    return incoming.metadata.point_index < current.metadata.point_index;
}

SurfaceSelection selectObservedSurface(
    std::vector<Candidate> candidates,
    const ObservedAddPostProcessConfig& config,
    bool reject_spatially_floating_cells) {
    SurfaceSelection result;
    result.input_points = candidates.size();
    if (candidates.empty()) return result;

    std::map<SurfaceKey, SurfaceCell> cells;
    std::vector<SurfaceKey> candidate_cells;
    candidate_cells.reserve(candidates.size());
    for (std::size_t index = 0U; index < candidates.size(); ++index) {
        const SurfaceKey key = surfaceKey(candidates[index].point, config);
        candidate_cells.push_back(key);
        SurfaceCell& cell = cells[key];
        cell.candidate_indices.push_back(index);
        const AddMetadata& metadata = candidates[index].metadata;
        if (metadata.replacement_for_remove
            && metadata.supported_remove_points > 0U
            && metadata.remove_support_radius_cells == 0
            && !metadata.observed_hole_fill) {
            cell.has_direct_remove_support = true;
        }
    }
    for (auto& item : cells) {
        std::vector<double> heights;
        heights.reserve(item.second.candidate_indices.size());
        for (const std::size_t index : item.second.candidate_indices) {
            heights.push_back(candidates[index].point.z);
        }
        item.second.height = percentile(
            std::move(heights),
            config.surface_percentile);
        if (item.second.has_direct_remove_support) {
            ++result.direct_remove_surface_cells;
        }
    }
    result.surface_cells = cells.size();

    if (reject_spatially_floating_cells && config.neighbor_radius_cells > 0) {
        for (int iteration = 0; iteration < config.height_filter_iterations; ++iteration) {
            std::vector<SurfaceKey> rejected;
            for (const auto& item : cells) {
                if (!item.second.active) continue;
                std::vector<double> neighbor_heights;
                for (int dx = -config.neighbor_radius_cells;
                     dx <= config.neighbor_radius_cells;
                     ++dx) {
                    for (int dy = -config.neighbor_radius_cells;
                         dy <= config.neighbor_radius_cells;
                         ++dy) {
                        if (dx == 0 && dy == 0) continue;
                        const SurfaceKey neighbor_key{
                            item.first.first + dx,
                            item.first.second + dy,
                        };
                        const auto neighbor = cells.find(neighbor_key);
                        if (neighbor != cells.end() && neighbor->second.active) {
                            neighbor_heights.push_back(neighbor->second.height);
                        }
                    }
                }
                if (neighbor_heights.size() < config.neighbor_min_cells) continue;
                const double reference_height = percentile(
                    std::move(neighbor_heights),
                    config.neighbor_reference_percentile);
                if (item.second.height
                    > reference_height + config.max_above_neighbor_surface_m) {
                    rejected.push_back(item.first);
                }
            }
            if (rejected.empty()) break;
            for (const SurfaceKey& key : rejected) {
                cells.at(key).active = false;
            }
            result.rejected_surface_cells += rejected.size();
        }
    }

    if (reject_spatially_floating_cells
        && config.temporal_anchor_radius_cells > 0) {
        for (auto& item : cells) {
            std::map<double, std::vector<double>> heights_by_batch;
            for (const std::size_t index : item.second.candidate_indices) {
                heights_by_batch[candidates[index].batch_end_time].push_back(
                    candidates[index].point.z);
            }
            for (auto& batch : heights_by_batch) {
                const double batch_height = percentile(
                    std::move(batch.second),
                    config.surface_percentile);
                if (std::abs(batch_height - item.second.height)
                    <= config.temporal_surface_match_tolerance_m + 1.0e-9) {
                    ++item.second.temporal_support_batches;
                }
            }
            if (item.second.active
                && item.second.temporal_support_batches
                    >= config.temporal_min_support_batches) {
                ++result.temporally_supported_surface_cells;
            }
        }

        std::vector<SurfaceKey> rejected;
        for (const auto& item : cells) {
            if (!item.second.active
                || item.second.temporal_support_batches
                    >= config.temporal_min_support_batches) {
                continue;
            }
            std::vector<double> anchor_heights;
            for (int dx = -config.temporal_anchor_radius_cells;
                 dx <= config.temporal_anchor_radius_cells;
                 ++dx) {
                for (int dy = -config.temporal_anchor_radius_cells;
                     dy <= config.temporal_anchor_radius_cells;
                     ++dy) {
                    if (dx == 0 && dy == 0) continue;
                    const SurfaceKey anchor_key{
                        item.first.first + dx,
                        item.first.second + dy,
                    };
                    const auto anchor = cells.find(anchor_key);
                    if (anchor != cells.end()
                        && anchor->second.active
                        && anchor->second.temporal_support_batches
                            >= config.temporal_min_support_batches) {
                        anchor_heights.push_back(anchor->second.height);
                    }
                }
            }
            if (anchor_heights.size() < config.temporal_anchor_min_cells) continue;
            const double reference_height = percentile(
                std::move(anchor_heights),
                config.temporal_anchor_reference_percentile);
            if (item.second.height
                > reference_height + config.max_above_temporal_anchor_m) {
                if (followsStableLocalSlope(item.first, item.second, cells, config)) {
                    ++result.protected_direct_remove_slope_cells;
                    for (const std::size_t index : item.second.candidate_indices) {
                        if (std::abs(candidates[index].point.z - item.second.height)
                            <= config.surface_band_m + 1.0e-9) {
                            ++result.protected_direct_remove_slope_candidates;
                        }
                    }
                    continue;
                }
                rejected.push_back(item.first);
            }
        }
        for (const SurfaceKey& key : rejected) {
            SurfaceCell& cell = cells.at(key);
            for (const std::size_t index : cell.candidate_indices) {
                if (std::abs(candidates[index].point.z - cell.height)
                    <= config.surface_band_m + 1.0e-9) {
                    ++result.rejected_temporal_candidates;
                }
            }
            cell.active = false;
        }
        result.rejected_temporal_surface_cells = rejected.size();
        result.rejected_surface_cells += rejected.size();
    }

    std::vector<bool> accepted(candidates.size(), false);
    std::size_t accepted_candidates = 0U;
    for (std::size_t index = 0U; index < candidates.size(); ++index) {
        const SurfaceCell& cell = cells.at(candidate_cells[index]);
        accepted[index] = cell.active
            && std::abs(candidates[index].point.z - cell.height)
                <= config.surface_band_m + 1.0e-9;
        if (accepted[index]) ++accepted_candidates;
    }
    result.rejected_floating_points = candidates.size() - accepted_candidates;

    std::map<XyKey, std::size_t> selected_by_xy;
    for (std::size_t index = 0U; index < candidates.size(); ++index) {
        if (!accepted[index]) continue;
        const XyKey key = xyKey(candidates[index].point, config);
        const auto selected = selected_by_xy.find(key);
        if (selected == selected_by_xy.end()) {
            selected_by_xy.emplace(key, index);
            continue;
        }

        const std::size_t current_index = selected->second;
        const double current_distance = std::abs(
            candidates[current_index].point.z
            - cells.at(candidate_cells[current_index]).height);
        const double incoming_distance = std::abs(
            candidates[index].point.z - cells.at(candidate_cells[index]).height);
        if (incoming_distance + 1.0e-9 < current_distance
            || (std::abs(incoming_distance - current_distance) <= 1.0e-9
                && shouldReplace(candidates[current_index], candidates[index]))) {
            selected->second = index;
        }
    }

    result.points.reserve(selected_by_xy.size());
    result.metadata.reserve(selected_by_xy.size());
    for (const auto& item : selected_by_xy) {
        const Candidate& selected = candidates[item.second];
        result.points.push_back(selected.point);
        result.metadata.push_back(selected.metadata);
    }
    result.discarded_duplicate_points = accepted_candidates - result.points.size();
    return result;
}

void resetSurfaceStats(TerrainChangeBatch& batch) {
    batch.add_surface_fill_candidate_cells = 0U;
    batch.add_surface_fill_rejected_cells = 0U;
    batch.add_surface_fill_points = 0U;
    batch.add_surface_rejected_floating_points = 0U;
    batch.add_surface_xy_duplicates_discarded = 0U;
}

} // namespace

void retainObservedAddPointsByXyVoxel(
    TerrainChangeBatch& batch,
    const ObservedAddPostProcessConfig& config) {
    validateConfig(config);
    if (batch.added_points.size() != batch.add_metadata.size()) {
        throw std::runtime_error(
            "cannot filter observed add: point/metadata size mismatch");
    }

    batch.add_surface_raw_points = batch.added_points.size();
    resetSurfaceStats(batch);

    std::vector<Candidate> candidates;
    candidates.reserve(batch.added_points.size());
    for (std::size_t i = 0U; i < batch.added_points.size(); ++i) {
        const PointXYZ& point = batch.added_points[i];
        const AddMetadata& metadata = batch.add_metadata[i];
        validateObservedAdd(point, metadata);

        candidates.push_back(Candidate{point, metadata, batch.end_time});
    }

    SurfaceSelection selected = selectObservedSurface(
        std::move(candidates),
        config,
        false);
    batch.added_points = std::move(selected.points);
    batch.add_metadata = std::move(selected.metadata);
    batch.add_surface_regularized_points = batch.added_points.size();
    batch.add_surface_fill_candidate_cells = selected.surface_cells;
    batch.add_surface_fill_rejected_cells = selected.rejected_surface_cells;
    batch.add_surface_rejected_floating_points = selected.rejected_floating_points;
    batch.add_surface_xy_duplicates_discarded = selected.discarded_duplicate_points;
    batch.add_surface_fill_points = static_cast<std::size_t>(std::count_if(
        batch.add_metadata.begin(),
        batch.add_metadata.end(),
        [](const AddMetadata& metadata) { return metadata.observed_hole_fill; }));
}

ConsolidatedObservedAdd consolidateObservedAddBatches(
    const std::vector<TerrainChangeBatch>& batches,
    const ObservedAddPostProcessConfig& config) {
    validateConfig(config);

    std::vector<Candidate> candidates;
    for (const TerrainChangeBatch& batch : batches) {
        if (batch.added_points.size() != batch.add_metadata.size()) {
            throw std::runtime_error(
                "cannot consolidate observed add: point/metadata size mismatch");
        }
        candidates.reserve(candidates.size() + batch.added_points.size());
        for (std::size_t i = 0U; i < batch.added_points.size(); ++i) {
            const PointXYZ& point = batch.added_points[i];
            const AddMetadata& metadata = batch.add_metadata[i];
            validateObservedAdd(point, metadata);

            candidates.push_back(Candidate{point, metadata, batch.end_time});
        }
    }

    SurfaceSelection selected = selectObservedSurface(
        std::move(candidates),
        config,
        true);
    ConsolidatedObservedAdd result;
    result.points = std::move(selected.points);
    result.metadata = std::move(selected.metadata);
    result.discarded_duplicate_or_older_points = selected.discarded_duplicate_points;
    result.rejected_floating_points = selected.rejected_floating_points;
    result.surface_cells = selected.surface_cells;
    result.rejected_surface_cells = selected.rejected_surface_cells;
    result.temporally_supported_surface_cells =
        selected.temporally_supported_surface_cells;
    result.rejected_temporal_surface_cells =
        selected.rejected_temporal_surface_cells;
    result.rejected_temporal_candidates = selected.rejected_temporal_candidates;
    result.direct_remove_surface_cells = selected.direct_remove_surface_cells;
    result.protected_direct_remove_slope_cells =
        selected.protected_direct_remove_slope_cells;
    result.protected_direct_remove_slope_candidates =
        selected.protected_direct_remove_slope_candidates;
    return result;
}

} // namespace car_detection
