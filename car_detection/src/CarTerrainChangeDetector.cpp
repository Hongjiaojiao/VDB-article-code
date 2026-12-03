#include "car_detection/CarTerrainChangeDetector.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include <utility>

namespace car_detection {
namespace {

constexpr double kPi = 3.14159265358979323846;

double clampDouble(double value, double low, double high) {
    return std::max(low, std::min(value, high));
}

double sqr(double value) {
    return value * value;
}

double distance3D(const PointXYZ& lhs, const PointXYZ& rhs) {
    return std::sqrt(sqr(lhs.x - rhs.x) + sqr(lhs.y - rhs.y) + sqr(lhs.z - rhs.z));
}

bool isFinite(const PointXYZ& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

Bounds3D computeBounds(const std::vector<PointXYZ>& points) {
    Bounds3D bounds;
    for (const auto& point : points) {
        if (!isFinite(point)) continue;
        if (!bounds.valid) {
            bounds.min = point;
            bounds.max = point;
            bounds.valid = true;
            continue;
        }
        bounds.min.x = std::min(bounds.min.x, point.x);
        bounds.min.y = std::min(bounds.min.y, point.y);
        bounds.min.z = std::min(bounds.min.z, point.z);
        bounds.max.x = std::max(bounds.max.x, point.x);
        bounds.max.y = std::max(bounds.max.y, point.y);
        bounds.max.z = std::max(bounds.max.z, point.z);
    }
    return bounds;
}

bool detectionAreaIntersects(const PointXYZ& center, double radius, const Bounds3D& bounds) {
    if (!bounds.valid) return false;
    const double closest_x = clampDouble(center.x, bounds.min.x, bounds.max.x);
    const double closest_y = clampDouble(center.y, bounds.min.y, bounds.max.y);
    return sqr(center.x - closest_x) + sqr(center.y - closest_y) <= sqr(radius);
}

double rotationAngleDegrees(const Pose3D& previous, const Pose3D& current) {
    const auto& a = previous.rotation;
    const auto& b = current.rotation;
    const double r00 = a[0] * b[0] + a[3] * b[3] + a[6] * b[6];
    const double r11 = a[1] * b[1] + a[4] * b[4] + a[7] * b[7];
    const double r22 = a[2] * b[2] + a[5] * b[5] + a[8] * b[8];
    const double cos_angle = clampDouble((r00 + r11 + r22 - 1.0) * 0.5, -1.0, 1.0);
    return std::acos(cos_angle) * 180.0 / kPi;
}

double median(std::vector<double> values) {
    if (values.empty()) return 0.0;
    const std::size_t middle = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle), values.end());
    const double upper = values[middle];
    if (values.size() % 2 == 1) return upper;
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(middle - 1), values.end());
    return 0.5 * (values[middle - 1] + upper);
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

std::size_t combineHash(std::size_t seed, std::size_t value) {
    return seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U));
}

struct CellSource {
    SnapshotPoint snapshot_point;
    double h{0.0};
    double time{0.0};
    int keyframe_id{0};
    TerrainKeyframeSource source_type{TerrainKeyframeSource::VehicleLidar};
};

struct Cell {
    std::vector<CellSource> sources;
    double h_low{std::numeric_limits<double>::infinity()};
    double h_high{-std::numeric_limits<double>::infinity()};
};

struct ConfirmedCell {
    GridIndex index;
    double h_recent{0.0};
    double h_history{0.0};
    double lower_time{0.0};
    double upper_time{0.0};
    double z_new{0.0};
    double z_old{0.0};
    std::size_t lower_source_count{0};
    std::size_t upper_source_count{0};
    std::size_t lower_vehicle_points{0};
    std::size_t lower_vehicle_keyframes{0};
    std::size_t removed_count{0};
    std::size_t old_count{0};
    double removed_ratio{0.0};
    std::vector<const CellSource*> visible_old_sources;
    std::set<GridIndex> current_support_cells;
    int region_id{-1};
};

struct LocalHeightPlane {
    bool valid{false};
    double origin_a{0.0};
    double origin_b{0.0};
    double origin_h{0.0};
    double slope_a{0.0};
    double slope_b{0.0};
    double rmse{0.0};

    double predict(double a, double b) const {
        return origin_h + slope_a * (a - origin_a) + slope_b * (b - origin_b);
    }
};

struct SurfaceSample {
    double a{0.0};
    double b{0.0};
    double h{0.0};
    int keyframe_id{0};
};

struct CurrentObservationSamples {
    std::vector<SurfaceSample> samples;
};

struct AddCellStats {
    std::vector<const CellSource*> vehicle_sources;
    std::vector<double> vehicle_heights;
    std::set<int> vehicle_keyframes;
    double current_surface_h{0.0};
    bool current_surface_ready{false};
};

struct AddGridStats {
    std::unordered_map<GridIndex, AddCellStats, GridIndexHash> recent;
    std::unordered_map<GridIndex, AddCellStats, GridIndexHash> all;
};

AddGridStats buildAddGridStats(
    const std::unordered_map<GridIndex, Cell, GridIndexHash>& grid,
    const TerrainChangeParameters& parameters) {
    AddGridStats result;
    result.recent.reserve(grid.size());
    result.all.reserve(grid.size());
    for (const auto& item : grid) {
        AddCellStats recent;
        AddCellStats all;
        double latest_vehicle_time = -std::numeric_limits<double>::infinity();
        for (const CellSource& source : item.second.sources) {
            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full
                || point.source_type != TerrainKeyframeSource::VehicleLidar) {
                continue;
            }
            latest_vehicle_time = std::max(latest_vehicle_time, point.time);
            all.vehicle_sources.push_back(&source);
            all.vehicle_heights.push_back(source.h);
            all.vehicle_keyframes.insert(point.keyframe_id);
        }
        if (!std::isfinite(latest_vehicle_time)) continue;
        all.current_surface_h = percentile(
            all.vehicle_heights,
            parameters.add_surface_percentile);
        all.current_surface_ready = true;
        result.all.emplace(item.first, std::move(all));

        const double cell_recent_cutoff =
            latest_vehicle_time - parameters.recent_time_window_s;
        for (const CellSource& source : item.second.sources) {
            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full
                || point.source_type != TerrainKeyframeSource::VehicleLidar
                || point.time + 1.0e-9 < cell_recent_cutoff) {
                continue;
            }
            recent.vehicle_sources.push_back(&source);
            recent.vehicle_heights.push_back(source.h);
            recent.vehicle_keyframes.insert(point.keyframe_id);
        }
        if (recent.vehicle_heights.empty()) continue;
        recent.current_surface_h = percentile(
            recent.vehicle_heights,
            parameters.add_surface_percentile);
        recent.current_surface_ready = true;
        result.recent.emplace(item.first, std::move(recent));
    }
    return result;
}

LocalHeightPlane fitLocalHeightPlane(const std::vector<SurfaceSample>& samples) {
    LocalHeightPlane plane;
    if (samples.size() < 3U) return plane;

    for (const auto& sample : samples) {
        plane.origin_a += sample.a;
        plane.origin_b += sample.b;
        plane.origin_h += sample.h;
    }
    const double inv_count = 1.0 / static_cast<double>(samples.size());
    plane.origin_a *= inv_count;
    plane.origin_b *= inv_count;
    plane.origin_h *= inv_count;

    double aa = 0.0;
    double ab = 0.0;
    double bb = 0.0;
    double ah = 0.0;
    double bh = 0.0;
    for (const auto& sample : samples) {
        const double da = sample.a - plane.origin_a;
        const double db = sample.b - plane.origin_b;
        const double dh = sample.h - plane.origin_h;
        aa += da * da;
        ab += da * db;
        bb += db * db;
        ah += da * dh;
        bh += db * dh;
    }

    const double determinant = aa * bb - ab * ab;
    if (std::abs(determinant) > 1.0e-9) {
        plane.slope_a = (ah * bb - bh * ab) / determinant;
        plane.slope_b = (aa * bh - ab * ah) / determinant;
    }

    double squared_error_sum = 0.0;
    for (const auto& sample : samples) {
        const double residual = sample.h - plane.predict(sample.a, sample.b);
        squared_error_sum += residual * residual;
    }
    plane.rmse = std::sqrt(squared_error_sum * inv_count);
    plane.valid = true;
    return plane;
}

std::vector<GridIndex> fourNeighbors(const GridIndex& index) {
    return {
        {index.u + 1, index.v},
        {index.u - 1, index.v},
        {index.u, index.v + 1},
        {index.u, index.v - 1},
    };
}

std::set<GridIndex> dilateCells(const std::set<GridIndex>& cells, int radius) {
    if (radius <= 0 || cells.empty()) return cells;
    std::set<GridIndex> result;
    for (const GridIndex& cell : cells) {
        for (int du = -radius; du <= radius; ++du) {
            for (int dv = -radius; dv <= radius; ++dv) {
                result.insert({cell.u + du, cell.v + dv});
            }
        }
    }
    return result;
}

std::set<GridIndex> erodeCells(const std::set<GridIndex>& cells, int radius) {
    if (radius <= 0 || cells.empty()) return cells;
    std::set<GridIndex> result;
    for (const GridIndex& cell : cells) {
        bool keep = true;
        for (int du = -radius; du <= radius && keep; ++du) {
            for (int dv = -radius; dv <= radius; ++dv) {
                if (cells.count({cell.u + du, cell.v + dv}) == 0U) {
                    keep = false;
                    break;
                }
            }
        }
        if (keep) result.insert(cell);
    }
    return result;
}

std::set<GridIndex> closeCells(const std::set<GridIndex>& cells, int radius) {
    return erodeCells(dilateCells(cells, radius), radius);
}

std::set<GridIndex> fillEnclosedHoles(const std::set<GridIndex>& cells) {
    if (cells.empty()) return cells;

    int min_u = cells.begin()->u;
    int max_u = cells.begin()->u;
    int min_v = cells.begin()->v;
    int max_v = cells.begin()->v;
    for (const GridIndex& cell : cells) {
        min_u = std::min(min_u, cell.u);
        max_u = std::max(max_u, cell.u);
        min_v = std::min(min_v, cell.v);
        max_v = std::max(max_v, cell.v);
    }
    --min_u;
    ++max_u;
    --min_v;
    ++max_v;

    const long long width = static_cast<long long>(max_u) - min_u + 1LL;
    const long long height = static_cast<long long>(max_v) - min_v + 1LL;
    if (width <= 0LL || height <= 0LL || width * height > 10000000LL) {
        return cells;
    }

    std::set<GridIndex> exterior;
    std::queue<GridIndex> queue;
    const auto enqueue = [&cells, &exterior, &queue](const GridIndex& cell) {
        if (cells.count(cell) > 0U || !exterior.insert(cell).second) return;
        queue.push(cell);
    };
    for (int u = min_u; u <= max_u; ++u) {
        enqueue({u, min_v});
        enqueue({u, max_v});
    }
    for (int v = min_v; v <= max_v; ++v) {
        enqueue({min_u, v});
        enqueue({max_u, v});
    }
    while (!queue.empty()) {
        const GridIndex current = queue.front();
        queue.pop();
        for (const GridIndex& next : fourNeighbors(current)) {
            if (next.u < min_u || next.u > max_u || next.v < min_v || next.v > max_v) {
                continue;
            }
            enqueue(next);
        }
    }

    std::set<GridIndex> filled = cells;
    for (int u = min_u + 1; u < max_u; ++u) {
        for (int v = min_v + 1; v < max_v; ++v) {
            const GridIndex cell{u, v};
            if (cells.count(cell) == 0U && exterior.count(cell) == 0U) {
                filled.insert(cell);
            }
        }
    }
    return filled;
}

std::set<GridIndex> limitHoleComponents(
    const std::set<GridIndex>& candidates,
    std::size_t max_component_cells,
    std::size_t max_total_cells) {
    std::set<GridIndex> accepted;
    std::set<GridIndex> visited;
    for (const GridIndex& seed : candidates) {
        if (!visited.insert(seed).second) continue;
        std::vector<GridIndex> component;
        std::queue<GridIndex> queue;
        queue.push(seed);
        while (!queue.empty()) {
            const GridIndex current = queue.front();
            queue.pop();
            component.push_back(current);
            for (const GridIndex& neighbor : fourNeighbors(current)) {
                if (candidates.count(neighbor) == 0U) continue;
                if (!visited.insert(neighbor).second) continue;
                queue.push(neighbor);
            }
        }
        if (component.size() > max_component_cells) continue;
        if (accepted.size() + component.size() > max_total_cells) continue;
        accepted.insert(component.begin(), component.end());
    }
    return accepted;
}

struct HeightSupportBand {
    double p10{0.0};
    double p90{0.0};
    std::size_t directional_cells{0};
};

bool directionalPriorSupportBand(
    const GridIndex& candidate,
    const std::unordered_map<GridIndex, Cell, GridIndexHash>& grid,
    int radius,
    std::size_t min_points_per_cell,
    std::size_t min_directional_cells,
    HeightSupportBand& band) {
    std::vector<double> support_heights;
    for (const GridIndex& direction : std::vector<GridIndex>{
             {1, 0}, {-1, 0}, {0, 1}, {0, -1}}) {
        for (int step = 1; step <= radius; ++step) {
            const GridIndex support_cell{
                candidate.u + direction.u * step,
                candidate.v + direction.v * step,
            };
            const auto cell_it = grid.find(support_cell);
            if (cell_it == grid.end()) continue;

            std::vector<double> cell_heights;
            for (const CellSource& source : cell_it->second.sources) {
                if (source.snapshot_point.cloud_type != CloudType::Full) continue;
                if (source.source_type != TerrainKeyframeSource::PriorMap) continue;
                cell_heights.push_back(source.h);
            }
            if (cell_heights.size() < min_points_per_cell) continue;
            support_heights.insert(
                support_heights.end(),
                cell_heights.begin(),
                cell_heights.end());
            ++band.directional_cells;
            break;
        }
    }
    if (band.directional_cells < min_directional_cells || support_heights.empty()) {
        return false;
    }
    band.p10 = percentile(support_heights, 10.0);
    band.p90 = percentile(std::move(support_heights), 90.0);
    return true;
}

OldPointKey oldPointKeyForSource(const CellSource& source) {
    return {
        source.snapshot_point.keyframe_id,
        source.snapshot_point.cloud_type,
        source.snapshot_point.point_index,
    };
}

bool isLowerLayerSource(
    const CellSource& source,
    const Cell& cell,
    const TerrainChangeParameters& parameters) {
    return source.h <= cell.h_low + parameters.layer_band_m;
}

bool isUpperLayerSource(
    const CellSource& source,
    const Cell& cell,
    const TerrainChangeParameters& parameters) {
    return source.h >= cell.h_high - parameters.layer_band_m;
}

bool hasPseudocodeExcavationLayerOrder(
    double lower_time,
    double upper_time,
    const TerrainChangeParameters& parameters) {
    const double layer_time_diff = upper_time - lower_time;
    return std::abs(layer_time_diff) >= parameters.min_layer_time_separation_s
        && layer_time_diff <= 0.0;
}

bool isOldHighSourceForCell(
    const CellSource& source,
    const ConfirmedCell& cell,
    const TerrainChangeParameters& parameters) {
    const double remove_clearance =
        std::max(parameters.write_band_m, parameters.remove_clearance_m);
    return source.h > cell.h_recent + remove_clearance;
}

} // namespace

Pose3D Pose3D::identity() {
    return {};
}

Pose3D Pose3D::fromYaw(double yaw_radians, PointXYZ translation) {
    Pose3D pose;
    const double c = std::cos(yaw_radians);
    const double s = std::sin(yaw_radians);
    pose.rotation = {c, -s, 0.0,
                     s,  c, 0.0,
                     0.0, 0.0, 1.0};
    pose.translation = translation;
    return pose;
}

PointXYZ Pose3D::transformPoint(const PointXYZ& point) const {
    return {
        rotation[0] * point.x + rotation[1] * point.y + rotation[2] * point.z + translation.x,
        rotation[3] * point.x + rotation[4] * point.y + rotation[5] * point.z + translation.y,
        rotation[6] * point.x + rotation[7] * point.y + rotation[8] * point.z + translation.z,
        point.rgb_r, point.rgb_g, point.rgb_b, point.has_rgb,
    };
}

std::size_t GridIndexHash::operator()(const GridIndex& index) const {
    std::size_t seed = std::hash<int>{}(index.u);
    return combineHash(seed, std::hash<int>{}(index.v));
}

std::size_t OldPointKeyHash::operator()(const OldPointKey& key) const {
    std::size_t seed = std::hash<int>{}(key.keyframe_id);
    seed = combineHash(seed, std::hash<int>{}(static_cast<int>(key.cloud_type)));
    return combineHash(seed, std::hash<std::size_t>{}(key.point_index));
}

TerrainChangeFrontEnd::TerrainChangeFrontEnd(TerrainChangeParameters parameters)
    : parameters_(std::move(parameters)) {
    if (parameters_.grid_resolution_m <= 0.0) {
        throw std::invalid_argument("grid_resolution_m must be positive");
    }
    if (!std::isnan(parameters_.remove_stale_weight_max)
        && (parameters_.remove_stale_weight_max < 0.0 || parameters_.remove_stale_weight_max > 1.0)) {
        throw std::invalid_argument("remove_stale_weight_max must be in [0, 1] when set");
    }
    if (parameters_.remove_support_neighbor_cells < 0) {
        throw std::invalid_argument("remove_support_neighbor_cells must be non-negative");
    }
    if (parameters_.remove_support_surface_percentile < 0.0
        || parameters_.remove_support_surface_percentile > 100.0) {
        throw std::invalid_argument("remove_support_surface_percentile must be in [0, 100]");
    }
    if (parameters_.boundary_refine_cells < 0) {
        throw std::invalid_argument("boundary_refine_cells must be non-negative");
    }
    if (parameters_.residual_cleanup_near_change_cells < 0) {
        throw std::invalid_argument("residual_cleanup_near_change_cells must be non-negative");
    }
    if (parameters_.residual_cleanup_min_region_cells < 1U) {
        throw std::invalid_argument("residual_cleanup_min_region_cells must be positive");
    }
    if (parameters_.stable_slope_remove_radius_cells < 0) {
        throw std::invalid_argument("stable_slope_remove_radius_cells must be non-negative");
    }
    if (parameters_.stable_slope_remove_min_cells < 3U) {
        throw std::invalid_argument("stable_slope_remove_min_cells must be >= 3");
    }
    if (parameters_.stable_slope_remove_max_plane_rmse_m < 0.0
        || parameters_.stable_slope_remove_max_residual_m < 0.0) {
        throw std::invalid_argument("stable slope remove tolerances must be non-negative");
    }
    if (parameters_.stable_slope_remove_min_protected_ratio < 0.0
        || parameters_.stable_slope_remove_min_protected_ratio > 1.0) {
        throw std::invalid_argument("stable_slope_remove_min_protected_ratio must be in [0, 1]");
    }
    if (parameters_.local_surface_overlap_radius_cells < 0) {
        throw std::invalid_argument("local_surface_overlap_radius_cells must be non-negative");
    }
    if (parameters_.local_surface_overlap_min_samples < 1U) {
        throw std::invalid_argument("local_surface_overlap_min_samples must be positive");
    }
    if (parameters_.local_surface_overlap_min_keyframes < 1U) {
        throw std::invalid_argument("local_surface_overlap_min_keyframes must be positive");
    }
    if (parameters_.local_surface_overlap_max_distance_m < 0.0) {
        throw std::invalid_argument("local_surface_overlap_max_distance_m must be non-negative");
    }
    if (parameters_.local_surface_overlap_min_protected_ratio < 0.0
        || parameters_.local_surface_overlap_min_protected_ratio > 1.0) {
        throw std::invalid_argument("local_surface_overlap_min_protected_ratio must be in [0, 1]");
    }
}

void TerrainChangeFrontEnd::clear() {
    terrain_change_ready_ = false;
    terrain_change_keyframes_.clear();
    old_point_maintenance_.clear();
    add_point_maintenance_.clear();
    candidate_cell_tracks_.clear();
    pending_batches_.clear();
    last_diagnostics_ = TerrainChangeDiagnostics{};

    latest_vehicle_keyframe_id_ = -1;
    last_detection_vehicle_keyframe_id_ = -1;
    last_detection_time_ = 0.0;
    batch_start_time_ = 0.0;
    next_snapshot_id_ = 1;
    next_region_id_ = 1;
    next_batch_id_ = 1;
    terrain_change_epoch_ = 0;
}

bool TerrainChangeFrontEnd::initializeSession(
    const std::vector<PointXYZ>& prior_map_cloud,
    double map_snapshot_time,
    const std::string& frame_id) {
    const int preserved_next_batch_id = next_batch_id_;
    clear();
    next_batch_id_ = preserved_next_batch_id;

    if (prior_map_cloud.empty()) {
        return false;
    }

    TerrainKeyframe prior_keyframe = buildPriorMapKeyframe(prior_map_cloud, map_snapshot_time, frame_id);
    if (!prior_keyframe.map_bounds.valid) {
        return false;
    }
    terrain_change_keyframes_.push_back(std::move(prior_keyframe));
    initializePriorPointStates(terrain_change_keyframes_.front());

    last_detection_time_ = map_snapshot_time;
    batch_start_time_ = map_snapshot_time;
    terrain_change_ready_ = true;
    return true;
}

TerrainKeyframe TerrainChangeFrontEnd::buildPriorMapKeyframe(
    const std::vector<PointXYZ>& prior_map_cloud,
    double map_snapshot_time,
    const std::string& frame_id) const {
    TerrainKeyframe keyframe;
    keyframe.keyframe_id = 0;
    keyframe.source_type = TerrainKeyframeSource::PriorMap;
    keyframe.time = map_snapshot_time;
    keyframe.pose = Pose3D::identity();
    keyframe.full_cloud.reserve(prior_map_cloud.size());
    for (const PointXYZ& point : prior_map_cloud) {
        if (!isFinite(point)) continue;
        keyframe.full_cloud.push_back(alignWorldPoint(point));
    }
    keyframe.map_bounds = computeBounds(keyframe.full_cloud);
    keyframe.frame_id = frame_id;
    keyframe.fixed_reference = true;
    return keyframe;
}

void TerrainChangeFrontEnd::initializePriorPointStates(const TerrainKeyframe& prior_keyframe) {
    for (std::size_t point_id = 0; point_id < prior_keyframe.full_cloud.size(); ++point_id) {
        if (!isFinite(prior_keyframe.full_cloud[point_id])) continue;

        OldPointKey key{prior_keyframe.keyframe_id, CloudType::Full, point_id};

        OldPointMaintenance track;
        track.key = key;
        track.source_type = TerrainKeyframeSource::PriorMap;
        track.point = prior_keyframe.full_cloud[point_id];
        track.time = prior_keyframe.time;
        track.state = OldPointState::Active;
        track.valid_weight = 1.0;
        old_point_maintenance_[key] = std::move(track);
    }
}

bool TerrainChangeFrontEnd::shouldSaveVehicleTerrainKeyframe(const Pose3D& current_pose) const {
    return shouldSaveVehicleTerrainKeyframe(current_pose, std::numeric_limits<double>::quiet_NaN());
}

bool TerrainChangeFrontEnd::shouldSaveVehicleTerrainKeyframe(
    const Pose3D& current_pose,
    double current_time) const {
    if (latest_vehicle_keyframe_id_ < 0) {
        return true;
    }

    const TerrainKeyframe& previous = terrain_change_keyframes_[latest_vehicle_keyframe_id_];
    const double delta_distance = distance3D(previous.pose.translation, current_pose.translation);
    const double delta_angle = rotationAngleDegrees(previous.pose, current_pose);
    if (delta_distance >= parameters_.keyframe_distance_m
        || delta_angle >= parameters_.keyframe_angle_degrees) {
        return true;
    }

    return parameters_.keyframe_time_interval_s > 0.0
        && std::isfinite(current_time)
        && current_time >= previous.time
        && current_time - previous.time >= parameters_.keyframe_time_interval_s;
}

int TerrainChangeFrontEnd::saveVehicleTerrainKeyframe(
    const std::vector<PointXYZ>& full_cloud,
    const std::vector<PointXYZ>& corner_cloud,
    const std::vector<PointXYZ>& surf_cloud,
    const Pose3D& current_pose,
    double current_time,
    bool cloud_already_in_map_frame,
    const std::vector<PointXYZ>& add_observation_cloud) {
    if (!terrain_change_ready_) {
        return -1;
    }

    TerrainKeyframe keyframe;
    keyframe.keyframe_id = static_cast<int>(terrain_change_keyframes_.size());
    keyframe.source_type = TerrainKeyframeSource::VehicleLidar;
    keyframe.time = current_time;
    keyframe.pose = current_pose;
    keyframe.full_cloud = full_cloud;
    keyframe.add_observation_cloud = add_observation_cloud;
    keyframe.corner_cloud = corner_cloud;
    keyframe.surf_cloud = surf_cloud;
    keyframe.map_bounds = cloud_already_in_map_frame
        ? computeBounds(full_cloud)
        : computeAlignedTransformedBounds(full_cloud, current_pose);
    keyframe.frame_id = parameters_.odometry_frame;
    keyframe.fixed_reference = false;
    keyframe.cloud_in_map_frame = cloud_already_in_map_frame;
    const std::vector<PointXYZ>& indexed_add_observations =
        keyframe.add_observation_cloud.empty()
            ? keyframe.full_cloud
            : keyframe.add_observation_cloud;
    keyframe.add_observation_indices_by_cell.reserve(
        std::max<std::size_t>(1U, indexed_add_observations.size() / 16U));
    for (std::size_t point_id = 0U;
         point_id < indexed_add_observations.size();
         ++point_id) {
        const PointXYZ point_map = alignWorldPoint(
            keyframe.cloud_in_map_frame
                ? indexed_add_observations[point_id]
                : keyframe.pose.transformPoint(indexed_add_observations[point_id]));
        if (!isFinite(point_map)) continue;
        keyframe.add_observation_indices_by_cell[gridIndexForPoint(point_map)]
            .push_back(point_id);
    }

    const int id = keyframe.keyframe_id;
    terrain_change_keyframes_.push_back(std::move(keyframe));
    latest_vehicle_keyframe_id_ = id;
    return id;
}

std::optional<TerrainChangeEvidenceUpdateArray> TerrainChangeFrontEnd::detectIfNeeded() {
    if (!terrain_change_ready_ || latest_vehicle_keyframe_id_ < 0) {
        return std::nullopt;
    }

    const double current_time = terrain_change_keyframes_[latest_vehicle_keyframe_id_].time;
    if (current_time - last_detection_time_ < parameters_.detection_interval_s) {
        return std::nullopt;
    }

    if (latest_vehicle_keyframe_id_ <= last_detection_vehicle_keyframe_id_) {
        last_detection_time_ = current_time;
        return std::nullopt;
    }

    const double prior_time = terrain_change_keyframes_.front().time;
    if (current_time - prior_time < parameters_.min_layer_time_separation_s) {
        return std::nullopt;
    }

    const std::vector<int> active_keyframes =
        selectTerrainChangeActiveKeyframes(latest_vehicle_keyframe_id_);

    if (!canRunTerrainChangeDetection(active_keyframes)) {
        last_detection_time_ = current_time;
        return std::nullopt;
    }

    TerrainChangeSnapshot snapshot = buildTerrainChangeSnapshot(active_keyframes);
    TerrainChangeEvidenceUpdateArray evidence = detectSnapshot(snapshot);

    last_detection_time_ = current_time;
    last_detection_vehicle_keyframe_id_ = latest_vehicle_keyframe_id_;
    return evidence;
}

bool TerrainChangeFrontEnd::processDetectionIfNeeded() {
    std::optional<TerrainChangeEvidenceUpdateArray> evidence = detectIfNeeded();
    if (!evidence.has_value()) {
        return false;
    }
    applyEvidence(*evidence);
    return true;
}

std::vector<int> TerrainChangeFrontEnd::selectTerrainChangeActiveKeyframes(
    int current_vehicle_keyframe_id) const {
    std::set<int> active_set;
    const TerrainKeyframe& current_keyframe = terrain_change_keyframes_[current_vehicle_keyframe_id];
    const PointXYZ center = current_keyframe.pose.translation;
    const double current_time = current_keyframe.time;

    const TerrainKeyframe& prior_keyframe = terrain_change_keyframes_.front();
    if (detectionAreaIntersects(
            center,
            parameters_.surrounding_keyframe_search_radius_m,
            prior_keyframe.map_bounds)) {
        active_set.insert(0);
    }

    for (int key = 1; key <= current_vehicle_keyframe_id; ++key) {
        const TerrainKeyframe& frame = terrain_change_keyframes_[key];
        if (frame.source_type != TerrainKeyframeSource::VehicleLidar) continue;
        if (distance3D(frame.pose.translation, center)
            <= parameters_.surrounding_keyframe_search_radius_m) {
            active_set.insert(key);
        }
    }

    for (int key = current_vehicle_keyframe_id; key >= 1; --key) {
        const TerrainKeyframe& frame = terrain_change_keyframes_[key];
        if (frame.source_type != TerrainKeyframeSource::VehicleLidar) continue;
        if (current_time - frame.time < parameters_.recent_time_window_s) {
            active_set.insert(key);
        } else {
            break;
        }
    }

    return {active_set.begin(), active_set.end()};
}

bool TerrainChangeFrontEnd::canRunTerrainChangeDetection(const std::vector<int>& active_keyframes) const {
    bool has_prior_frame = false;
    std::size_t vehicle_frame_count = 0;
    for (const int keyframe_id : active_keyframes) {
        const TerrainKeyframe& keyframe = terrain_change_keyframes_[keyframe_id];
        if (keyframe_id == 0 && keyframe.source_type == TerrainKeyframeSource::PriorMap) {
            has_prior_frame = true;
        }
        if (keyframe.source_type == TerrainKeyframeSource::VehicleLidar) {
            ++vehicle_frame_count;
        }
    }

    return has_prior_frame
        && vehicle_frame_count >= parameters_.min_vehicle_keyframes
        && active_keyframes.size() >= parameters_.min_active_keyframes;
}

TerrainChangeSnapshot TerrainChangeFrontEnd::buildTerrainChangeSnapshot(
    const std::vector<int>& active_keyframes) {
    TerrainChangeSnapshot snapshot;
    snapshot.snapshot_id = next_snapshot_id_++;
    snapshot.current_keyframe_id = latest_vehicle_keyframe_id_;
    snapshot.stamp = terrain_change_keyframes_[latest_vehicle_keyframe_id_].time;

    for (const int keyframe_id : active_keyframes) {
        const TerrainKeyframe& keyframe = terrain_change_keyframes_[keyframe_id];
        if (keyframe.source_type == TerrainKeyframeSource::PriorMap) {
            appendPriorMapCloud(snapshot, keyframe);
            continue;
        }

        snapshot.active_vehicle_keyframe_ids.push_back(keyframe_id);

        appendTerrainSnapshotCloud(
            snapshot, keyframe_id, CloudType::Full, keyframe.full_cloud, keyframe.pose, keyframe.cloud_in_map_frame);
        appendTerrainSnapshotCloud(
            snapshot, keyframe_id, CloudType::Corner, keyframe.corner_cloud, keyframe.pose, keyframe.cloud_in_map_frame);
        appendTerrainSnapshotCloud(
            snapshot, keyframe_id, CloudType::Surf, keyframe.surf_cloud, keyframe.pose, keyframe.cloud_in_map_frame);
    }

    return snapshot;
}

void TerrainChangeFrontEnd::appendPriorMapCloud(
    TerrainChangeSnapshot& snapshot,
    const TerrainKeyframe& prior_keyframe) const {
    PointXYZ current_center = prior_keyframe.pose.translation;
    bool filter_by_current_radius = false;
    if (snapshot.current_keyframe_id >= 0
        && snapshot.current_keyframe_id < static_cast<int>(terrain_change_keyframes_.size())) {
        current_center = terrain_change_keyframes_[snapshot.current_keyframe_id].pose.translation;
        filter_by_current_radius = prior_keyframe.fixed_reference;
    }
    const double radius_sq = sqr(parameters_.surrounding_keyframe_search_radius_m);

    for (std::size_t point_id = 0; point_id < prior_keyframe.full_cloud.size(); ++point_id) {
        OldPointKey point_key{0, CloudType::Full, point_id};
        const auto track_it = old_point_maintenance_.find(point_key);
        if (track_it == old_point_maintenance_.end()) continue;
        const OldPointMaintenance& track = track_it->second;
        if (!oldPointStateParticipates(track.state)) continue;

        SnapshotPoint snapshot_point;
        const PointXYZ& point = prior_keyframe.full_cloud[point_id];
        if (!isFinite(point)) continue;
        if (filter_by_current_radius
            && sqr(point.x - current_center.x) + sqr(point.y - current_center.y) > radius_sq) {
            continue;
        }

        snapshot_point.keyframe_id = 0;
        snapshot_point.point_index = point_id;
        snapshot_point.cloud_type = CloudType::Full;
        snapshot_point.source_type = TerrainKeyframeSource::PriorMap;
        snapshot_point.point = point;
        snapshot_point.time = prior_keyframe.time;
        snapshot_point.state = track.state;
        snapshot_point.weight = track.valid_weight;
        snapshot_point.confirmations = track.remove_confirmations;
        snapshot.points.push_back(snapshot_point);
    }
}

void TerrainChangeFrontEnd::appendTerrainSnapshotCloud(
    TerrainChangeSnapshot& snapshot,
    int keyframe_id,
    CloudType cloud_type,
    const std::vector<PointXYZ>& cloud,
    const Pose3D& transform,
    bool cloud_in_map_frame) const {
    for (std::size_t point_id = 0; point_id < cloud.size(); ++point_id) {
        const OldPointState state = pointStateAt(keyframe_id, cloud_type, point_id);
        if (cloud_type == CloudType::Full && !oldPointStateParticipates(state)) {
            continue;
        }
        if ((cloud_type == CloudType::Corner || cloud_type == CloudType::Surf)
            && state == OldPointState::RejectedNonTerrain) {
            continue;
        }

        const PointXYZ point_map = alignWorldPoint(
            cloud_in_map_frame ? cloud[point_id] : transform.transformPoint(cloud[point_id]));
        if (!isFinite(point_map)) continue;

        SnapshotPoint snapshot_point;
        snapshot_point.keyframe_id = keyframe_id;
        snapshot_point.point_index = point_id;
        snapshot_point.cloud_type = cloud_type;
        snapshot_point.source_type = TerrainKeyframeSource::VehicleLidar;
        snapshot_point.point = point_map;
        snapshot_point.time = terrain_change_keyframes_[keyframe_id].time;
        snapshot_point.state = state;
        snapshot_point.weight = pointWeightAt(keyframe_id, cloud_type, point_id);
        snapshot_point.confirmations = pointConfirmationAt(keyframe_id, cloud_type, point_id);
        snapshot.points.push_back(snapshot_point);
    }
}

TerrainChangeEvidenceUpdateArray TerrainChangeFrontEnd::detectSnapshot(
    const TerrainChangeSnapshot& snapshot) {
    std::unordered_map<GridIndex, Cell, GridIndexHash> grid;
    std::set<int> active_keyframes;
    std::size_t full_point_count = 0;

    for (const SnapshotPoint& point : snapshot.points) {
        active_keyframes.insert(point.keyframe_id);
        if (point.cloud_type != CloudType::Full) {
            continue;
        }
        ++full_point_count;

        const HeightProjection projection = convertByHeightAxis(point.point);
        GridIndex cell_index{
            static_cast<int>(std::floor(projection.a / parameters_.grid_resolution_m)),
            static_cast<int>(std::floor(projection.b / parameters_.grid_resolution_m)),
        };

        CellSource source;
        source.snapshot_point = point;
        source.h = projection.h;
        source.time = point.time;
        source.keyframe_id = point.keyframe_id;
        source.source_type = point.source_type;

        Cell& cell = grid[cell_index];
        cell.sources.push_back(std::move(source));
        cell.h_low = std::min(cell.h_low, projection.h);
        cell.h_high = std::max(cell.h_high, projection.h);
    }

    TerrainChangeEvidenceUpdateArray evidence_array;
    evidence_array.snapshot_id = snapshot.snapshot_id;
    evidence_array.observation_time = snapshot.stamp;

    TerrainChangeDiagnostics diagnostics;
    diagnostics.snapshot_id = snapshot.snapshot_id;
    diagnostics.stamp = snapshot.stamp;
    diagnostics.active_keyframes = active_keyframes.size();
    diagnostics.snapshot_points = snapshot.points.size();
    diagnostics.full_points = full_point_count;
    diagnostics.grid_cells = grid.size();

    if (active_keyframes.size() < parameters_.min_active_keyframes) {
        last_diagnostics_ = diagnostics;
        return evidence_array;
    }

    struct CurrentSurfaceSupport {
        double surface_h{0.0};
        std::vector<double> times;
        std::set<int> keyframes;
        std::set<GridIndex> source_cells;
        std::vector<SurfaceSample> plane_samples;
        std::size_t points{0U};
        int radius{0};
    };

    std::unordered_map<GridIndex, CurrentSurfaceSupport, GridIndexHash>
        current_surface_by_cell;
    current_surface_by_cell.reserve(grid.size());
    std::unordered_map<GridIndex, CurrentObservationSamples, GridIndexHash>
        current_observation_samples_by_cell;
    current_observation_samples_by_cell.reserve(grid.size());
    const double recent_cutoff = snapshot.stamp - parameters_.recent_time_window_s;
    for (const auto& item : grid) {
        std::vector<double> heights;
        CurrentSurfaceSupport support;
        double latest_vehicle_time =
            -std::numeric_limits<double>::infinity();
        for (const CellSource& source : item.second.sources) {
            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full) continue;
            if (point.source_type != TerrainKeyframeSource::VehicleLidar) continue;
            latest_vehicle_time = std::max(latest_vehicle_time, point.time);
        }
        const double cell_recent_cutoff =
            latest_vehicle_time - parameters_.recent_time_window_s;
        for (const CellSource& source : item.second.sources) {
            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full) continue;
            if (point.source_type != TerrainKeyframeSource::VehicleLidar) continue;
            const HeightProjection projection =
                convertByHeightAxis(point.point);
            if (point.time + 1.0e-9 >= cell_recent_cutoff) {
                CurrentObservationSamples& observation_samples =
                    current_observation_samples_by_cell[item.first];
                if (observation_samples.samples.size() < 64U) {
                    observation_samples.samples.push_back(
                        {projection.a, projection.b, projection.h, source.keyframe_id});
                }
            }
            if (point.time + 1.0e-9 < recent_cutoff) continue;
            heights.push_back(source.h);
            support.times.push_back(source.time);
            support.keyframes.insert(source.keyframe_id);
            if (support.plane_samples.size() < 16U) {
                support.plane_samples.push_back(
                    {projection.a, projection.b, projection.h, source.keyframe_id});
            }
        }
        support.points = heights.size();
        if (support.points < parameters_.min_current_support_points
            || support.keyframes.size()
                < parameters_.min_current_support_keyframes) {
            continue;
        }
        support.surface_h = percentile(
            std::move(heights),
            parameters_.remove_support_surface_percentile);
        support.source_cells.insert(item.first);
        current_surface_by_cell.emplace(item.first, std::move(support));
    }
    diagnostics.support_cells = current_surface_by_cell.size();

    const auto lookupCurrentSurface = [this, &current_surface_by_cell](
                                          const GridIndex& index)
        -> std::optional<CurrentSurfaceSupport> {
        const auto direct = current_surface_by_cell.find(index);
        if (direct != current_surface_by_cell.end()) return direct->second;

        for (int radius = 1; radius <= parameters_.remove_support_neighbor_cells; ++radius) {
            std::vector<double> surfaces;
            CurrentSurfaceSupport combined;
            combined.radius = radius;
            for (int du = -radius; du <= radius; ++du) {
                for (int dv = -radius; dv <= radius; ++dv) {
                    if (std::max(std::abs(du), std::abs(dv)) != radius) continue;
                    const auto neighbor = current_surface_by_cell.find(
                        {index.u + du, index.v + dv});
                    if (neighbor == current_surface_by_cell.end()) continue;
                    surfaces.push_back(neighbor->second.surface_h);
                    combined.points += neighbor->second.points;
                    combined.times.insert(
                        combined.times.end(),
                        neighbor->second.times.begin(),
                        neighbor->second.times.end());
                    combined.keyframes.insert(
                        neighbor->second.keyframes.begin(),
                        neighbor->second.keyframes.end());
                    combined.source_cells.insert(
                        neighbor->second.source_cells.begin(),
                        neighbor->second.source_cells.end());
                    combined.plane_samples.insert(
                        combined.plane_samples.end(),
                        neighbor->second.plane_samples.begin(),
                        neighbor->second.plane_samples.end());
                }
            }
            if (!surfaces.empty()) {
                combined.surface_h = median(std::move(surfaces));
                return combined;
            }
        }
        return std::nullopt;
    };

    std::vector<ConfirmedCell> confirmed_cells;
    std::set<GridIndex> direct_candidate_cells;
    for (const auto& item : grid) {
        const GridIndex& cell_index = item.first;
        const Cell& cell = item.second;
        ++diagnostics.cells_considered;
        if (cell.sources.size() < parameters_.min_cell_points) continue;

        const double height_gap = cell.h_high - cell.h_low;
        if (height_gap < parameters_.tau_down_m) continue;
        ++diagnostics.cells_height_gap_pass;

        std::vector<double> lower_times;
        std::vector<double> upper_times;
        std::set<int> lower_vehicle_keyframes;
        std::size_t lower_vehicle_points = 0;
        lower_times.reserve(cell.sources.size());
        upper_times.reserve(cell.sources.size());
        for (const CellSource& source : cell.sources) {
            if (isLowerLayerSource(source, cell, parameters_)) {
                lower_times.push_back(source.time);
                if (source.source_type == TerrainKeyframeSource::VehicleLidar) {
                    ++lower_vehicle_points;
                    lower_vehicle_keyframes.insert(source.keyframe_id);
                }
            }
            if (isUpperLayerSource(source, cell, parameters_)) {
                upper_times.push_back(source.time);
            }
        }
        if (lower_times.size() < parameters_.min_layer_points) continue;
        if (upper_times.size() < parameters_.min_layer_points) continue;
        if (lower_vehicle_points < parameters_.min_current_support_points) continue;
        if (lower_vehicle_keyframes.size() < parameters_.min_current_support_keyframes) continue;

        const double lower_time = median(lower_times);
        const double upper_time = median(upper_times);
        if (!hasPseudocodeExcavationLayerOrder(lower_time, upper_time, parameters_)) {
            continue;
        }

        direct_candidate_cells.insert(cell_index);
        ++diagnostics.raw_candidate_cells;

        CandidateCellTrack& cell_track = candidate_cell_tracks_[cell_index];
        if (cell_track.last_snapshot_id + 1 == snapshot.snapshot_id) {
            ++cell_track.count;
        } else {
            cell_track.count = 1;
        }
        cell_track.last_snapshot_id = snapshot.snapshot_id;
        cell_track.last_observed_time = snapshot.stamp;

        if (cell_track.count < parameters_.required_cell_confirmations) {
            ++diagnostics.cells_waiting_confirmation;
            continue;
        }

        ConfirmedCell confirmed;
        confirmed.index = cell_index;
        confirmed.h_recent = cell.h_low;
        confirmed.h_history = cell.h_high;
        confirmed.lower_time = lower_time;
        confirmed.upper_time = upper_time;
        confirmed.z_new = cell.h_low;
        confirmed.z_old = cell.h_high;
        confirmed.lower_source_count = lower_times.size();
        confirmed.upper_source_count = upper_times.size();
        confirmed.lower_vehicle_points = lower_vehicle_points;
        confirmed.lower_vehicle_keyframes = lower_vehicle_keyframes.size();
        confirmed.removed_count = 0;
        confirmed.old_count = cell.sources.size();
        confirmed.removed_ratio = 0.0;
        confirmed.current_support_cells.insert(cell_index);
        confirmed_cells.push_back(std::move(confirmed));
    }

    // The restore notebook searches one B-cell ring when the matching A cell
    // has no usable current surface. Recover the same case with recent vehicle
    // observations, while retaining the normal temporal confirmation track.
    for (const auto& item : grid) {
        const GridIndex& cell_index = item.first;
        if (direct_candidate_cells.count(cell_index) > 0U) continue;

        std::vector<const CellSource*> prior_sources;
        for (const CellSource& source : item.second.sources) {
            if (source.snapshot_point.cloud_type != CloudType::Full) continue;
            if (source.source_type != TerrainKeyframeSource::PriorMap) continue;
            prior_sources.push_back(&source);
        }
        if (prior_sources.empty()) continue;

        const std::optional<CurrentSurfaceSupport> support =
            lookupCurrentSurface(cell_index);
        if (!support.has_value()) continue;

        const double remove_clearance = std::max(
            parameters_.write_band_m,
            parameters_.remove_clearance_m);
        std::vector<double> high_prior_times;
        double high_prior_h = -std::numeric_limits<double>::infinity();
        for (const CellSource* source : prior_sources) {
            if (source->h <= support->surface_h + remove_clearance) continue;
            high_prior_times.push_back(source->time);
            high_prior_h = std::max(high_prior_h, source->h);
        }
        if (high_prior_times.empty()) continue;

        const double lower_time = median(support->times);
        const double upper_time = median(high_prior_times);
        if (!hasPseudocodeExcavationLayerOrder(lower_time, upper_time, parameters_)) {
            continue;
        }

        ++diagnostics.raw_candidate_cells;
        ++diagnostics.support_refine_candidate_cells;
        if (support->radius > 0) ++diagnostics.support_refine_neighbor_cells;

        CandidateCellTrack& cell_track = candidate_cell_tracks_[cell_index];
        if (cell_track.last_snapshot_id + 1 == snapshot.snapshot_id) {
            ++cell_track.count;
        } else {
            cell_track.count = 1;
        }
        cell_track.last_snapshot_id = snapshot.snapshot_id;
        cell_track.last_observed_time = snapshot.stamp;
        if (cell_track.count < parameters_.required_cell_confirmations) {
            ++diagnostics.cells_waiting_confirmation;
            continue;
        }

        ConfirmedCell confirmed;
        confirmed.index = cell_index;
        confirmed.h_recent = support->surface_h;
        confirmed.h_history = high_prior_h;
        confirmed.lower_time = lower_time;
        confirmed.upper_time = upper_time;
        confirmed.z_new = support->surface_h;
        confirmed.z_old = high_prior_h;
        confirmed.lower_source_count = support->points;
        confirmed.upper_source_count = high_prior_times.size();
        confirmed.lower_vehicle_points = support->points;
        confirmed.lower_vehicle_keyframes = support->keyframes.size();
        confirmed.removed_count = 0U;
        confirmed.old_count = prior_sources.size();
        confirmed.removed_ratio = 0.0;
        confirmed.current_support_cells = support->source_cells;
        confirmed_cells.push_back(std::move(confirmed));
        ++diagnostics.support_refine_confirmed_cells;
    }
    diagnostics.confirmed_cells = confirmed_cells.size();

    std::vector<GridIndex> expired_cell_tracks;
    for (const auto& item : candidate_cell_tracks_) {
        if (snapshot.stamp - item.second.last_observed_time > parameters_.candidate_timeout_s) {
            expired_cell_tracks.push_back(item.first);
        }
    }
    for (const GridIndex& index : expired_cell_tracks) {
        candidate_cell_tracks_.erase(index);
    }

    std::map<GridIndex, ConfirmedCell> confirmed_cell_map;
    for (const ConfirmedCell& cell : confirmed_cells) {
        confirmed_cell_map[cell.index] = cell;
    }

    std::set<GridIndex> visited;
    std::vector<std::vector<ConfirmedCell>> regions;
    for (const ConfirmedCell& candidate_cell : confirmed_cells) {
        if (visited.count(candidate_cell.index) > 0) continue;

        std::vector<ConfirmedCell> region;
        std::queue<GridIndex> queue;
        queue.push(candidate_cell.index);
        visited.insert(candidate_cell.index);

        while (!queue.empty()) {
            const GridIndex current_index = queue.front();
            queue.pop();
            region.push_back(confirmed_cell_map[current_index]);

            for (const GridIndex& neighbor : fourNeighbors(current_index)) {
                if (confirmed_cell_map.count(neighbor) == 0) continue;
                if (visited.count(neighbor) > 0) continue;
                visited.insert(neighbor);
                queue.push(neighbor);
            }
        }

        const double area = static_cast<double>(region.size())
            * parameters_.grid_resolution_m
            * parameters_.grid_resolution_m;
        ++diagnostics.regions_total;
        if (region.size() < parameters_.min_region_cells) continue;
        if (area < parameters_.min_region_area_m2) continue;
        regions.push_back(std::move(region));
    }

    const auto prepareFloatingRemoveCandidate =
        [this, &grid, &diagnostics](ConfirmedCell& cell) {
        const auto grid_it = grid.find(cell.index);
        if (grid_it == grid.end()) return false;

        std::vector<const CellSource*> old_sources;
        std::set<OldPointKey> old_keys;
        std::size_t prior_points_in_cell = 0;
        std::size_t prior_low_support_points = 0;
        std::size_t old_reference_points = 0;
        for (const CellSource& source : grid_it->second.sources) {
            if (source.source_type == TerrainKeyframeSource::PriorMap) {
                ++prior_points_in_cell;
                if (!isOldHighSourceForCell(source, cell, parameters_)) {
                    ++prior_low_support_points;
                }
            }
            const bool old_high = isOldHighSourceForCell(source, cell, parameters_);
            if (parameters_.remove_output_prior_map_only) {
                if (source.source_type == TerrainKeyframeSource::PriorMap) {
                    ++old_reference_points;
                }
                if (source.source_type != TerrainKeyframeSource::PriorMap) continue;
            } else if (old_high) {
                // Pseudocode mode treats every high-layer source as an old
                // reference and never counts the current lower layer here.
                ++old_reference_points;
            }
            if (!old_high) continue;
            const OldPointKey key = oldPointKeyForSource(source);
            if (!old_keys.insert(key).second) continue;
            old_sources.push_back(&source);
        }

        cell.removed_count = old_sources.size();
        cell.old_count = old_reference_points;
        cell.removed_ratio = cell.old_count == 0
            ? 0.0
            : static_cast<double>(cell.removed_count) / static_cast<double>(cell.old_count);
        cell.visible_old_sources = std::move(old_sources);
        const double prior_low_support_ratio = prior_points_in_cell == 0U
            ? 0.0
            : static_cast<double>(prior_low_support_points)
                / static_cast<double>(prior_points_in_cell);
        if (prior_low_support_points
                > parameters_.max_prior_low_support_points_per_remove_cell
            && prior_low_support_ratio
                > parameters_.max_prior_low_support_ratio_per_remove_cell) {
            ++diagnostics.prior_low_support_protected_cells;
            diagnostics.prior_low_support_protected_remove_points +=
                cell.visible_old_sources.size();
            return false;
        }
        return !cell.visible_old_sources.empty();
    };

    const auto followsStableCurrentSlope =
        [this, &current_surface_by_cell, &diagnostics](const ConfirmedCell& cell) {
            if (!parameters_.stable_slope_remove_protection_enabled
                || cell.visible_old_sources.empty()
                || parameters_.stable_slope_remove_radius_cells <= 0) {
                return false;
            }

            std::vector<SurfaceSample> samples;
            const int radius = parameters_.stable_slope_remove_radius_cells;
            for (int du = -radius; du <= radius; ++du) {
                for (int dv = -radius; dv <= radius; ++dv) {
                    const auto support = current_surface_by_cell.find(
                        {cell.index.u + du, cell.index.v + dv});
                    if (support == current_surface_by_cell.end()) continue;
                    samples.insert(
                        samples.end(),
                        support->second.plane_samples.begin(),
                        support->second.plane_samples.end());
                }
            }
            if (samples.size() < parameters_.stable_slope_remove_min_cells) {
                return false;
            }

            const LocalHeightPlane plane = fitLocalHeightPlane(samples);
            if (!plane.valid
                || plane.rmse > parameters_.stable_slope_remove_max_plane_rmse_m) {
                return false;
            }

            std::size_t protected_sources = 0U;
            for (const CellSource* source : cell.visible_old_sources) {
                const HeightProjection projection =
                    convertByHeightAxis(source->snapshot_point.point);
                const double residual = std::abs(
                    projection.h - plane.predict(projection.a, projection.b));
                if (residual <= parameters_.stable_slope_remove_max_residual_m) {
                    ++protected_sources;
                }
            }
            const std::size_t required_sources = std::max<std::size_t>(
                1U,
                static_cast<std::size_t>(std::ceil(
                    parameters_.stable_slope_remove_min_protected_ratio
                    * static_cast<double>(cell.visible_old_sources.size()))));
            if (protected_sources < required_sources) return false;

            ++diagnostics.stable_slope_protected_cells;
            diagnostics.stable_slope_protected_remove_points += protected_sources;
            return true;
        };

    const auto hasObservedLocalSurfaceOverlap =
        [this, &current_observation_samples_by_cell, &diagnostics](
            const ConfirmedCell& cell) {
            if (!parameters_.local_surface_overlap_remove_protection_enabled
                || !parameters_.remove_output_prior_map_only
                || cell.visible_old_sources.empty()
                || parameters_.local_surface_overlap_radius_cells < 0) {
                return false;
            }

            std::vector<SurfaceSample> samples;
            const int radius = parameters_.local_surface_overlap_radius_cells;
            for (int du = -radius; du <= radius; ++du) {
                for (int dv = -radius; dv <= radius; ++dv) {
                    const auto samples_it = current_observation_samples_by_cell.find(
                        {cell.index.u + du, cell.index.v + dv});
                    if (samples_it == current_observation_samples_by_cell.end()) {
                        continue;
                    }
                    samples.insert(
                        samples.end(),
                        samples_it->second.samples.begin(),
                        samples_it->second.samples.end());
                }
            }
            if (samples.size() < parameters_.local_surface_overlap_min_samples) {
                return false;
            }

            const double max_distance =
                parameters_.local_surface_overlap_max_distance_m;
            const double max_distance2 = max_distance * max_distance;
            std::size_t protected_sources = 0U;
            for (const CellSource* source : cell.visible_old_sources) {
                const HeightProjection projection =
                    convertByHeightAxis(source->snapshot_point.point);
                std::set<int> supporting_keyframes;
                for (const SurfaceSample& sample : samples) {
                    const double da = projection.a - sample.a;
                    const double db = projection.b - sample.b;
                    const double dh = projection.h - sample.h;
                    if (std::abs(da) > max_distance
                        || std::abs(db) > max_distance
                        || std::abs(dh) > max_distance) {
                        continue;
                    }
                    if (da * da + db * db + dh * dh <= max_distance2) {
                        supporting_keyframes.insert(sample.keyframe_id);
                    }
                }
                if (supporting_keyframes.size()
                    >= parameters_.local_surface_overlap_min_keyframes) {
                    ++protected_sources;
                }
            }

            const std::size_t required_sources = std::max<std::size_t>(
                1U,
                static_cast<std::size_t>(std::ceil(
                    parameters_.local_surface_overlap_min_protected_ratio
                    * static_cast<double>(cell.visible_old_sources.size()))));
            if (protected_sources < required_sources) return false;

            ++diagnostics.local_surface_overlap_protected_cells;
            diagnostics.local_surface_overlap_protected_remove_points +=
                protected_sources;
            return true;
        };

    const auto isStrictRemoveCandidate = [this](const ConfirmedCell& cell) {
        return cell.removed_count >= parameters_.min_removed_points_per_cell
            && cell.removed_ratio >= parameters_.min_removed_ratio_per_cell;
    };

    std::map<GridIndex, ConfirmedCell> accepted_cells;
    for (std::vector<ConfirmedCell>& region : regions) {
        std::size_t old_point_count = 0;
        std::vector<ConfirmedCell> output_region_cells;
        for (ConfirmedCell& cell : region) {
            if (!prepareFloatingRemoveCandidate(cell)
                || !isStrictRemoveCandidate(cell)
                || followsStableCurrentSlope(cell)
                || hasObservedLocalSurfaceOverlap(cell)) {
                ++diagnostics.cells_insufficient_removed;
                continue;
            }
            old_point_count += cell.removed_count;
            output_region_cells.push_back(cell);
        }

        const std::size_t min_region_old_points =
            std::max(parameters_.min_layer_points, output_region_cells.size() * 2U);
        if (output_region_cells.size() < parameters_.min_region_cells) {
            diagnostics.cells_insufficient_removed += region.size();
            continue;
        }
        if (old_point_count < min_region_old_points) {
            diagnostics.cells_insufficient_removed += region.size();
            continue;
        }

        ++diagnostics.regions_accepted;
        for (ConfirmedCell& cell : output_region_cells) {
            accepted_cells[cell.index] = cell;
        }
    }
    diagnostics.accepted_cells = accepted_cells.size();

    // Restore-notebook boundary refinement: keep the strict connected region
    // as the seed, then recover sparse high prior points in its immediate
    // neighborhood. These cells still require confirmed temporal lower-layer
    // observations; only the per-cell count/ratio gate is relaxed.
    std::map<GridIndex, ConfirmedCell> boundary_refine_candidates;
    std::map<GridIndex, ConfirmedCell> boundary_refine_cells;
    if (parameters_.boundary_refine_cells > 0 && !accepted_cells.empty()) {
        std::set<GridIndex> accepted_indices;
        for (const auto& item : accepted_cells) accepted_indices.insert(item.first);
        const std::set<GridIndex> boundary_search = dilateCells(
            accepted_indices,
            parameters_.boundary_refine_cells);
        for (const ConfirmedCell& confirmed_cell : confirmed_cells) {
            if (accepted_cells.count(confirmed_cell.index) > 0U) continue;
            if (boundary_search.count(confirmed_cell.index) == 0U) continue;
            ConfirmedCell candidate = confirmed_cell;
            if (!prepareFloatingRemoveCandidate(candidate)) continue;
            if (followsStableCurrentSlope(candidate)) continue;
            if (hasObservedLocalSurfaceOverlap(candidate)) continue;
            boundary_refine_candidates[candidate.index] = candidate;
            boundary_refine_cells[candidate.index] = std::move(candidate);
        }
    }
    diagnostics.boundary_refine_candidate_cells = boundary_refine_candidates.size();
    diagnostics.boundary_refine_cells = boundary_refine_cells.size();

    std::map<GridIndex, ConfirmedCell> output_change_cells = accepted_cells;
    output_change_cells.insert(boundary_refine_cells.begin(), boundary_refine_cells.end());

    std::map<GridIndex, ConfirmedCell> residual_cleanup_candidates;
    if (parameters_.residual_cleanup_enabled && !output_change_cells.empty()) {
        for (const ConfirmedCell& confirmed_cell : confirmed_cells) {
            if (output_change_cells.count(confirmed_cell.index) > 0U) continue;
            ConfirmedCell candidate = confirmed_cell;
            if (!prepareFloatingRemoveCandidate(candidate)
                || !isStrictRemoveCandidate(candidate)
                || followsStableCurrentSlope(candidate)
                || hasObservedLocalSurfaceOverlap(candidate)) {
                continue;
            }
            residual_cleanup_candidates[candidate.index] = std::move(candidate);
        }
    }
    diagnostics.residual_cleanup_candidate_cells = residual_cleanup_candidates.size();

    std::set<GridIndex> near_accepted_cells;
    if (!residual_cleanup_candidates.empty()) {
        const int radius = parameters_.residual_cleanup_near_change_cells;
        for (const auto& item : output_change_cells) {
            for (int du = -radius; du <= radius; ++du) {
                for (int dv = -radius; dv <= radius; ++dv) {
                    near_accepted_cells.insert({item.first.u + du, item.first.v + dv});
                }
            }
        }
    }

    std::map<GridIndex, ConfirmedCell> residual_cleanup_cells;
    std::set<GridIndex> visited_residual_cells;
    for (const auto& item : residual_cleanup_candidates) {
        if (!visited_residual_cells.insert(item.first).second) continue;

        std::vector<GridIndex> component;
        std::queue<GridIndex> queue;
        queue.push(item.first);
        while (!queue.empty()) {
            const GridIndex current = queue.front();
            queue.pop();
            component.push_back(current);
            for (const GridIndex& neighbor : fourNeighbors(current)) {
                if (residual_cleanup_candidates.count(neighbor) == 0U) continue;
                if (!visited_residual_cells.insert(neighbor).second) continue;
                queue.push(neighbor);
            }
        }

        ++diagnostics.residual_cleanup_regions;
        if (component.size() < parameters_.residual_cleanup_min_region_cells) continue;
        const bool near_accepted = std::any_of(
            component.begin(),
            component.end(),
            [&near_accepted_cells](const GridIndex& index) {
                return near_accepted_cells.count(index) > 0U;
            });
        if (!near_accepted) continue;

        ++diagnostics.residual_cleanup_accepted_regions;
        for (const GridIndex& index : component) {
            residual_cleanup_cells[index] = residual_cleanup_candidates.at(index);
        }
    }
    diagnostics.residual_cleanup_cells = residual_cleanup_cells.size();

    std::map<GridIndex, ConfirmedCell> remove_output_cells = output_change_cells;
    remove_output_cells.insert(residual_cleanup_cells.begin(), residual_cleanup_cells.end());

    std::set<OldPointKey> emitted_remove_point_keys;
    for (const auto& item : remove_output_cells) {
        const ConfirmedCell& accepted_cell = item.second;
        const bool is_residual_cleanup = residual_cleanup_cells.count(item.first) > 0U;
        const bool is_boundary_refine = boundary_refine_cells.count(item.first) > 0U;

        for (const CellSource* source_ptr : accepted_cell.visible_old_sources) {
            const CellSource& source = *source_ptr;
            if (source.snapshot_point.state == OldPointState::StaleOld) continue;
            if (!isOldHighSourceForCell(source, accepted_cell, parameters_)) continue;

            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full) continue;

            OldPointKey point_key{point.keyframe_id, point.cloud_type, point.point_index};
            if (emitted_remove_point_keys.count(point_key) > 0) continue;
            emitted_remove_point_keys.insert(point_key);

            const double suggested_weight = std::min(
                point.weight - parameters_.weight_drop_per_confirmation,
                1.0 - parameters_.weight_drop_per_confirmation
                    * static_cast<double>(point.confirmations + 1));

            RemoveEvidenceUpdate update;
            update.keyframe_id = point.keyframe_id;
            update.point_index = point.point_index;
            update.cloud_type = CloudType::Full;
            update.source_type = point.source_type;
            update.point = point.point;
            update.point_time = point.time;
            update.region_id = accepted_cell.region_id;
            update.change_type = "CHANGE_EXCAVATION";
            update.confirmation_delta = 1;
            update.suggested_weight = clampDouble(
                suggested_weight, parameters_.min_feature_weight, 1.0);
            update.snapshot_id = snapshot.snapshot_id;
            update.observation_time = snapshot.stamp;
            if (parameters_.debug_roi_callback) {
                TerrainChangeRoiDebugRecord record;
                record.snapshot_id = snapshot.snapshot_id;
                record.observation_time = snapshot.stamp;
                record.cell = accepted_cell.index;
                record.h_recent = accepted_cell.h_recent;
                record.h_history = accepted_cell.h_history;
                record.lower_time = accepted_cell.lower_time;
                record.upper_time = accepted_cell.upper_time;
                record.lower_source_count = accepted_cell.lower_source_count;
                record.upper_source_count = accepted_cell.upper_source_count;
                record.lower_vehicle_points = accepted_cell.lower_vehicle_points;
                record.lower_vehicle_keyframes = accepted_cell.lower_vehicle_keyframes;
                record.removed_count = accepted_cell.removed_count;
                record.old_count = accepted_cell.old_count;
                record.residual_cleanup = is_residual_cleanup;
                record.source_type = point.source_type;
                record.keyframe_id = point.keyframe_id;
                record.point_index = point.point_index;
                record.point = point.point;
                record.point_weight = point.weight;
                record.point_confirmations = point.confirmations;
                record.suggested_weight = update.suggested_weight;
                parameters_.debug_roi_callback(record);
            }
            evidence_array.remove_updates.push_back(std::move(update));
            if (is_residual_cleanup) {
                ++diagnostics.residual_cleanup_remove_updates;
            }
            if (is_boundary_refine) {
                ++diagnostics.boundary_refine_remove_updates;
            }
        }
    }

    // Add output is intentionally downstream of exported remove cells. Detection
    // remains on the coarser full_cloud, but replacement points are selected
    // from the denser observed-add cache. Only cells near an exported remove are
    // indexed, which keeps the high-density cache out of the detection grid.
    std::set<GridIndex> add_observation_domain;
    if (!remove_output_cells.empty()) {
        std::set<GridIndex> remove_indices;
        for (const auto& item : remove_output_cells) {
            remove_indices.insert(item.first);
        }
        const int observation_radius = std::max(
            parameters_.add_neighbor_radius_cells,
            parameters_.remove_support_neighbor_cells);
        add_observation_domain = dilateCells(remove_indices, observation_radius);
    }

    std::unordered_map<GridIndex, Cell, GridIndexHash> add_observation_grid;
    add_observation_grid.reserve(add_observation_domain.size());
    for (const int keyframe_id : snapshot.active_vehicle_keyframe_ids) {
        if (keyframe_id <= 0
            || keyframe_id >= static_cast<int>(terrain_change_keyframes_.size())) {
            continue;
        }
        const TerrainKeyframe& keyframe = terrain_change_keyframes_[keyframe_id];
        const std::vector<PointXYZ>& observations =
            keyframe.add_observation_cloud.empty()
                ? keyframe.full_cloud
                : keyframe.add_observation_cloud;
        diagnostics.add_observation_points_scanned += observations.size();
        for (const GridIndex& cell_index : add_observation_domain) {
            const auto indexed =
                keyframe.add_observation_indices_by_cell.find(cell_index);
            if (indexed == keyframe.add_observation_indices_by_cell.end()) continue;
            for (const std::size_t point_id : indexed->second) {
                if (point_id >= observations.size()) continue;
                const PointXYZ point_map = alignWorldPoint(
                    keyframe.cloud_in_map_frame
                        ? observations[point_id]
                        : keyframe.pose.transformPoint(observations[point_id]));
                if (!isFinite(point_map)) continue;
                ++diagnostics.add_observation_points_in_domain;

                SnapshotPoint snapshot_point;
                snapshot_point.keyframe_id = keyframe_id;
                snapshot_point.point_index = point_id;
                snapshot_point.cloud_type = CloudType::Full;
                snapshot_point.source_type = TerrainKeyframeSource::VehicleLidar;
                snapshot_point.point = point_map;
                snapshot_point.time = keyframe.time;

                const HeightProjection projection = convertByHeightAxis(point_map);
                CellSource source;
                source.snapshot_point = snapshot_point;
                source.h = projection.h;
                source.time = keyframe.time;
                source.keyframe_id = keyframe_id;
                source.source_type = TerrainKeyframeSource::VehicleLidar;

                Cell& cell = add_observation_grid[cell_index];
                cell.sources.push_back(std::move(source));
                cell.h_low = std::min(cell.h_low, projection.h);
                cell.h_high = std::max(cell.h_high, projection.h);
            }
        }
    }
    diagnostics.add_observation_cells = add_observation_grid.size();

    // Topology and hole/remove decisions remain strictly on the 0.20 m
    // detection cloud. The dense cache is only a source of real coordinates
    // after those add cells have been selected.
    const AddGridStats detection_add_stats = buildAddGridStats(grid, parameters_);
    const AddGridStats dense_add_stats = buildAddGridStats(
        add_observation_grid,
        parameters_);
    const auto& add_cell_stats = detection_add_stats.recent;
    const auto& add_support_cell_stats = detection_add_stats.all;
    const auto& dense_add_cell_stats = dense_add_stats.recent;
    diagnostics.add_recent_observation_cells = add_cell_stats.size();

    const auto has_any_add_observation = [&add_cell_stats](const GridIndex& index) {
        const auto stats_it = add_cell_stats.find(index);
        return stats_it != add_cell_stats.end()
            && stats_it->second.current_surface_ready
            && !stats_it->second.vehicle_sources.empty();
    };

    const auto has_add_support = [this, &add_cell_stats, &add_support_cell_stats](
                                     const GridIndex& index) {
        if (add_cell_stats.count(index) == 0U) return false;
        const auto stats_it = add_support_cell_stats.find(index);
        if (stats_it == add_support_cell_stats.end()) return false;
        const AddCellStats& stats = stats_it->second;
        return stats.current_surface_ready
            && stats.vehicle_sources.size() >= parameters_.min_add_cell_points
            && stats.vehicle_keyframes.size() >= parameters_.min_add_keyframes;
    };
    const bool sparse_remove_add_enabled =
        parameters_.min_add_cell_points <= parameters_.min_current_support_points
        && parameters_.min_add_keyframes
            <= parameters_.min_current_support_keyframes;

    std::set<GridIndex> candidate_add_cells;
    for (const auto& item : remove_output_cells) {
        const GridIndex& cell_index = item.first;
        if (item.second.visible_old_sources.empty()) continue;
        // The restore notebook exports every observed B cell in the accepted
        // remove region. A sparse but real same-cell observation must not be
        // discarded merely because it cannot independently re-prove remove.
        if (has_add_support(cell_index)
            || (sparse_remove_add_enabled
                && has_any_add_observation(cell_index))) {
            candidate_add_cells.insert(cell_index);
        }
    }
    diagnostics.add_candidate_cells = candidate_add_cells.size();

    std::set<GridIndex> output_add_cells;
    std::set<GridIndex> visited_add_cells;
    for (const GridIndex& seed : candidate_add_cells) {
        if (visited_add_cells.count(seed) > 0) continue;

        std::vector<GridIndex> region;
        std::queue<GridIndex> queue;
        queue.push(seed);
        visited_add_cells.insert(seed);

        while (!queue.empty()) {
            const GridIndex current_index = queue.front();
            queue.pop();
            region.push_back(current_index);

            for (const GridIndex& neighbor : fourNeighbors(current_index)) {
                if (candidate_add_cells.count(neighbor) == 0) continue;
                if (visited_add_cells.count(neighbor) > 0) continue;
                visited_add_cells.insert(neighbor);
                queue.push(neighbor);
            }
        }

        if (region.size() < parameters_.min_add_region_cells) {
            diagnostics.add_rejected_small_region_cells += region.size();
            continue;
        }
        output_add_cells.insert(region.begin(), region.end());
    }

    // A cleanup remove replaces real prior points, so retain its same-cell B
    // observation even when the cleanup component is smaller than the normal
    // add-region gate. This closes the update hole without synthesizing data.
    for (const auto& item : boundary_refine_cells) {
        if (candidate_add_cells.count(item.first) == 0U) continue;
        output_add_cells.insert(item.first);
        ++diagnostics.boundary_refine_add_cells;
    }
    for (const auto& item : residual_cleanup_cells) {
        if (candidate_add_cells.count(item.first) == 0U) continue;
        output_add_cells.insert(item.first);
        ++diagnostics.residual_cleanup_add_cells;
    }

    // Keep sparse same-cell observations for every exported remove cell. The
    // remove decision already passed the stronger temporal and region gates;
    // this bypass only closes its replacement surface and cannot create a new
    // change region.
    for (const GridIndex& cell_index : candidate_add_cells) {
        if (output_add_cells.insert(cell_index).second) {
            ++diagnostics.add_sparse_remove_cells;
        }
    }

    // For a remove cell supported by the notebook-style neighboring B lookup,
    // export the actual observations that supplied that support. These remain
    // in their measured XY/Z positions and are tagged as bounded-neighborhood
    // replacements rather than being copied into the removed cell.
    std::set<GridIndex> neighbor_support_add_cells;
    for (const auto& item : remove_output_cells) {
        for (const GridIndex& support_cell : item.second.current_support_cells) {
            if (support_cell == item.first) continue;
            if (!has_add_support(support_cell)) continue;
            neighbor_support_add_cells.insert(support_cell);
        }
    }
    diagnostics.add_neighbor_support_cells = neighbor_support_add_cells.size();
    output_add_cells.insert(
        neighbor_support_add_cells.begin(),
        neighbor_support_add_cells.end());

    const auto has_prior_map_source = [&grid](const GridIndex& index) {
        const auto grid_it = grid.find(index);
        if (grid_it == grid.end()) return false;
        return std::any_of(
            grid_it->second.sources.begin(),
            grid_it->second.sources.end(),
            [](const CellSource& source) {
                return source.snapshot_point.cloud_type == CloudType::Full
                    && source.source_type == TerrainKeyframeSource::PriorMap;
            });
    };

    // The restore notebook includes one ring of B-only cells around the
    // detected change. Keep that coverage, but only as a bounded-neighborhood
    // replacement for an actual exported remove cell.
    std::set<GridIndex> b_only_neighbor_add_cells;
    if (parameters_.add_b_only_neighbor_cells
        && parameters_.add_neighbor_radius_cells > 0
        && !remove_output_cells.empty()) {
        std::set<GridIndex> remove_indices;
        for (const auto& item : remove_output_cells) remove_indices.insert(item.first);
        const std::set<GridIndex> neighbor_search = dilateCells(
            remove_indices,
            parameters_.add_neighbor_radius_cells);
        for (const GridIndex& cell_index : neighbor_search) {
            if (remove_indices.count(cell_index) > 0U) continue;
            if (has_prior_map_source(cell_index)) continue;
            if (!has_add_support(cell_index)) continue;
            b_only_neighbor_add_cells.insert(cell_index);
        }
    }
    diagnostics.add_b_only_neighbor_cells = b_only_neighbor_add_cells.size();
    output_add_cells.insert(
        b_only_neighbor_add_cells.begin(),
        b_only_neighbor_add_cells.end());

    std::set<GridIndex> enclosed_hole_cells;
    std::set<GridIndex> weak_hole_cells;
    if (parameters_.add_observed_hole_fill_enabled
        && !remove_output_cells.empty()
        && !output_add_cells.empty()) {
        std::set<GridIndex> accepted_change_indices;
        for (const auto& item : remove_output_cells) {
            accepted_change_indices.insert(item.first);
        }
        const std::set<GridIndex> near_change_cells = dilateCells(
            accepted_change_indices,
            parameters_.add_neighbor_radius_cells);

        const std::size_t max_new_cells = static_cast<std::size_t>(std::ceil(
            static_cast<double>(output_add_cells.size())
            * parameters_.add_hole_max_new_cells_ratio));

        if (parameters_.add_enclosed_hole_fill_enabled && max_new_cells > 0U) {
            std::set<GridIndex> prior_occupancy;
            for (const auto& item : grid) {
                const bool has_prior = std::any_of(
                    item.second.sources.begin(),
                    item.second.sources.end(),
                    [](const CellSource& source) {
                        return source.snapshot_point.cloud_type == CloudType::Full
                            && source.source_type == TerrainKeyframeSource::PriorMap;
                    });
                if (has_prior) prior_occupancy.insert(item.first);
            }
            const std::set<GridIndex> closed_prior = closeCells(
                prior_occupancy,
                parameters_.add_hole_closing_radius_cells);
            const std::set<GridIndex> filled_prior = fillEnclosedHoles(closed_prior);
            std::set<GridIndex> candidates;
            std::set_difference(
                filled_prior.begin(),
                filled_prior.end(),
                prior_occupancy.begin(),
                prior_occupancy.end(),
                std::inserter(candidates, candidates.end()));
            for (auto it = candidates.begin(); it != candidates.end();) {
                if (near_change_cells.count(*it) == 0U
                    || output_add_cells.count(*it) > 0U
                    || !has_add_support(*it)) {
                    it = candidates.erase(it);
                } else {
                    ++it;
                }
            }
            diagnostics.add_enclosed_hole_candidate_cells = candidates.size();
            enclosed_hole_cells = limitHoleComponents(
                candidates,
                parameters_.add_hole_max_component_cells,
                max_new_cells);
            diagnostics.add_enclosed_hole_cells = enclosed_hole_cells.size();
        }

        if (parameters_.add_weak_hole_fill_enabled
            && max_new_cells > enclosed_hole_cells.size()) {
            std::set<GridIndex> candidates;
            for (const auto& item : add_cell_stats) {
                const GridIndex& cell_index = item.first;
                if (near_change_cells.count(cell_index) == 0U) continue;
                if (output_add_cells.count(cell_index) > 0U) continue;
                if (enclosed_hole_cells.count(cell_index) > 0U) continue;
                if (!has_add_support(cell_index)) continue;

                const auto grid_it = grid.find(cell_index);
                if (grid_it == grid.end()) continue;
                std::size_t prior_points = 0U;
                for (const CellSource& source : grid_it->second.sources) {
                    if (source.snapshot_point.cloud_type == CloudType::Full
                        && source.source_type == TerrainKeyframeSource::PriorMap) {
                        ++prior_points;
                    }
                }
                if (prior_points == 0U) continue;
                const auto support_stats_it = add_support_cell_stats.find(cell_index);
                if (support_stats_it == add_support_cell_stats.end()) continue;
                const std::size_t current_points =
                    support_stats_it->second.vehicle_sources.size();
                const bool sparse_prior =
                    prior_points <= parameters_.add_weak_hole_max_prior_points;
                const bool low_prior_ratio =
                    static_cast<double>(prior_points)
                        / static_cast<double>(std::max<std::size_t>(1U, current_points))
                    <= parameters_.add_weak_hole_max_prior_to_current_ratio;
                if (!sparse_prior && !low_prior_ratio) continue;

                ++diagnostics.add_weak_hole_candidate_cells;
                HeightSupportBand support_band;
                if (!directionalPriorSupportBand(
                        cell_index,
                        grid,
                        parameters_.add_hole_support_radius_cells,
                        parameters_.add_hole_min_prior_support_points,
                        parameters_.add_hole_min_directional_support_cells,
                        support_band)) {
                    continue;
                }
                const double current_height = percentile(
                    item.second.vehicle_heights,
                    50.0);
                if (current_height
                        < support_band.p10 - parameters_.add_hole_height_tolerance_m
                    || current_height
                        > support_band.p90 + parameters_.add_hole_height_tolerance_m) {
                    ++diagnostics.add_weak_hole_height_rejected_cells;
                    continue;
                }
                candidates.insert(cell_index);
            }
            weak_hole_cells = limitHoleComponents(
                candidates,
                parameters_.add_hole_max_component_cells,
                max_new_cells - enclosed_hole_cells.size());
            diagnostics.add_weak_hole_cells = weak_hole_cells.size();
        }
    }

    const std::set<GridIndex> observed_hole_fill_cells = [&]() {
        std::set<GridIndex> result = neighbor_support_add_cells;
        result.insert(b_only_neighbor_add_cells.begin(), b_only_neighbor_add_cells.end());
        result.insert(enclosed_hole_cells.begin(), enclosed_hole_cells.end());
        result.insert(weak_hole_cells.begin(), weak_hole_cells.end());
        return result;
    }();
    output_add_cells.insert(
        observed_hole_fill_cells.begin(),
        observed_hole_fill_cells.end());

    // The restore notebook replaces sparse A points in accepted weak holes.
    // Enclosed A holes have no same-cell prior points and use nearby exported
    // remove support instead.
    for (const GridIndex& weak_hole_cell : weak_hole_cells) {
        const auto grid_it = grid.find(weak_hole_cell);
        if (grid_it == grid.end()) continue;
        for (const CellSource& source : grid_it->second.sources) {
            const SnapshotPoint& point = source.snapshot_point;
            if (point.cloud_type != CloudType::Full) continue;
            if (point.source_type != TerrainKeyframeSource::PriorMap) continue;
            if (point.state == OldPointState::StaleOld) continue;

            const OldPointKey point_key{
                point.keyframe_id,
                point.cloud_type,
                point.point_index,
            };
            if (!emitted_remove_point_keys.insert(point_key).second) continue;

            RemoveEvidenceUpdate update;
            update.keyframe_id = point.keyframe_id;
            update.point_index = point.point_index;
            update.cloud_type = CloudType::Full;
            update.source_type = point.source_type;
            update.point = point.point;
            update.point_time = point.time;
            update.region_id = -1;
            update.change_type = "CHANGE_EXCAVATION";
            update.confirmation_delta = 1;
            update.suggested_weight = clampDouble(
                std::min(
                    point.weight - parameters_.weight_drop_per_confirmation,
                    1.0 - parameters_.weight_drop_per_confirmation
                        * static_cast<double>(point.confirmations + 1)),
                parameters_.min_feature_weight,
                1.0);
            update.snapshot_id = snapshot.snapshot_id;
            update.observation_time = snapshot.stamp;
            evidence_array.remove_updates.push_back(std::move(update));
            ++diagnostics.add_hole_remove_updates;
        }
    }
    diagnostics.add_output_cells = output_add_cells.size();

    std::set<OldPointKey> emitted_add_point_keys;
    for (const GridIndex& add_cell : output_add_cells) {
        const auto stats_it = dense_add_cell_stats.find(add_cell);
        if (stats_it == dense_add_cell_stats.end()) continue;
        const AddCellStats& stats = stats_it->second;
        const double min_add_h = stats.current_surface_h - parameters_.add_surface_band_m;
        const double max_add_h = stats.current_surface_h + parameters_.add_surface_band_m;

        for (const CellSource* source_ptr : stats.vehicle_sources) {
            const CellSource& source = *source_ptr;
            if (source.h < min_add_h || source.h > max_add_h) continue;

            const SnapshotPoint& point = source.snapshot_point;
            OldPointKey point_key{point.keyframe_id, point.cloud_type, point.point_index};
            if (emitted_add_point_keys.count(point_key) > 0) continue;
            emitted_add_point_keys.insert(point_key);

            AddEvidenceUpdate update;
            update.keyframe_id = point.keyframe_id;
            update.point_index = point.point_index;
            update.cloud_type = CloudType::Full;
            update.source_type = point.source_type;
            update.point = point.point;
            update.point_time = point.time;
            update.region_id = -1;
            update.change_type = "CHANGE_EXCAVATION";
            const bool observed_hole_fill =
                observed_hole_fill_cells.count(add_cell) > 0U;
            update.change_role = observed_hole_fill
                ? "ROLE_NEW_SURFACE_HOLE_FILL"
                : "ROLE_NEW_SURFACE";
            update.replacement_for_remove = true;
            update.observed_hole_fill = observed_hole_fill;
            update.remove_support_radius_cells = observed_hole_fill
                ? parameters_.add_hole_remove_support_radius_cells
                : 0;
            update.confirmation_delta = 1;
            update.snapshot_id = snapshot.snapshot_id;
            update.observation_time = snapshot.stamp;
            evidence_array.add_updates.push_back(std::move(update));
            if (observed_hole_fill) {
                ++diagnostics.add_hole_add_updates;
            }
        }
    }

    diagnostics.remove_updates = evidence_array.remove_updates.size();
    diagnostics.add_updates = evidence_array.add_updates.size();
    last_diagnostics_ = diagnostics;
    return evidence_array;
}

void TerrainChangeFrontEnd::applyEvidence(const TerrainChangeEvidenceUpdateArray& evidence_array) {
    if (evidence_array.remove_updates.empty() && evidence_array.add_updates.empty()) {
        last_detection_time_ = evidence_array.observation_time;
        return;
    }

    ++terrain_change_epoch_;
    std::set<OldPointKey> remove_updated_keys;
    std::set<OldPointKey> add_updated_keys;
    const int region_id = next_region_id_++;

    applyRemoveEvidence(
        evidence_array.remove_updates,
        terrain_change_epoch_,
        region_id,
        remove_updated_keys);
    applyAddEvidence(
        evidence_array.add_updates,
        terrain_change_epoch_,
        region_id,
        add_updated_keys);
}

void TerrainChangeFrontEnd::applyRemoveEvidence(
    const std::vector<RemoveEvidenceUpdate>& remove_updates,
    int current_epoch,
    int region_id,
    std::set<OldPointKey>& updated_keys) {
    for (const RemoveEvidenceUpdate& update : remove_updates) {
        if (update.change_type != "CHANGE_EXCAVATION") continue;
        if (update.cloud_type != CloudType::Full) continue;

        OldPointKey point_key{update.keyframe_id, update.cloud_type, update.point_index};
        if (updated_keys.count(point_key) > 0) continue;

        auto track_it = old_point_maintenance_.find(point_key);
        if (track_it == old_point_maintenance_.end()) {
            OldPointMaintenance track;
            track.key = point_key;
            track.source_type = update.source_type;
            track.point = update.point;
            track.time = update.point_time;
            track.state = OldPointState::Active;
            track.valid_weight = 1.0;
            track_it = old_point_maintenance_.emplace(point_key, std::move(track)).first;
        }
        OldPointMaintenance& track = track_it->second;
        if (track.last_update_epoch == current_epoch) continue;

        const bool new_confirmation_this_epoch =
            track.last_update_epoch != current_epoch;
        if (!new_confirmation_this_epoch) continue;

        if (new_confirmation_this_epoch) {
            track.remove_confirmations +=
                static_cast<std::size_t>(std::max(1, update.confirmation_delta));
        }
        const double previous_weight = track.valid_weight;
        track.valid_weight = clampDouble(update.suggested_weight, parameters_.min_feature_weight, 1.0);
        track.last_update_epoch = current_epoch;
        track.last_remove_evidence_time = update.observation_time;

        const double stale_weight_max = std::isnan(parameters_.remove_stale_weight_max)
            ? parameters_.remove_output_weight_max
            : parameters_.remove_stale_weight_max;
        const bool threshold_crossed =
            previous_weight > stale_weight_max && track.valid_weight <= stale_weight_max;
        if (threshold_crossed) {
            track.state = OldPointState::StaleOld;
            track.remove_threshold_cross_time = update.observation_time;
            track.change_type = update.change_type;
            track.change_role = "ROLE_OLD_SURFACE";
            track.region_id = update.region_id >= 0 ? update.region_id : region_id;
        }

        updated_keys.insert(point_key);
    }
}

void TerrainChangeFrontEnd::applyAddEvidence(
    const std::vector<AddEvidenceUpdate>& add_updates,
    int current_epoch,
    int region_id,
    std::set<OldPointKey>& updated_keys) {
    for (const AddEvidenceUpdate& update : add_updates) {
        if (update.change_type != "CHANGE_EXCAVATION") continue;
        if (update.cloud_type != CloudType::Full) continue;
        if (update.source_type != TerrainKeyframeSource::VehicleLidar) continue;

        OldPointKey point_key{update.keyframe_id, update.cloud_type, update.point_index};
        if (updated_keys.count(point_key) > 0) continue;

        auto track_it = add_point_maintenance_.find(point_key);
        if (track_it == add_point_maintenance_.end()) {
            AddPointMaintenance track;
            track.key = point_key;
            track.source_type = update.source_type;
            track.point = update.point;
            track.time = update.point_time;
            track.first_add_evidence_time = update.observation_time;
            track.last_add_evidence_time = update.observation_time;
            track.change_type = update.change_type;
            track.change_role = update.change_role;
            track.replacement_for_remove = update.replacement_for_remove;
            track.observed_hole_fill = update.observed_hole_fill;
            track.remove_support_radius_cells = update.remove_support_radius_cells;
            track.region_id = update.region_id >= 0 ? update.region_id : region_id;
            track_it = add_point_maintenance_.emplace(point_key, std::move(track)).first;
        }

        AddPointMaintenance& track = track_it->second;
        if (track.last_update_epoch == current_epoch) continue;

        const std::size_t previous_confirmations = track.add_confirmations;
        track.add_confirmations +=
            static_cast<std::size_t>(std::max(1, update.confirmation_delta));
        track.last_update_epoch = current_epoch;
        track.last_add_evidence_time = update.observation_time;
        track.change_type = update.change_type;
        const bool observed_hole_fill =
            track.observed_hole_fill || update.observed_hole_fill;
        track.change_role = observed_hole_fill
            ? "ROLE_NEW_SURFACE_HOLE_FILL"
            : update.change_role;
        track.replacement_for_remove =
            track.replacement_for_remove || update.replacement_for_remove;
        track.observed_hole_fill = observed_hole_fill;
        track.remove_support_radius_cells = std::max(
            track.remove_support_radius_cells,
            update.remove_support_radius_cells);
        track.region_id = update.region_id >= 0 ? update.region_id : region_id;

        if (previous_confirmations < parameters_.min_add_confirmations
            && track.add_confirmations >= parameters_.min_add_confirmations) {
            track.add_threshold_cross_time = update.observation_time;
        }

        updated_keys.insert(point_key);
    }
}

std::optional<TerrainChangeBatch> TerrainChangeFrontEnd::exportBatchIfNeeded(double current_time, bool force) {
    if (!terrain_change_ready_) return std::nullopt;
    if (current_time <= batch_start_time_) return std::nullopt;
    if (!force && current_time - batch_start_time_ < parameters_.export_interval_s) {
        return std::nullopt;
    }

    TerrainChangeBatch batch;
    batch.batch_id = next_batch_id_++;
    batch.start_time = batch_start_time_;
    batch.end_time = current_time;

    for (auto& item : old_point_maintenance_) {
        OldPointMaintenance& track = item.second;
        if (track.state != OldPointState::StaleOld) continue;
        if (track.remove_exported) continue;
        if (track.pending_remove_batch_id >= 0) continue;
        if (track.remove_threshold_cross_time < batch_start_time_
            || track.remove_threshold_cross_time > current_time) {
            continue;
        }
        if (track.valid_weight > parameters_.remove_output_weight_max) continue;
        if (track.remove_confirmations < parameters_.min_remove_confirmations) continue;

        batch.removed_points.push_back(track.point);
        RemoveMetadata metadata;
        metadata.source_type = track.source_type;
        metadata.keyframe_id = track.key.keyframe_id;
        metadata.point_index = track.key.point_index;
        metadata.valid_weight = track.valid_weight;
        metadata.remove_confidence = 1.0 - track.valid_weight;
        metadata.confirmations = track.remove_confirmations;
        metadata.independent_keyframes = track.remove_confirmations;
        metadata.point_time = track.time;
        metadata.last_evidence_time = track.last_remove_evidence_time;
        metadata.region_id = track.region_id;
        batch.remove_metadata.push_back(metadata);
        batch.remove_keys.push_back(track.key);
        track.pending_remove_batch_id = batch.batch_id;
    }

    std::unordered_map<GridIndex, std::size_t, GridIndexHash> remove_support_counts;
    remove_support_counts.reserve(old_point_maintenance_.size());
    for (const auto& item : old_point_maintenance_) {
        const OldPointMaintenance& track = item.second;
        if (track.state != OldPointState::StaleOld) continue;
        if (track.valid_weight > parameters_.remove_output_weight_max) continue;
        if (track.remove_confirmations < parameters_.min_remove_confirmations) continue;
        if (!track.remove_exported && track.pending_remove_batch_id < 0) continue;
        ++remove_support_counts[gridIndexForPoint(track.point)];
    }

    for (auto& item : add_point_maintenance_) {
        AddPointMaintenance& track = item.second;
        if (track.add_exported) continue;
        if (track.pending_add_batch_id >= 0) continue;
        if (track.add_threshold_cross_time < 0.0
            || track.add_threshold_cross_time > current_time) {
            continue;
        }
        if (track.add_confirmations < parameters_.min_add_confirmations) continue;
        if (!track.replacement_for_remove) continue;

        const GridIndex add_cell = gridIndexForPoint(track.point);
        std::size_t supported_remove_points = 0U;
        const int support_radius = std::max(0, track.remove_support_radius_cells);
        for (int du = -support_radius; du <= support_radius; ++du) {
            for (int dv = -support_radius; dv <= support_radius; ++dv) {
                const auto support_it = remove_support_counts.find(
                    {add_cell.u + du, add_cell.v + dv});
                if (support_it != remove_support_counts.end()) {
                    supported_remove_points += support_it->second;
                }
            }
        }
        if (supported_remove_points == 0U) continue;

        batch.added_points.push_back(track.point);
        AddMetadata metadata;
        metadata.source_type = track.source_type;
        metadata.keyframe_id = track.key.keyframe_id;
        metadata.point_index = track.key.point_index;
        metadata.confirmations = track.add_confirmations;
        metadata.point_time = track.time;
        metadata.first_evidence_time = track.first_add_evidence_time;
        metadata.last_evidence_time = track.last_add_evidence_time;
        metadata.region_id = track.region_id;
        metadata.change_type = track.change_type;
        metadata.change_role = track.observed_hole_fill
            ? "ROLE_NEW_SURFACE_HOLE_FILL"
            : track.change_role;
        metadata.replacement_for_remove = true;
        metadata.supported_remove_points = supported_remove_points;
        metadata.observed_hole_fill = track.observed_hole_fill;
        metadata.remove_support_radius_cells = support_radius;
        batch.add_metadata.push_back(std::move(metadata));
        batch.add_keys.push_back(track.key);
        track.pending_add_batch_id = batch.batch_id;
    }

    pending_batches_[batch.batch_id] = batch;
    batch_start_time_ = current_time;
    return batch;
}

BackendAckResult TerrainChangeFrontEnd::acknowledgeBatch(int batch_id, bool success) {
    BackendAckResult result;
    auto batch_it = pending_batches_.find(batch_id);
    if (batch_it == pending_batches_.end()) {
        return result;
    }

    result.known_batch = true;
    if (!success) {
        for (const OldPointKey& key : batch_it->second.remove_keys) {
            auto track_it = old_point_maintenance_.find(key);
            if (track_it == old_point_maintenance_.end()) continue;
            if (track_it->second.pending_remove_batch_id == batch_id) {
                track_it->second.pending_remove_batch_id = -1;
            }
        }
        for (const OldPointKey& key : batch_it->second.add_keys) {
            auto track_it = add_point_maintenance_.find(key);
            if (track_it == add_point_maintenance_.end()) continue;
            if (track_it->second.pending_add_batch_id == batch_id) {
                track_it->second.pending_add_batch_id = -1;
            }
        }
        result.retry_required = true;
        return result;
    }

    for (const OldPointKey& key : batch_it->second.remove_keys) {
        auto track_it = old_point_maintenance_.find(key);
        if (track_it == old_point_maintenance_.end()) continue;
        if (track_it->second.pending_remove_batch_id == batch_id) {
            track_it->second.pending_remove_batch_id = -1;
        }
        track_it->second.remove_exported = true;
    }
    for (const OldPointKey& key : batch_it->second.add_keys) {
        auto track_it = add_point_maintenance_.find(key);
        if (track_it == add_point_maintenance_.end()) continue;
        if (track_it->second.pending_add_batch_id == batch_id) {
            track_it->second.pending_add_batch_id = -1;
        }
        track_it->second.add_exported = true;
    }
    pending_batches_.erase(batch_it);
    result.refresh_prior_required = true;
    return result;
}

void TerrainChangeFrontEnd::setExportIntervalSeconds(double export_interval_s) {
    if (!std::isfinite(export_interval_s) || export_interval_s <= 0.0) {
        throw std::invalid_argument("export_interval_s must be finite and positive");
    }
    parameters_.export_interval_s = export_interval_s;
}

TerrainChangeFrontEnd::HeightProjection TerrainChangeFrontEnd::convertByHeightAxis(
    const PointXYZ& point) const {
    switch (parameters_.height_axis) {
    case HeightAxis::X:
        return {point.x, point.y, point.z};
    case HeightAxis::NegativeX:
        return {-point.x, point.y, point.z};
    case HeightAxis::Y:
        return {point.y, point.x, point.z};
    case HeightAxis::NegativeY:
        return {-point.y, point.x, point.z};
    case HeightAxis::NegativeZ:
        return {-point.z, point.x, point.y};
    case HeightAxis::Z:
    default:
        return {point.z, point.x, point.y};
    }
}

PointXYZ TerrainChangeFrontEnd::alignWorldPoint(const PointXYZ& point) const {
    if (parameters_.world_point_aligner) {
        return parameters_.world_point_aligner(point);
    }
    return point;
}

Bounds3D TerrainChangeFrontEnd::computeAlignedTransformedBounds(
    const std::vector<PointXYZ>& points,
    const Pose3D& pose) const {
    std::vector<PointXYZ> transformed;
    transformed.reserve(points.size());
    for (const PointXYZ& point : points) {
        if (!isFinite(point)) continue;
        transformed.push_back(alignWorldPoint(pose.transformPoint(point)));
    }
    return computeBounds(transformed);
}

GridIndex TerrainChangeFrontEnd::gridIndexForPoint(const PointXYZ& point) const {
    const HeightProjection projection = convertByHeightAxis(point);
    return {
        static_cast<int>(std::floor(projection.a / parameters_.grid_resolution_m)),
        static_cast<int>(std::floor(projection.b / parameters_.grid_resolution_m)),
    };
}

OldPointState TerrainChangeFrontEnd::pointStateAt(
    int keyframe_id,
    CloudType cloud_type,
    std::size_t point_index) const {
    const auto it = old_point_maintenance_.find({keyframe_id, cloud_type, point_index});
    if (it == old_point_maintenance_.end()) return OldPointState::Active;
    return it->second.state;
}

double TerrainChangeFrontEnd::pointWeightAt(
    int keyframe_id,
    CloudType cloud_type,
    std::size_t point_index) const {
    const auto it = old_point_maintenance_.find({keyframe_id, cloud_type, point_index});
    if (it == old_point_maintenance_.end()) return 1.0;
    return it->second.valid_weight;
}

std::size_t TerrainChangeFrontEnd::pointConfirmationAt(
    int keyframe_id,
    CloudType cloud_type,
    std::size_t point_index) const {
    const auto it = old_point_maintenance_.find({keyframe_id, cloud_type, point_index});
    if (it == old_point_maintenance_.end()) return 0;
    return it->second.remove_confirmations;
}

bool TerrainChangeFrontEnd::oldPointStateParticipates(OldPointState state) const {
    return state == OldPointState::Active || state == OldPointState::StaleOld;
}

} // namespace car_detection
