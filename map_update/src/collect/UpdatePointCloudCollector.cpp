// 更新点云收集器：
// added 点保留输入 RGB；同一体素存在多个 added 点时取逐通道平均值。
// removed 仅需要体素坐标。输入缺少 RGB 时使用白色。

#include "map_update/collect/UpdatePointCloudCollector.h"

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/reader/PointReaderFactory.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"
#include "map_update/model/UpdateVoxelDeduplicator.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace map_update {
namespace {

using initial_vdb_builder::VoxelKey;
using initial_vdb_builder::VoxelKeyHash;

struct ColorAccumulator {
    uint64_t r{0};
    uint64_t g{0};
    uint64_t b{0};
    uint64_t count{0};
    std::size_t index{0};
};

std::vector<std::string> effectivePaths(
    const std::vector<std::string>& paths,
    const std::string& legacy_path) {
    if (!paths.empty()) return paths;
    if (!legacy_path.empty()) return {legacy_path};
    return {};
}

VoxelKey toVoxelKey(const openvdb::Coord& coord) {
    return {coord.x(), coord.y(), coord.z()};
}

template <typename PointHandler>
bool streamFiles(
    const std::vector<std::string>& paths,
    const std::string& format,
    PointHandler&& handler,
    std::string& error) {
    for (const auto& path : paths) {
        initial_vdb_builder::InitVDBConfig reader_config;
        reader_config.input_path = path;
        reader_config.input_format = format;
        auto reader = initial_vdb_builder::createPointReader(reader_config);
        if (!reader) {
            error = "unsupported update point format: " + format;
            return false;
        }
        if (!reader->streamPoints(path, handler)) {
            error = reader->lastError();
            return false;
        }
    }
    return true;
}

bool collectAddedFiles(
    const std::vector<std::string>& paths,
    const std::string& format,
    const initial_vdb_builder::CoordinateTransform& transform,
    const MapExtentValidator& extent_validator,
    UpdateVoxelSet& result,
    std::string& error) {
    std::unordered_map<VoxelKey, ColorAccumulator, VoxelKeyHash> accumulators;
    const bool ok = streamFiles(paths, format,
        [&](const initial_vdb_builder::RawPoint& point) {
            ++result.added_input_points;
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.z)) {
                ++result.added_invalid_points;
                return true;
            }
            const auto voxel = transform.worldToVoxel(point.x, point.y, point.z);
            if (!extent_validator.isInsideExistingMap(voxel)) {
                ++result.added_out_of_range_points;
                return true;
            }
            const auto color = point.has_rgb
                ? point.rgb
                : initial_vdb_builder::Rgb8{};
            auto [it, inserted] = accumulators.try_emplace(toVoxelKey(voxel));
            auto& accumulator = it->second;
            if (inserted) {
                accumulator.index = result.added_voxels.size();
                result.added_voxels.push_back({voxel, 255, 255, 255});
            } else {
                ++result.added_duplicate_voxels;
            }
            accumulator.r += color.r;
            accumulator.g += color.g;
            accumulator.b += color.b;
            ++accumulator.count;
            return true;
        }, error);
    if (!ok) return false;

    for (const auto& [key, accumulator] : accumulators) {
        (void)key;
        auto& voxel = result.added_voxels[accumulator.index];
        voxel.rgb_r = static_cast<uint8_t>(
            (accumulator.r + accumulator.count / 2) / accumulator.count);
        voxel.rgb_g = static_cast<uint8_t>(
            (accumulator.g + accumulator.count / 2) / accumulator.count);
        voxel.rgb_b = static_cast<uint8_t>(
            (accumulator.b + accumulator.count / 2) / accumulator.count);
    }
    result.added_valid_voxels = result.added_voxels.size();
    return true;
}

bool collectRemovedFiles(
    const std::vector<std::string>& paths,
    const std::string& format,
    const initial_vdb_builder::CoordinateTransform& transform,
    const MapExtentValidator& extent_validator,
    UpdateVoxelSet& result,
    std::string& error) {
    UpdateVoxelDeduplicator deduplicator;
    const bool ok = streamFiles(paths, format,
        [&](const initial_vdb_builder::RawPoint& point) {
            ++result.removed_input_points;
            if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
                !std::isfinite(point.z)) {
                ++result.removed_invalid_points;
                return true;
            }
            const auto voxel = transform.worldToVoxel(point.x, point.y, point.z);
            if (!extent_validator.isInsideExistingMap(voxel)) {
                ++result.removed_out_of_range_points;
                return true;
            }
            if (!deduplicator.tryInsert(voxel)) {
                ++result.removed_duplicate_voxels;
                return true;
            }
            result.removed_voxels.push_back(voxel);
            return true;
        }, error);
    result.removed_valid_voxels = result.removed_voxels.size();
    return ok;
}

void removeAddedRemovedOverlap(UpdateVoxelSet& result) {
    std::unordered_set<VoxelKey, VoxelKeyHash> removed_keys;
    removed_keys.reserve(result.removed_voxels.size());
    for (const auto& voxel : result.removed_voxels) {
        removed_keys.insert(toVoxelKey(voxel));
    }

    std::unordered_set<VoxelKey, VoxelKeyHash> overlap_keys;
    overlap_keys.reserve(
        std::min(result.added_voxels.size(), result.removed_voxels.size()));
    std::vector<AddedVoxelRecord> filtered_added;
    filtered_added.reserve(result.added_voxels.size());
    for (const auto& voxel : result.added_voxels) {
        const auto key = toVoxelKey(voxel.voxel_coord);
        if (removed_keys.find(key) != removed_keys.end()) {
            overlap_keys.insert(key);
            continue;
        }
        filtered_added.push_back(voxel);
    }

    if (overlap_keys.empty()) return;

    std::vector<openvdb::Coord> filtered_removed;
    filtered_removed.reserve(result.removed_voxels.size());
    for (const auto& voxel : result.removed_voxels) {
        if (overlap_keys.find(toVoxelKey(voxel)) == overlap_keys.end()) {
            filtered_removed.push_back(voxel);
        }
    }

    result.overlap_added_removed_voxels =
        static_cast<uint64_t>(overlap_keys.size());
    result.added_voxels = std::move(filtered_added);
    result.removed_voxels = std::move(filtered_removed);
    result.added_valid_voxels -= result.overlap_added_removed_voxels;
    result.removed_valid_voxels -= result.overlap_added_removed_voxels;
}

} // namespace

UpdateVoxelSet UpdatePointCloudCollector::collect(
    const MapUpdateConfig& config,
    const MapMetadata&,
    const MapManifest&,
    const initial_vdb_builder::CoordinateTransform& transform,
    const MapExtentValidator& extent_validator) {
    last_error_.clear();
    UpdateVoxelSet result;
    if (!collectAddedFiles(
            effectivePaths(config.added_points_paths, config.added_points_path),
            config.input_format, transform, extent_validator, result, last_error_)) {
        return result;
    }
    collectRemovedFiles(
        effectivePaths(config.removed_points_paths, config.removed_points_path),
        config.input_format, transform, extent_validator, result, last_error_);
    if (last_error_.empty()) removeAddedRemovedOverlap(result);
    return result;
}

} // namespace map_update
