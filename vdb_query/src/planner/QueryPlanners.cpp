#include "vdb_query/planner/QueryPlanners.h"

#include <algorithm>

namespace vdb_query {
namespace {

TileQueryTask makeTask(
    const map_update::ManifestTileInfo& tile,
    const std::filesystem::path& version_dir) {
    return {tile.tile_key, (version_dir / tile.relative_path).string()};
}

} // namespace

QueryPlan GlobalQueryPlanner::plan(
    const map_update::MapManifest& manifest,
    const std::filesystem::path& version_dir) const {
    QueryPlan plan;
    plan.tasks.reserve(manifest.tiles.size());
    for (const auto& tile : manifest.tiles) {
        plan.tasks.push_back(makeTask(tile, version_dir));
    }
    return plan;
}

QueryPlan LocalXYQueryPlanner::plan(
    const XYRange& range,
    const map_update::MapManifest& manifest,
    const std::filesystem::path& version_dir,
    const initial_vdb_builder::CoordinateTransform& transform,
    const initial_vdb_builder::TilePartitioner2D& partitioner) const {
    QueryPlan plan;
    plan.xy_range = range;
    plan.xy_range.enabled = true;

    const auto a = transform.worldToVoxel(range.min_x, range.min_y, 0.0);
    const auto b = transform.worldToVoxel(range.min_x, range.max_y, 0.0);
    const auto c = transform.worldToVoxel(range.max_x, range.min_y, 0.0);
    const auto d = transform.worldToVoxel(range.max_x, range.max_y, 0.0);
    const int min_vx = std::min({a.x(), b.x(), c.x(), d.x()});
    const int max_vx = std::max({a.x(), b.x(), c.x(), d.x()});
    const int min_vy = std::min({a.y(), b.y(), c.y(), d.y()});
    const int max_vy = std::max({a.y(), b.y(), c.y(), d.y()});

    const auto min_tile = partitioner.voxelToTile({min_vx, min_vy, 0});
    const auto max_tile = partitioner.voxelToTile({max_vx, max_vy, 0});

    std::unordered_set<
        initial_vdb_builder::TileKey2D,
        initial_vdb_builder::TileKey2DHash> candidate_keys;
    for (int64_t tx = min_tile.x; tx <= max_tile.x; ++tx) {
        for (int64_t ty = min_tile.y; ty <= max_tile.y; ++ty) {
            candidate_keys.insert({tx, ty});
        }
    }

    for (const auto& tile : manifest.tiles) {
        if (candidate_keys.find(tile.tile_key) != candidate_keys.end()) {
            plan.tasks.push_back(makeTask(tile, version_dir));
        }
    }
    return plan;
}

QueryPlan TileQueryPlanner::plan(
    const std::vector<initial_vdb_builder::TileKey2D>& keys,
    const map_update::MapManifest& manifest,
    const std::filesystem::path& version_dir) const {
    QueryPlan plan;
    for (const auto& key : keys) {
        const auto relative = manifest.getTileRelativePath(key);
        if (relative.empty()) {
            ++plan.invalid_tile_keys;
            continue;
        }
        plan.tasks.push_back({key, (version_dir / relative).string()});
    }
    return plan;
}

QueryPlan LocalPriorMapPlanner::plan(
    const VehiclePose& pose,
    double radius_meter,
    const map_update::MapManifest& manifest,
    const std::filesystem::path& version_dir,
    const initial_vdb_builder::CoordinateTransform& transform,
    const initial_vdb_builder::TilePartitioner2D& partitioner) const {
    XYRange bbox;
    bbox.enabled = true;
    bbox.min_x = pose.x - radius_meter;
    bbox.max_x = pose.x + radius_meter;
    bbox.min_y = pose.y - radius_meter;
    bbox.max_y = pose.y + radius_meter;
    QueryPlan plan = LocalXYQueryPlanner().plan(
        bbox, manifest, version_dir, transform, partitioner);
    plan.vehicle_pose = pose;
    plan.circle_range = {pose.x, pose.y, radius_meter, true};
    return plan;
}

} // namespace vdb_query
