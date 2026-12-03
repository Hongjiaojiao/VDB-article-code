// Tile 更新任务规划器：
// 合并 added/removed 队列涉及的 tile key，并只为 manifest 已登记的 tile 生成任务。
// 每个任务包含现有 VDB 绝对路径，以及顺序明确的 removed_voxels、added_voxels。

#include "map_update/planner/TileUpdatePlanner.h"

#include "initial_vdb_builder/spatial/TileKey2DHash.h"

#include <algorithm>
#include <filesystem>
#include <unordered_set>

namespace map_update {

std::vector<TileUpdateTask> TileUpdatePlanner::plan(
    const TileUpdateQueues& queues,
    const MapManifest& manifest,
    const std::string& version_dir) const {
    // 同一 tile 可能同时出现在 added 和 removed 队列，先求 key 并集避免重复重写。
    std::unordered_set<
        initial_vdb_builder::TileKey2D,
        initial_vdb_builder::TileKey2DHash> keys;
    for (const auto& entry : queues.added_tile_queues) keys.insert(entry.first);
    for (const auto& entry : queues.removed_tile_queues) keys.insert(entry.first);

    std::vector<initial_vdb_builder::TileKey2D> ordered(keys.begin(), keys.end());
    // 固定任务顺序，使日志、报告和批处理结果可复现。
    std::sort(ordered.begin(), ordered.end());
    std::vector<TileUpdateTask> tasks;
    for (const auto& key : ordered) {
        // 防御性检查：严禁因更新点落入未知 tile 而创建新 VDB。
        if (!manifest.containsTile(key)) continue;
        TileUpdateTask task;
        task.tile_key = key;
        task.vdb_path =
            (std::filesystem::path(version_dir) /
             manifest.getTileRelativePath(key)).string();
        const auto removed = queues.removed_tile_queues.find(key);
        if (removed != queues.removed_tile_queues.end()) {
            task.removed_voxels = removed->second;
        }
        const auto added = queues.added_tile_queues.find(key);
        if (added != queues.added_tile_queues.end()) {
            task.added_voxels = added->second;
        }
        tasks.push_back(std::move(task));
    }
    return tasks;
}

} // namespace map_update
