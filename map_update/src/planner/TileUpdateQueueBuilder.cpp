// Tile 更新队列构建器：
// 使用与初始构建一致的 TilePartitioner2D，将 added 和 removed 体素分别按 tile key 分组。
// 两类队列保持独立，防止在后续任务中混淆更新语义和处理顺序。

#include "map_update/planner/TileUpdateQueueBuilder.h"

namespace map_update {

TileUpdateQueues TileUpdateQueueBuilder::buildQueues(
    const UpdateVoxelSet& voxel_set) const {
    TileUpdateQueues queues;
    for (const auto& voxel : voxel_set.added_voxels) {
        queues.added_tile_queues[partitioner_.voxelToTile(voxel.voxel_coord)].push_back(voxel);
    }
    for (const auto& voxel : voxel_set.removed_voxels) {
        queues.removed_tile_queues[partitioner_.voxelToTile(voxel)].push_back(voxel);
    }
    return queues;
}

} // namespace map_update
