// 单个 VDB 文件内的状态更新器：
// 维护同一 voxel 的时间历史链。服务入口已先消解同一更新内 added/removed 的交集；
// 本类只处理过滤后的 tile 内队列：先关闭 removed 对应的 latest active 记录，
// 再为无 active 记录的 added voxel 追加新记录，最后排序并验证整个历史链。

#include "map_update/vdb_update/TileStateUpdater.h"

#include "map_update/history/VoxelHistoryIndexer.h"
#include "map_update/history/VoxelHistorySorter.h"
#include "map_update/validate/VoxelHistoryValidator.h"

#include <cmath>
#include <cstddef>
#include <limits>

namespace map_update {

TileUpdateResult TileStateUpdater::updateTileRecords(
    std::vector<VDBPointRecord>& records,
    const std::vector<openvdb::Coord>& removed_voxels,
    const std::vector<AddedVoxelRecord>& added_voxels,
    double update_time) const {
    TileUpdateResult result;
    VoxelHistoryIndexer indexer;
    // removed 修改 time_end 不改变数组结构，可复用第一次构建的索引。
    indexer.build(records);

    // 过滤后的队列仍按 removed -> added 执行，保证普通删除和新增的时间顺序明确。
    for (const auto& voxel : removed_voxels) {
        const auto latest_index = indexer.findLatestRecordIndex(voxel);
        if (!latest_index) {
            // 精确体素匹配；邻近体素不会被推测为待删除点。
            ++result.statistics.removed_no_history_points;
            continue;
        }
        auto& latest = records[*latest_index];
        if (!std::isinf(latest.time_end)) {
            ++result.statistics.removed_latest_not_active_points;
            continue;
        }
        if (!(latest.time_begin < update_time)) {
            ++result.statistics.removed_time_conflict_points;
            continue;
        }
        latest.time_end = update_time;
        ++result.statistics.closed_records;
    }

    // removed 已改变 active 状态，added 前重新建立 latest 查询索引。
    indexer.build(records);
    const std::size_t appended_begin = records.size();
    for (const auto& added : added_voxels) {
        const auto& voxel = added.voxel_coord;
        const auto latest_index = indexer.findLatestRecordIndex(voxel);
        if (latest_index) {
            const auto& latest = records[*latest_index];
            if (std::isinf(latest.time_end)) {
                ++result.statistics.added_active_latest_exists_points;
                continue;
            }
            if (!(latest.time_end <= update_time)) {
                ++result.statistics.added_time_conflict_points;
                continue;
            }
        }
        // 新记录使用固定 P=0、added 输入 RGB 和 [update_time, +inf) 时间区间。
        VDBPointRecord record;
        record.voxel_coord = voxel;
        record.time_begin = update_time;
        record.time_end = std::numeric_limits<double>::infinity();
        record.rgb_r = added.rgb_r;
        record.rgb_g = added.rgb_g;
        record.rgb_b = added.rgb_b;
        records.push_back(record);
        ++result.statistics.added_records;
    }

    // 旧 records 已在流水线入口排序和校验过；这里只有尾部 added 需要排序后归并。
    VoxelHistorySorter().sortAppendedInPlace(records, appended_begin);
    VoxelHistoryValidationReport validation;
    result.success = VoxelHistoryValidator().validate(records, validation);
    result.statistics.p_non_zero_records += validation.p_non_zero_records;
    result.statistics.history_order_error_voxels += validation.order_error_voxels;
    result.statistics.history_validation_failed_voxels += validation.invalid_voxels;
    return result;
}

} // namespace map_update
