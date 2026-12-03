// 体素历史排序器：
// 首先按全局 voxel_coord 的 X/Y/Z 排序，使同一体素记录连续；
// 同一体素内按 time_begin 升序排列，time_begin 相同时有限 time_end 排在 +∞ 前。
// 排序结果决定 PointDataGrid 中同体素记录的属性索引顺序。

#include "map_update/history/VoxelHistorySorter.h"

#include <algorithm>
#include <cmath>

namespace map_update {
namespace {

bool lessRecord(const VDBPointRecord& a, const VDBPointRecord& b) {
    if (a.voxel_coord.x() != b.voxel_coord.x())
        return a.voxel_coord.x() < b.voxel_coord.x();
    if (a.voxel_coord.y() != b.voxel_coord.y())
        return a.voxel_coord.y() < b.voxel_coord.y();
    if (a.voxel_coord.z() != b.voxel_coord.z())
        return a.voxel_coord.z() < b.voxel_coord.z();
    if (a.time_begin != b.time_begin) return a.time_begin < b.time_begin;
    if (std::isinf(a.time_end) != std::isinf(b.time_end)) {
        return !std::isinf(a.time_end);
    }
    return a.time_end < b.time_end;
}

} // namespace

std::vector<VDBPointRecord> VoxelHistorySorter::sortRecordsByVoxelHistoryTime(
    const std::vector<VDBPointRecord>& records) const {
    auto sorted = records;
    sortInPlace(sorted);
    return sorted;
}

void VoxelHistorySorter::sortInPlace(
    std::vector<VDBPointRecord>& records) const {
    // stable_sort 在排序键完全相同时保留输入顺序，便于诊断异常重复记录。
    std::stable_sort(records.begin(), records.end(), lessRecord);
}

bool VoxelHistorySorter::isSorted(
    const std::vector<VDBPointRecord>& records) const {
    return std::is_sorted(records.begin(), records.end(), lessRecord);
}

void VoxelHistorySorter::sortAppendedInPlace(
    std::vector<VDBPointRecord>& records,
    std::size_t appended_begin) const {
    if (appended_begin >= records.size()) return;
    // 前半段来自已验证的旧 VDB，保持有序；只排序新增尾段，再线性合并。
    std::stable_sort(records.begin() + appended_begin, records.end(), lessRecord);
    std::inplace_merge(
        records.begin(), records.begin() + appended_begin, records.end(), lessRecord);
}

} // namespace map_update
