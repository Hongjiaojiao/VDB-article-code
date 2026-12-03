// 体素历史索引：
// 将 VDBPointRecord 按 voxel_coord 建立“体素 -> latest record 下标”的哈希索引。
// 更新流程只需要快速找到最新记录，避免为数百万单历史体素创建大量小 vector。

#include "map_update/history/VoxelHistoryIndexer.h"

namespace map_update {
namespace {
initial_vdb_builder::VoxelKey keyOf(const openvdb::Coord& c) {
    return {c.x(), c.y(), c.z()};
}
}

void VoxelHistoryIndexer::build(const std::vector<VDBPointRecord>& records) {
    // records_ 只保存外部数组地址，调用方修改数组容量后必须重新 build。
    latest_indices_.clear();
    latest_indices_.reserve(records.size());
    records_ = &records;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto key = keyOf(records[i].voxel_coord);
        const auto found = latest_indices_.find(key);
        if (found == latest_indices_.end() ||
            records[i].time_begin > records[found->second].time_begin) {
            latest_indices_[key] = i;
        }
    }
}

std::optional<std::size_t> VoxelHistoryIndexer::findLatestRecordIndex(
    const openvdb::Coord& voxel) const {
    const auto found = latest_indices_.find(keyOf(voxel));
    if (found == latest_indices_.end() || !records_) return std::nullopt;
    return found->second;
}

} // namespace map_update
