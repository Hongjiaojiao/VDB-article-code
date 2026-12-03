// single 模式 VDB 更新器：
// 将整份 added/removed 体素集合交给统一的单文件更新流水线，
// 对版本目录中的 map_init.vdb 完成历史提取、状态更新、重建和安全覆盖。

#include "map_update/vdb_update/SingleVDBUpdater.h"

#include "VDBUpdatePipeline.h"

namespace map_update {

UpdateStatistics SingleVDBUpdater::update(
    const std::string& vdb_path,
    const UpdateVoxelSet& voxel_set,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite) const {
    return updateOneVDBFile(
        vdb_path, voxel_set.removed_voxels, voxel_set.added_voxels,
        metadata, update_time, backup_before_overwrite);
}

} // namespace map_update
