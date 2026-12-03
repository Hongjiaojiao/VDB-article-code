// 已有地图范围校验器：
// tiled 模式根据 TilePartitioner2D 计算 tile key，并要求其存在于 manifest；
// single 模式要求体素落在 metadata.voxel_bounds 内。
// 该模块只判断是否可更新，不允许创建新 tile 或扩大包围盒。

#include "map_update/validate/MapExtentValidator.h"

namespace map_update {

MapExtentValidator::MapExtentValidator(
    const MapMetadata& metadata,
    const MapManifest& manifest,
    const initial_vdb_builder::TilePartitioner2D& partitioner)
    : metadata_(metadata), manifest_(manifest), partitioner_(partitioner) {}

bool MapExtentValidator::isInsideExistingMap(const openvdb::Coord& voxel) const {
    if (metadata_.storage_mode == "tiled") {
        return manifest_.containsTile(partitioner_.voxelToTile(voxel));
    }
    return metadata_.voxel_bounds.contains(voxel);
}

} // namespace map_update
