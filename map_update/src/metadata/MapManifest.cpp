// MapManifest 查询辅助实现：
// 在已解析的 tile 清单中判断某个 tile 是否存在，并返回其相对 VDB 路径。
// 更新模块通过这些接口保证 tiled 模式只更新已有 tile，不创建地图范围外的新文件。

#include "map_update/metadata/MapManifest.h"

namespace map_update {

void MapManifest::rebuildTileIndex() {
    tile_index_by_key_.clear();
    tile_index_by_key_.reserve(tiles.size());
    for (std::size_t i = 0; i < tiles.size(); ++i) {
        tile_index_by_key_[tiles[i].tile_key] = i;
    }
}

bool MapManifest::containsTile(
    const initial_vdb_builder::TileKey2D& key) const {
    if (tile_index_by_key_.size() != tiles.size()) {
        for (const auto& tile : tiles) {
            if (tile.tile_key == key) return true;
        }
        return false;
    }
    return tile_index_by_key_.find(key) != tile_index_by_key_.end();
}

std::string MapManifest::getTileRelativePath(
    const initial_vdb_builder::TileKey2D& key) const {
    if (tile_index_by_key_.size() != tiles.size()) {
        for (const auto& tile : tiles) {
            if (tile.tile_key == key) return tile.relative_path;
        }
        return {};
    }
    const auto found = tile_index_by_key_.find(key);
    if (found != tile_index_by_key_.end()) return tiles[found->second].relative_path;
    return {};
}

} // namespace map_update
