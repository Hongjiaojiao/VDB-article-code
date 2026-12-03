// 输出路径管理：
// 按 root/map_id/versions/version_id 约定集中生成版本目录、单文件 VDB 路径、
// tiles 目录以及 tile 相对路径，避免各模块自行拼接路径造成命名不一致。

#include "initial_vdb_builder/storage/OutputPathManager.h"

#include <filesystem>
#include <sstream>

namespace initial_vdb_builder {

OutputPathManager::OutputPathManager(const InitVDBConfig& config) : config_(config) {}

std::string OutputPathManager::versionDir() const {
    return (std::filesystem::path(config_.output_root) / config_.map_id / "versions" / config_.version_id).string();
}

std::string OutputPathManager::tilesDir() const {
    return (std::filesystem::path(versionDir()) / "tiles").string();
}

std::string OutputPathManager::singleVdbPath() const {
    return (std::filesystem::path(versionDir()) / "map_init.vdb").string();
}

std::string OutputPathManager::tileVdbPath(const TileKey2D& key) const {
    return (std::filesystem::path(versionDir()) / tileRelativePath(key)).string();
}

std::string OutputPathManager::tileRelativePath(const TileKey2D& key) {
    std::ostringstream oss;
    oss << "tiles/tile_" << key.x << "_" << key.y << ".vdb";
    return oss.str();
}

} // namespace initial_vdb_builder
