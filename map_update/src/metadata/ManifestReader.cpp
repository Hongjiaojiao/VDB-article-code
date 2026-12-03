// 地图 manifest 读取器：
// 解析地图 ID、最新版本、存储模式和更新历史。
// tiled 模式恢复已有 tile key/相对路径列表；single 模式恢复 map_init.vdb 路径，
// 为范围校验和更新任务规划提供唯一可信的文件清单。

#include "map_update/metadata/ManifestReader.h"

#include "map_update/metadata/JsonFile.h"

namespace map_update {

initial_vdb_builder::Result ManifestReader::read(
    const std::string& path, MapManifest& manifest) const {
    Json::Value root;
    std::string error;
    if (!JsonFile::read(path, root, error)) {
        return initial_vdb_builder::Result::failure(error);
    }
    manifest.map_id = root["map_id"].asString();
    manifest.latest_version = root["latest_version"].asString();
    manifest.last_update_time = root.get("last_update_time", 0.0).asDouble();
    manifest.update_count = root.get("update_count", Json::UInt64(0)).asUInt64();
    const Json::Value versions = root["versions"];
    if (!versions.isArray() || versions.empty()) {
        return initial_vdb_builder::Result::failure("manifest has no versions");
    }
    // 优先读取 latest_version 指向的版本；旧清单异常缺失时回退到第一个版本。
    const Json::Value* version = nullptr;
    for (const auto& candidate : versions) {
        if (candidate["version_id"].asString() == manifest.latest_version) {
            version = &candidate;
            break;
        }
    }
    if (!version) version = &versions[0];
    manifest.storage_mode = (*version)["storage_mode"].asString();
    if (manifest.storage_mode == "tiled") {
        for (const auto& item : (*version)["tiles"]) {
            const auto& key = item["tile_key"];
            if (!key.isArray() || key.size() != 2) continue;
            manifest.tiles.push_back({
                {key[0].asInt64(), key[1].asInt64()},
                item["path"].asString(),
                item.get("grid_name", "points").asString()});
        }
    } else {
        const auto& files = (*version)["vdb_files"];
        if (files.isArray() && !files.empty()) {
            manifest.single_vdb_relative_path = files[0]["path"].asString();
        }
        if (manifest.single_vdb_relative_path.empty()) {
            manifest.single_vdb_relative_path = "map_init.vdb";
        }
    }
    for (const auto& item : root["update_history"]) {
        manifest.update_history.push_back({
            item.get("update_time", 0.0).asDouble(),
            item.get("report", "").asString(),
            item.get("mode", "overwrite_original").asString()});
    }
    manifest.rebuildTileIndex();
    return initial_vdb_builder::Result::success();
}

} // namespace map_update
