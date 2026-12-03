// manifest 更新写入器：
// 在原 manifest.json 上只追加本次更新时间、累计次数和更新历史。
// 不新增版本、不改变 VDB/tile 清单，确保覆盖更新不会偷偷扩展地图结构。

#include "map_update/storage/ManifestUpdateWriter.h"

#include "map_update/metadata/JsonFile.h"

namespace map_update {

bool ManifestUpdateWriter::update(
    const std::string& path,
    const MapManifest& manifest,
    double update_time,
    const std::string& report_path) {
    Json::Value root;
    if (!JsonFile::read(path, root, last_error_)) return false;
    root["last_update_time"] = update_time;
    root["update_count"] = Json::UInt64(manifest.update_count + 1);
    // 每次更新追加一条可追溯记录，report 使用版本目录内相对路径。
    Json::Value history;
    history["update_time"] = update_time;
    history["report"] = report_path;
    history["mode"] = "overwrite_original";
    root["update_history"].append(history);
    return JsonFile::writeAtomic(path, root, last_error_);
}

} // namespace map_update
