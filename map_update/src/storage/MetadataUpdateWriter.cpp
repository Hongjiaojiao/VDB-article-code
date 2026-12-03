// metadata 更新写入器：
// 在保留原有地图坐标和 Schema 信息的基础上，更新 last_update_time、update_count、
// 最后报告、压缩状态和 update_history；single 模式还会补写推导出的 voxel_bounds。

#include "map_update/storage/MetadataUpdateWriter.h"

#include "map_update/metadata/JsonFile.h"

namespace map_update {

bool MetadataUpdateWriter::update(
    const std::string& path,
    const MapMetadata& metadata,
    double update_time,
    const std::string& report_path,
    bool compression_enabled) {
    Json::Value root;
    if (!JsonFile::read(path, root, last_error_)) return false;
    root["last_update_time"] = update_time;
    root["update_count"] = Json::UInt64(metadata.update_count + 1);
    root["last_update_report"] = report_path;
    root["attribute_compression"]["enabled"] = compression_enabled;
    root["attribute_compression"]["p_constant_zero"] = true;
    root["attribute_compression"]["rgb_per_record"] = true;
    root["attribute_compression"]["missing_input_rgb_default_white"] = true;
    root["attribute_compression"]["rgb_collapsed_only_when_uniform"] = true;
    root["attribute_compression"].removeMember("rgb_default_white");
    // tiled 模式依赖 manifest tile 范围；single 模式依赖该包围盒做更新点范围判断。
    if (metadata.voxel_bounds.valid) {
        auto& bounds = root["voxel_bounds"];
        bounds["min_x"] = Json::Int64(metadata.voxel_bounds.min_x);
        bounds["min_y"] = Json::Int64(metadata.voxel_bounds.min_y);
        bounds["min_z"] = Json::Int64(metadata.voxel_bounds.min_z);
        bounds["max_x"] = Json::Int64(metadata.voxel_bounds.max_x);
        bounds["max_y"] = Json::Int64(metadata.voxel_bounds.max_y);
        bounds["max_z"] = Json::Int64(metadata.voxel_bounds.max_z);
    }
    Json::Value history;
    history["update_time"] = update_time;
    history["report"] = report_path;
    history["mode"] = "overwrite_original";
    root["update_history"].append(history);
    return JsonFile::writeAtomic(path, root, last_error_);
}

} // namespace map_update
