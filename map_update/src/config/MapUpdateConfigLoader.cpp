// 地图更新 YAML 配置加载器：
// 读取目标地图版本、数据库根目录、added/removed 输入、更新时间、覆盖策略和压缩开关。
// 体素尺寸、坐标原点、分块尺寸及 Grid 名称不从更新配置读取，而由已有 metadata/manifest 决定。

#include "map_update/config/MapUpdateConfigLoader.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <sstream>
#include <vector>

namespace map_update {
namespace {

template <typename T>
T readOr(const YAML::Node& node, const char* key, const T& fallback) {
    // 可选字段缺失时保留 MapUpdateConfig 中定义的默认值。
    return node && node[key] ? node[key].as<T>() : fallback;
}

std::vector<std::string> readPathList(
    const YAML::Node& node,
    const char* singular_key,
    const char* plural_key,
    const std::vector<std::string>& fallback) {
    std::vector<std::string> paths = fallback;
    if (node && node[plural_key]) {
        paths.clear();
        const auto values = node[plural_key];
        if (values.IsSequence()) {
            for (const auto& value : values) paths.push_back(value.as<std::string>());
        } else {
            paths.push_back(values.as<std::string>());
        }
        return paths;
    }
    if (node && node[singular_key]) {
        paths.clear();
        paths.push_back(node[singular_key].as<std::string>());
    }
    return paths;
}

std::string firstOrEmpty(const std::vector<std::string>& values) {
    return values.empty() ? std::string{} : values.front();
}

} // namespace

initial_vdb_builder::Result MapUpdateConfigLoader::load(
    const std::string& path, MapUpdateConfig& config) {
    try {
        const YAML::Node root = YAML::LoadFile(path);
        const auto map = root["map"];
        const auto database = root["database"];
        const auto input = root["input"];
        const auto update = root["update"];
        const auto policy = root["policy"];
        const auto compression = root["compression"];

        config.map_id = readOr<std::string>(map, "map_id", config.map_id);
        config.version_id = readOr<std::string>(map, "version_id", config.version_id);
        config.vdb_database_root =
            readOr<std::string>(database, "root_dir", config.vdb_database_root);
        config.added_points_paths = readPathList(
            input, "added_points_path", "added_points_paths",
            config.added_points_paths);
        config.removed_points_paths = readPathList(
            input, "removed_points_path", "removed_points_paths",
            config.removed_points_paths);
        config.added_points_path = firstOrEmpty(config.added_points_paths);
        config.removed_points_path = firstOrEmpty(config.removed_points_paths);
        config.input_format = readOr<std::string>(input, "format", config.input_format);
        config.update_time_mode =
            readOr<std::string>(update, "update_time_mode", config.update_time_mode);
        config.update_time = readOr<double>(update, "update_time", config.update_time);
        config.overwrite_original =
            readOr<bool>(update, "overwrite_original", config.overwrite_original);
        config.backup_before_overwrite =
            readOr<bool>(update, "backup_before_overwrite", config.backup_before_overwrite);
        config.out_of_range_policy =
            readOr<std::string>(policy, "out_of_range_policy", config.out_of_range_policy);
        config.removed_no_active_latest_policy = readOr<std::string>(
            policy, "removed_no_active_latest_policy",
            config.removed_no_active_latest_policy);
        config.added_active_latest_exists_policy = readOr<std::string>(
            policy, "added_active_latest_exists_policy",
            config.added_active_latest_exists_policy);
        config.enable_attribute_compression = readOr<bool>(
            compression, "enable_attribute_compression",
            config.enable_attribute_compression);
    } catch (const std::exception& e) {
        return initial_vdb_builder::Result::failure(
            std::string("failed to load update config: ") + e.what());
    }
    return validate(config);
}

initial_vdb_builder::Result MapUpdateConfigLoader::validate(
    const MapUpdateConfig& config) {
    // 一次收集所有配置错误，便于用户集中修改。
    std::ostringstream errors;
    if (config.map_id.empty()) errors << "map.map_id is required; ";
    if (config.version_id.empty()) errors << "map.version_id is required; ";
    if (config.vdb_database_root.empty()) errors << "database.root_dir is required; ";
    const bool added_empty =
        config.added_points_path.empty() && config.added_points_paths.empty();
    const bool removed_empty =
        config.removed_points_path.empty() && config.removed_points_paths.empty();
    if (added_empty && removed_empty) {
        errors << "at least one added or removed point cloud is required; ";
    }
    if (config.update_time_mode != "now" && config.update_time_mode != "manual") {
        errors << "update.update_time_mode must be now or manual; ";
    }
    if (config.update_time_mode == "manual" &&
        (!std::isfinite(config.update_time) || config.update_time <= 0.0)) {
        errors << "update.update_time must be a positive finite value in manual mode; ";
    }
    if (!config.overwrite_original) {
        errors << "update.overwrite_original must be true for the current module; ";
    }
    const auto message = errors.str();
    return message.empty() ? initial_vdb_builder::Result::success()
                           : initial_vdb_builder::Result::failure(message);
}

} // namespace map_update
