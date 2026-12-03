// YAML 配置加载与校验：
// 将 init_vdb_config.yaml 中的地图、输入、输出、坐标、属性及分块参数读取到
// InitVDBConfig，并集中检查必填项、数值范围和存储模式是否合法。

#include "initial_vdb_builder/config/ConfigLoader.h"

#include <yaml-cpp/yaml.h>

#include <sstream>

namespace initial_vdb_builder {

namespace {
template <typename T>
T readOr(const YAML::Node& node, const std::string& key, const T& fallback) {
    // 配置项缺失时保留 InitVDBConfig 中的默认值。
    return node && node[key] ? node[key].as<T>() : fallback;
}
}

Result ConfigLoader::load(const std::string& path, InitVDBConfig& config) {
    try {
        const YAML::Node root = YAML::LoadFile(path);
        const YAML::Node map = root["map"];
        const YAML::Node input = root["input"];
        const YAML::Node output = root["output"];
        const YAML::Node vdb = root["vdb"];
        const YAML::Node coordinate = root["coordinate"];
        const YAML::Node attributes = root["attributes"];
        const YAML::Node tiling = root["tiling"];

        config.map_id = readOr<std::string>(map, "map_id", config.map_id);
        config.version_id = readOr<std::string>(map, "version_id", config.version_id);
        config.input_path = readOr<std::string>(input, "pointcloud_path", config.input_path);
        config.input_format = readOr<std::string>(input, "format", config.input_format);
        config.output_root = readOr<std::string>(output, "root_dir", config.output_root);
        config.storage_mode = readOr<std::string>(output, "storage_mode", config.storage_mode);
        config.voxel_size = readOr<double>(vdb, "voxel_size", config.voxel_size);
        config.grid_name = readOr<std::string>(vdb, "grid_name", config.grid_name);
        config.coordinate_mode =
            readOr<std::string>(coordinate, "mode", config.coordinate_mode);
        config.origin_x = readOr<double>(coordinate, "origin_x", config.origin_x);
        config.origin_y = readOr<double>(coordinate, "origin_y", config.origin_y);
        config.origin_z = readOr<double>(coordinate, "origin_z", config.origin_z);
        if (attributes && attributes["rgb_default"]) {
            const auto rgb = attributes["rgb_default"];
            config.rgb_r = static_cast<uint8_t>(readOr<int>(rgb, "r", config.rgb_r));
            config.rgb_g = static_cast<uint8_t>(readOr<int>(rgb, "g", config.rgb_g));
            config.rgb_b = static_cast<uint8_t>(readOr<int>(rgb, "b", config.rgb_b));
        }
        config.tile_size_x_meter = readOr<double>(tiling, "tile_size_x_meter", config.tile_size_x_meter);
        config.tile_size_y_meter = readOr<double>(tiling, "tile_size_y_meter", config.tile_size_y_meter);
    } catch (const std::exception& e) {
        return Result::failure(std::string("failed to load config: ") + e.what());
    }
    return validate(config);
}

Result ConfigLoader::validate(const InitVDBConfig& config) {
    // 一次收集所有配置错误，避免用户逐项修改、反复运行。
    std::ostringstream errors;
    if (config.map_id.empty()) errors << "map.map_id is required; ";
    if (config.version_id.empty()) errors << "map.version_id is required; ";
    if (config.input_path.empty()) errors << "input.pointcloud_path is required; ";
    if (config.output_root.empty()) errors << "output.root_dir is required; ";
    if (!(config.voxel_size > 0.0)) errors << "vdb.voxel_size must be > 0; ";
    if (config.storage_mode != "single" && config.storage_mode != "tiled") errors << "output.storage_mode must be single or tiled; ";
    if (!(config.tile_size_x_meter > 0.0)) errors << "tiling.tile_size_x_meter must be > 0; ";
    if (!(config.tile_size_y_meter > 0.0)) errors << "tiling.tile_size_y_meter must be > 0; ";
    if (config.grid_name.empty()) errors << "vdb.grid_name is required; ";
    if (config.coordinate_mode != "openvdb_transform") {
        errors << "coordinate.mode must be openvdb_transform; ";
    }
    const std::string msg = errors.str();
    if (!msg.empty()) return Result::failure(msg);
    return Result::success();
}

} // namespace initial_vdb_builder
