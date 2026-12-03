// 地图 metadata 读取器：
// 从已有版本 metadata.json 恢复坐标原点、体素尺寸、分块尺寸、Grid 名称、
// single 模式 voxel_bounds、更新次数和属性压缩状态。
// 这些值直接控制更新坐标规则，禁止由 map_update_config.yaml 覆盖。

#include "map_update/metadata/MetadataReader.h"

#include "map_update/metadata/JsonFile.h"

#include <cmath>

namespace map_update {

initial_vdb_builder::Result MetadataReader::read(
    const std::string& path, MapMetadata& metadata) const {
    Json::Value root;
    std::string error;
    if (!JsonFile::read(path, root, error)) {
        return initial_vdb_builder::Result::failure(error);
    }
    metadata.map_id = root["map_id"].asString();
    metadata.version_id = root["version_id"].asString();
    metadata.storage_mode = root["storage_mode"].asString();
    metadata.voxel_size = root.get("voxel_size", 0.05).asDouble();
    const auto& coordinate = root["coordinate"];
    metadata.coordinate_mode = coordinate.get("mode", "").asString();
    metadata.origin_semantic =
        coordinate.get("origin_semantic", "").asString();
    metadata.voxel_index_rule =
        coordinate.get("voxel_index_rule", "").asString();
    metadata.half_voxel_tie_rule =
        coordinate.get("half_voxel_tie_rule", "").asString();
    metadata.origin_x = coordinate.get("origin_x", 0.0).asDouble();
    metadata.origin_y = coordinate.get("origin_y", 0.0).asDouble();
    metadata.origin_z = coordinate.get("origin_z", 0.0).asDouble();
    const auto& matrix = coordinate["index_to_world_matrix"];
    const auto& tiling = root["tiling"];
    metadata.tile_size_x_meter = tiling.get("tile_size_x_meter", 0.0).asDouble();
    metadata.tile_size_y_meter = tiling.get("tile_size_y_meter", 0.0).asDouble();
    metadata.grid_name = root["grid"].get("name", "points").asString();
    metadata.update_count = root.get("update_count", Json::UInt64(0)).asUInt64();
    metadata.last_update_time = root.get("last_update_time", 0.0).asDouble();
    metadata.last_update_report = root.get("last_update_report", "").asString();
    // 初始构建的旧 metadata 可能没有 bounds；single 服务会从 VDB 扫描补算。
    const auto& bounds = root["voxel_bounds"];
    if (bounds.isObject()) {
        metadata.voxel_bounds.min_x = bounds["min_x"].asInt64();
        metadata.voxel_bounds.min_y = bounds["min_y"].asInt64();
        metadata.voxel_bounds.min_z = bounds["min_z"].asInt64();
        metadata.voxel_bounds.max_x = bounds["max_x"].asInt64();
        metadata.voxel_bounds.max_y = bounds["max_y"].asInt64();
        metadata.voxel_bounds.max_z = bounds["max_z"].asInt64();
        metadata.voxel_bounds.valid = true;
    }
    const auto& compression = root["attribute_compression"];
    if (compression.isObject()) {
        metadata.attribute_compression_enabled =
            compression.get("enabled", true).asBool();
        metadata.p_constant_zero =
            compression.get("p_constant_zero", true).asBool();
    }
    for (const auto& item : root["update_history"]) {
        metadata.update_history.push_back({
            item.get("update_time", 0.0).asDouble(),
            item.get("report", "").asString(),
            item.get("mode", "overwrite_original").asString()});
    }
    if (metadata.storage_mode != "single" && metadata.storage_mode != "tiled") {
        return initial_vdb_builder::Result::failure(
            "metadata storage_mode must be single or tiled");
    }
    if (metadata.coordinate_mode != "openvdb_transform" ||
        metadata.origin_semantic != "world_position_of_index_0_center" ||
        metadata.voxel_index_rule != "nearest_integer_center" ||
        metadata.half_voxel_tie_rule != "toward_positive_index") {
        return initial_vdb_builder::Result::failure(
            "metadata coordinate contract is missing or incompatible");
    }
    if (!matrix.isArray() || matrix.size() != 4) {
        return initial_vdb_builder::Result::failure(
            "metadata index_to_world_matrix is missing");
    }
    const double expected[4][4] = {
        {metadata.voxel_size, 0.0, 0.0, metadata.origin_x},
        {0.0, metadata.voxel_size, 0.0, metadata.origin_y},
        {0.0, 0.0, metadata.voxel_size, metadata.origin_z},
        {0.0, 0.0, 0.0, 1.0}};
    for (Json::ArrayIndex row = 0; row < 4; ++row) {
        if (!matrix[row].isArray() || matrix[row].size() != 4) {
            return initial_vdb_builder::Result::failure(
                "metadata index_to_world_matrix must be 4x4");
        }
        for (Json::ArrayIndex col = 0; col < 4; ++col) {
            if (std::abs(matrix[row][col].asDouble() - expected[row][col]) >
                1e-12) {
                return initial_vdb_builder::Result::failure(
                    "metadata index_to_world_matrix does not match origin and voxel_size");
            }
        }
    }
    return initial_vdb_builder::Result::success();
}

} // namespace map_update
