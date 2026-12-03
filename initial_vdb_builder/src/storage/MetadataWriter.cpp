// 地图元数据 JSON 写入器：
// 生成 metadata.json，描述地图坐标系、体素和分块参数、VDB Grid 类型、
// 点属性模式以及重复体素处理规则。该文件表达“数据如何组织”，不记录运行统计。

#include "initial_vdb_builder/storage/MetadataWriter.h"

#include <fstream>

namespace initial_vdb_builder {

bool MetadataWriter::write(const std::string& path, const InitVDBConfig& config) const {
    std::ofstream out(path);
    if (!out) return false;
    out << "{\n"
        << "  \"map_id\": \"" << config.map_id << "\",\n"
        << "  \"version_id\": \"" << config.version_id << "\",\n"
        << "  \"version_type\": \"initial\",\n"
        << "  \"storage_mode\": \"" << config.storage_mode << "\",\n"
        << "  \"voxel_size\": " << config.voxel_size << ",\n"
        << "  \"coordinate\": {\n"
        << "    \"mode\": \"openvdb_transform\",\n"
        << "    \"origin_semantic\": \"world_position_of_index_0_center\",\n"
        << "    \"voxel_index_rule\": \"nearest_integer_center\",\n"
        << "    \"half_voxel_tie_rule\": \"toward_positive_index\",\n"
        << "    \"origin_x\": " << config.origin_x
        << ", \"origin_y\": " << config.origin_y
        << ", \"origin_z\": " << config.origin_z << ",\n"
        << "    \"index_to_world_matrix\": [\n"
        << "      [" << config.voxel_size << ", 0, 0, " << config.origin_x << "],\n"
        << "      [0, " << config.voxel_size << ", 0, " << config.origin_y << "],\n"
        << "      [0, 0, " << config.voxel_size << ", " << config.origin_z << "],\n"
        << "      [0, 0, 0, 1]\n"
        << "    ]\n"
        << "  },\n"
        << "  \"tiling\": {\"type\": \"2d_xy\", \"tile_size_x_meter\": " << config.tile_size_x_meter
        << ", \"tile_size_y_meter\": " << config.tile_size_y_meter << ", \"z_split\": false},\n"
        << "  \"grid\": {\n"
        << "    \"name\": \"" << config.grid_name << "\",\n"
        << "    \"type\": \"PointDataGrid\",\n"
        << "    \"attributes\": [\n"
        << "      {\"name\": \"P\", \"type\": \"Vec3f\", \"value_rule\": \"constant_zero_offset\"},\n"
        << "      {\"name\": \"time_begin\", \"type\": \"double\", \"value_rule\": \"build_start_time\"},\n"
        << "      {\"name\": \"time_end\", \"type\": \"double\", \"value_rule\": \"positive_infinity\"},\n"
        << "      {\"semantic\": \"rgb\", \"value_rule\": \"source_per_point_or_default\", \"storage\": [\n"
        << "        {\"name\": \"rgb_r\", \"type\": \"uint8\", \"default\": " << static_cast<int>(config.rgb_r) << "},\n"
        << "        {\"name\": \"rgb_g\", \"type\": \"uint8\", \"default\": " << static_cast<int>(config.rgb_g) << "},\n"
        << "        {\"name\": \"rgb_b\", \"type\": \"uint8\", \"default\": " << static_cast<int>(config.rgb_b) << "}\n"
        << "      ]}\n"
        << "    ]\n"
        << "  },\n"
        << "  \"point_rule\": {\"max_points_per_voxel\": 1, \"duplicate_voxel_policy\": \"merge_to_one_voxel\", \"duplicate_voxel_rgb_policy\": \"channel_mean\"}\n"
        << "}\n";
    return true;
}

} // namespace initial_vdb_builder
