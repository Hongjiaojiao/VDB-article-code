// 地图清单 JSON 写入器：
// 生成 manifest.json，记录地图当前版本以及该版本包含的 VDB 文件。
// single 模式登记单个 map_init.vdb；tiled 模式登记每个 tile key 和相对文件路径，
// 供后续地图加载器按版本或空间分块定位数据。

#include "initial_vdb_builder/storage/ManifestWriter.h"

#include <fstream>

namespace initial_vdb_builder {

bool ManifestWriter::write(const std::string& path, const InitVDBConfig& config, const BuildArtifacts& artifacts) const {
    std::ofstream out(path);
    if (!out) return false;
    out << "{\n"
        << "  \"map_id\": \"" << config.map_id << "\",\n"
        << "  \"latest_version\": \"" << config.version_id << "\",\n"
        << "  \"versions\": [\n"
        << "    {\n"
        << "      \"version_id\": \"" << config.version_id << "\",\n"
        << "      \"type\": \"initial\",\n"
        << "      \"storage_mode\": \"" << config.storage_mode << "\",\n";
    if (config.storage_mode == "single") {
        out << "      \"vdb_files\": [{\"path\": \"map_init.vdb\", \"grid_name\": \"" << config.grid_name << "\"}],\n";
    } else {
        // tile 使用相对版本目录的路径，使整个版本目录可以整体迁移。
        out << "      \"tiles\": [\n";
        for (std::size_t i = 0; i < artifacts.tiles.size(); ++i) {
            const auto& tile = artifacts.tiles[i];
            out << "        {\"tile_key\": [" << tile.key.x << ", " << tile.key.y << "], \"path\": \""
                << tile.relative_path << "\", \"grid_name\": \"" << config.grid_name << "\"}";
            out << (i + 1 == artifacts.tiles.size() ? "\n" : ",\n");
        }
        out << "      ],\n";
    }
    out << "      \"metadata\": \"metadata.json\",\n"
        << "      \"build_report\": \"build_report.json\"\n"
        << "    }\n"
        << "  ]\n"
        << "}\n";
    return true;
}

} // namespace initial_vdb_builder
