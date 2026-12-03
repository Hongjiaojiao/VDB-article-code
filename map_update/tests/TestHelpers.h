#pragma once

#include "initial_vdb_builder/vdb/VDBWriter.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/VDBPointRecord.h"
#include "map_update/vdb_update/PointAttributeCompressionOptimizer.h"
#include "map_update/vdb_update/VDBPointRecordBuilder.h"

#include <filesystem>
#include <cassert>
#include <fstream>
#include <array>
#include <limits>
#include <string>
#include <vector>

namespace test_helpers {

inline std::filesystem::path tempDir(const std::string& name) {
    auto path = std::filesystem::temp_directory_path() / ("map_update_" + name);
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
    std::filesystem::create_directories(path, ec);
    return path;
}

inline map_update::MapMetadata metadata(const std::string& mode = "tiled") {
    map_update::MapMetadata value;
    value.map_id = "test_map";
    value.version_id = "v1";
    value.storage_mode = mode;
    value.voxel_size = 0.1;
    value.tile_size_x_meter = 1.0;
    value.tile_size_y_meter = 1.0;
    value.grid_name = "points";
    value.attribute_compression_enabled = true;
    return value;
}

inline bool writeVDB(
    const std::filesystem::path& path,
    const std::vector<map_update::VDBPointRecord>& records,
    const map_update::MapMetadata& metadata) {
    auto grid =
        map_update::VDBPointRecordBuilder().buildFromRecords(records, metadata);
    map_update::PointAttributeCompressionOptimizer().optimize(grid, metadata);
    return initial_vdb_builder::VDBWriter().write(path.string(), {grid});
}

inline void writeAsciiPly(
    const std::filesystem::path& path,
    const std::vector<std::array<std::string, 3>>& points) {
    std::ofstream out(path);
    out << "ply\nformat ascii 1.0\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\nend_header\n";
    for (const auto& p : points) {
        out << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    }
}

inline void writeBinaryPly(
    const std::filesystem::path& path,
    const std::vector<std::array<float, 3>>& points) {
    std::ofstream out(path, std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\nend_header\n";
    for (const auto& point : points) {
        out.write(
            reinterpret_cast<const char*>(point.data()),
            static_cast<std::streamsize>(sizeof(float) * point.size()));
    }
}


inline void writeBinaryPlyRgb(
    const std::filesystem::path& path,
    const std::vector<std::array<float, 3>>& points,
    const std::vector<std::array<std::uint8_t, 3>>& colors) {
    assert(points.size() == colors.size());
    std::ofstream out(path, std::ios::binary);
    out << "ply\nformat binary_little_endian 1.0\n"
        << "element vertex " << points.size() << "\n"
        << "property float x\nproperty float y\nproperty float z\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
        out.write(
            reinterpret_cast<const char*>(points[i].data()),
            static_cast<std::streamsize>(sizeof(float) * points[i].size()));
        out.write(reinterpret_cast<const char*>(colors[i].data()), 3);
    }
}

inline void writeVersionJson(
    const std::filesystem::path& version_dir,
    const map_update::MapMetadata& metadata) {
    Json::Value meta;
    meta["map_id"] = metadata.map_id;
    meta["version_id"] = metadata.version_id;
    meta["version_type"] = "initial";
    meta["storage_mode"] = metadata.storage_mode;
    meta["voxel_size"] = metadata.voxel_size;
    meta["coordinate"]["mode"] = metadata.coordinate_mode;
    meta["coordinate"]["origin_semantic"] = metadata.origin_semantic;
    meta["coordinate"]["voxel_index_rule"] = metadata.voxel_index_rule;
    meta["coordinate"]["half_voxel_tie_rule"] =
        metadata.half_voxel_tie_rule;
    meta["coordinate"]["origin_x"] = metadata.origin_x;
    meta["coordinate"]["origin_y"] = metadata.origin_y;
    meta["coordinate"]["origin_z"] = metadata.origin_z;
    const double matrix[4][4] = {
        {metadata.voxel_size, 0.0, 0.0, metadata.origin_x},
        {0.0, metadata.voxel_size, 0.0, metadata.origin_y},
        {0.0, 0.0, metadata.voxel_size, metadata.origin_z},
        {0.0, 0.0, 0.0, 1.0}};
    for (const auto& row_values : matrix) {
        Json::Value row(Json::arrayValue);
        for (const double value : row_values) row.append(value);
        meta["coordinate"]["index_to_world_matrix"].append(row);
    }
    meta["tiling"]["type"] = "2d_xy";
    meta["tiling"]["tile_size_x_meter"] = metadata.tile_size_x_meter;
    meta["tiling"]["tile_size_y_meter"] = metadata.tile_size_y_meter;
    meta["tiling"]["z_split"] = false;
    meta["grid"]["name"] = metadata.grid_name;
    meta["grid"]["type"] = "PointDataGrid";
    std::string error;
    map_update::JsonFile::writeAtomic(
        (version_dir / "metadata.json").string(), meta, error);

    Json::Value manifest;
    manifest["map_id"] = metadata.map_id;
    manifest["latest_version"] = metadata.version_id;
    Json::Value version;
    version["version_id"] = metadata.version_id;
    version["type"] = "initial";
    version["storage_mode"] = metadata.storage_mode;
    if (metadata.storage_mode == "tiled") {
        Json::Value tile;
        tile["tile_key"].append(0);
        tile["tile_key"].append(0);
        tile["path"] = "tiles/tile_0_0.vdb";
        tile["grid_name"] = metadata.grid_name;
        version["tiles"].append(tile);
    } else {
        Json::Value file;
        file["path"] = "map_init.vdb";
        file["grid_name"] = metadata.grid_name;
        version["vdb_files"].append(file);
    }
    version["metadata"] = "metadata.json";
    version["build_report"] = "build_report.json";
    manifest["versions"].append(version);
    map_update::JsonFile::writeAtomic(
        (version_dir / "manifest.json").string(), manifest, error);
}

} // namespace test_helpers
