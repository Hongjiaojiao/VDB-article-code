#pragma once

#include "initial_vdb_builder/vdb/VDBWriter.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/VDBPointRecord.h"
#include "map_update/vdb_update/PointAttributeCompressionOptimizer.h"
#include "map_update/vdb_update/VDBPointRecordBuilder.h"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace query_test_helpers {

inline std::filesystem::path tempDir(const std::string& name) {
    auto path = std::filesystem::temp_directory_path() / ("vdb_query_" + name);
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
    value.voxel_size = 1.0;
    value.origin_x = 0.0;
    value.origin_y = 0.0;
    value.origin_z = 0.0;
    value.tile_size_x_meter = 10.0;
    value.tile_size_y_meter = 10.0;
    value.grid_name = "points";
    value.attribute_compression_enabled = true;
    if (mode == "single") {
        value.voxel_bounds = {0, 0, 0, 100, 100, 100, true};
    }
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

inline void writeVersionJson(
    const std::filesystem::path& version_dir,
    const map_update::MapMetadata& metadata,
    int tile_count = 2) {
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
    meta["grid"]["name"] = metadata.grid_name;
    meta["grid"]["type"] = "PointDataGrid";
    meta["last_update_time"] = metadata.last_update_time;
    meta["update_count"] = Json::UInt64(metadata.update_count);
    if (metadata.voxel_bounds.valid) {
        meta["voxel_bounds"]["min_x"] = Json::Int64(metadata.voxel_bounds.min_x);
        meta["voxel_bounds"]["min_y"] = Json::Int64(metadata.voxel_bounds.min_y);
        meta["voxel_bounds"]["min_z"] = Json::Int64(metadata.voxel_bounds.min_z);
        meta["voxel_bounds"]["max_x"] = Json::Int64(metadata.voxel_bounds.max_x);
        meta["voxel_bounds"]["max_y"] = Json::Int64(metadata.voxel_bounds.max_y);
        meta["voxel_bounds"]["max_z"] = Json::Int64(metadata.voxel_bounds.max_z);
    }
    std::string error;
    map_update::JsonFile::writeAtomic(
        (version_dir / "metadata.json").string(), meta, error);

    Json::Value manifest;
    manifest["map_id"] = metadata.map_id;
    manifest["latest_version"] = metadata.version_id;
    manifest["last_update_time"] = metadata.last_update_time;
    manifest["update_count"] = Json::UInt64(metadata.update_count);
    Json::Value version;
    version["version_id"] = metadata.version_id;
    version["type"] = "initial";
    version["storage_mode"] = metadata.storage_mode;
    if (metadata.storage_mode == "tiled") {
        for (int i = 0; i < tile_count; ++i) {
            Json::Value tile;
            tile["tile_key"].append(i);
            tile["tile_key"].append(0);
            tile["path"] = "tiles/tile_" + std::to_string(i) + "_0.vdb";
            tile["grid_name"] = metadata.grid_name;
            version["tiles"].append(tile);
        }
    } else {
        Json::Value file;
        file["path"] = "map_init.vdb";
        file["grid_name"] = metadata.grid_name;
        version["vdb_files"].append(file);
    }
    version["metadata"] = "metadata.json";
    manifest["versions"].append(version);
    map_update::JsonFile::writeAtomic(
        (version_dir / "manifest.json").string(), manifest, error);
}

inline void writeText(const std::filesystem::path& path, const std::string& text) {
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }
    std::ofstream out(path);
    out << text;
}

} // namespace query_test_helpers
