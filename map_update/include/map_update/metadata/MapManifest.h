#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"
#include "initial_vdb_builder/spatial/TileKey2DHash.h"
#include "map_update/metadata/MapMetadata.h"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace map_update {

struct ManifestTileInfo {
    initial_vdb_builder::TileKey2D tile_key;
    std::string relative_path;
    std::string grid_name;
};

struct MapManifest {
    std::string map_id;
    std::string latest_version;
    std::string storage_mode;
    std::vector<ManifestTileInfo> tiles;
    std::string single_vdb_relative_path;
    double last_update_time{0.0};
    uint64_t update_count{0};
    std::vector<UpdateHistoryEntry> update_history;

    void rebuildTileIndex();
    bool containsTile(const initial_vdb_builder::TileKey2D& key) const;
    std::string getTileRelativePath(
        const initial_vdb_builder::TileKey2D& key) const;

private:
    std::unordered_map<
        initial_vdb_builder::TileKey2D, std::size_t,
        initial_vdb_builder::TileKey2DHash> tile_index_by_key_;
};

} // namespace map_update
