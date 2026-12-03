#include "TestHelpers.h"

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/service/MapUpdateService.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>
#include <fstream>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("tiled_update_rollback");
    auto metadata = test_helpers::metadata();
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    test_helpers::writeVersionJson(version_dir, metadata);

    Json::Value manifest;
    std::string error;
    assert(map_update::JsonFile::read(
        (version_dir / "manifest.json").string(), manifest, error));
    Json::Value second_tile;
    second_tile["tile_key"].append(1);
    second_tile["tile_key"].append(0);
    second_tile["path"] = "tiles/tile_1_0.vdb";
    second_tile["grid_name"] = metadata.grid_name;
    manifest["versions"][0]["tiles"].append(second_tile);
    assert(map_update::JsonFile::writeAtomic(
        (version_dir / "manifest.json").string(), manifest, error));

    map_update::VDBPointRecord first;
    first.voxel_coord = {1, 1, 1};
    first.time_begin = 100;
    assert(test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb", {first}, metadata));

    // 第二个 tile 登记在 manifest 中，但文件不是合法 VDB，用于触发第二步失败。
    {
        std::ofstream broken(version_dir / "tiles/tile_1_0.vdb");
        broken << "not a vdb";
    }

    const auto added = root / "added.ply";
    const auto removed = root / "removed.ply";
    test_helpers::writeAsciiPly(
        added, {{{"0.11", "0.11", "0.11"}},
                {{"1.11", "0.11", "0.11"}}});
    test_helpers::writeAsciiPly(
        removed, {{{"0.11", "0.11", "0.11"}}});

    map_update::MapUpdateConfig config;
    config.map_id = metadata.map_id;
    config.version_id = metadata.version_id;
    config.vdb_database_root = root.string();
    config.added_points_path = added.string();
    config.removed_points_path = removed.string();
    config.input_format = "auto";
    config.update_time_mode = "manual";
    config.update_time = 200;
    config.backup_before_overwrite = false;

    map_update::MapUpdateService service(config);
    assert(!service.run());

    map_update::VDBPointExtractor extractor;
    auto records = extractor.extractRecords(
        (version_dir / "tiles/tile_0_0.vdb").string(), metadata.grid_name);
    assert(extractor.lastError().empty());
    assert(records.size() == 1);
    assert(records[0].voxel_coord == openvdb::Coord(1, 1, 1));
    assert(records[0].time_begin == 100);
    assert(std::isinf(records[0].time_end));
}
