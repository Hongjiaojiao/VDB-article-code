#include "TestHelpers.h"

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/service/MapUpdateService.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>
#include <fstream>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("report_write_failure_rollback");
    auto metadata = test_helpers::metadata();
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    test_helpers::writeVersionJson(version_dir, metadata);

    map_update::VDBPointRecord initial;
    initial.voxel_coord = {1, 1, 1};
    initial.time_begin = 100;
    assert(test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb", {initial}, metadata));

    const auto added = root / "added.ply";
    const auto removed = root / "removed.ply";
    test_helpers::writeAsciiPly(
        added, {{{"0.21", "0.21", "0.11"}}});
    test_helpers::writeAsciiPly(
        removed, {{{"0.11", "0.11", "0.11"}}});

    // 让 update_reports 位置成为普通文件，触发 report 写入失败。
    {
        std::ofstream blocker(version_dir / "update_reports");
        blocker << "not a directory";
    }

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
    assert(!std::filesystem::exists(
        (version_dir / "tiles/tile_0_0.vdb.bak").string()));
}
