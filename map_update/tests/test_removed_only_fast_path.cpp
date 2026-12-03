#include "TestHelpers.h"

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/service/MapUpdateService.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("removed_only_fast_path");
    auto metadata = test_helpers::metadata();
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    test_helpers::writeVersionJson(version_dir, metadata);

    map_update::VDBPointRecord active;
    active.voxel_coord = {1, 1, 1};
    active.time_begin = 100;
    map_update::VDBPointRecord inactive;
    inactive.voxel_coord = {2, 2, 2};
    inactive.time_begin = 50;
    inactive.time_end = 90;
    map_update::VDBPointRecord untouched_other_leaf;
    untouched_other_leaf.voxel_coord = {8, 0, 0};
    untouched_other_leaf.time_begin = 80;
    assert(test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb",
        {active, inactive, untouched_other_leaf}, metadata));

    const auto added = root / "added_empty.ply";
    const auto removed = root / "removed.ply";
    test_helpers::writeAsciiPly(added, {});
    test_helpers::writeAsciiPly(
        removed, {{{"0.11", "0.11", "0.11"}},
                  {{"0.21", "0.21", "0.21"}},
                  {{"0.31", "0.31", "0.31"}}});

    map_update::MapUpdateConfig config;
    config.map_id = metadata.map_id;
    config.version_id = metadata.version_id;
    config.vdb_database_root = root.string();
    config.added_points_path = added.string();
    config.removed_points_path = removed.string();
    config.input_format = "auto";
    config.update_time_mode = "manual";
    config.update_time = 200;
    config.backup_before_overwrite = true;

    map_update::MapUpdateService service(config);
    assert(service.run());
    assert(service.report().result.closed_records == 1);
    assert(service.report().result.added_records == 0);
    assert(service.report().result.removed_latest_not_active_points == 1);
    assert(service.report().result.removed_no_history_points == 1);
    assert(service.report().result.affected_leaf_count == 1);
    assert(service.report().result.remove_fast_scanned_records == 2);
    assert(service.report().result.rewritten_vdb_files == 1);

    map_update::VDBPointExtractor extractor;
    const auto records = extractor.extractRecords(
        (version_dir / "tiles/tile_0_0.vdb").string(), "points");
    assert(records.size() == 3);
    bool active_closed = false;
    bool inactive_preserved = false;
    bool untouched_preserved = false;
    for (const auto& record : records) {
        if (record.voxel_coord == openvdb::Coord(1, 1, 1)) {
            active_closed = record.time_begin == 100 && record.time_end == 200;
        }
        if (record.voxel_coord == openvdb::Coord(2, 2, 2)) {
            inactive_preserved = record.time_begin == 50 && record.time_end == 90;
        }
        if (record.voxel_coord == openvdb::Coord(8, 0, 0)) {
            untouched_preserved =
                record.time_begin == 80 && std::isinf(record.time_end);
        }
    }
    assert(active_closed);
    assert(inactive_preserved);
    assert(untouched_preserved);
}
