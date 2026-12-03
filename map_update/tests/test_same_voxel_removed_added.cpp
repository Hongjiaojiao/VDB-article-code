#include "TestHelpers.h"

#include "map_update/service/MapUpdateService.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("same_voxel_removed_added");
    auto metadata = test_helpers::metadata();
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    test_helpers::writeVersionJson(version_dir, metadata);

    map_update::VDBPointRecord existing;
    existing.voxel_coord = {1, 1, 1};
    existing.time_begin = 100;
    assert(test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb", {existing}, metadata));

    const auto added = root / "added.ply";
    const auto removed = root / "removed.ply";
    test_helpers::writeAsciiPly(added, {{{"0.11", "0.11", "0.11"}}});
    test_helpers::writeAsciiPly(removed, {{{"0.11", "0.11", "0.11"}}});

    map_update::MapUpdateConfig config;
    config.map_id = metadata.map_id;
    config.version_id = metadata.version_id;
    config.vdb_database_root = root.string();
    config.added_points_path = added.string();
    config.removed_points_path = removed.string();
    config.input_format = "auto";
    config.update_time_mode = "manual";
    config.update_time = 200;

    map_update::MapUpdateService service(config);
    assert(service.run());
    assert(service.report().input.overlap_added_removed_voxels == 1);
    assert(service.report().input.added_valid_voxels == 0);
    assert(service.report().input.removed_valid_voxels == 0);
    assert(service.report().result.closed_records == 0);
    assert(service.report().result.added_records == 0);
    assert(service.report().affected_tile_count == 0);

    map_update::VDBPointExtractor extractor;
    const auto records = extractor.extractRecords(
        (version_dir / "tiles/tile_0_0.vdb").string(), metadata.grid_name);
    assert(extractor.lastError().empty());
    assert(records.size() == 1);
    assert(records.front().voxel_coord == openvdb::Coord(1, 1, 1));
    assert(records.front().time_begin == 100);
    assert(std::isinf(records.front().time_end));
}
