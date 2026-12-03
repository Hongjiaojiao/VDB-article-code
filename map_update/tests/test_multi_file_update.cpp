#include "TestHelpers.h"

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/service/MapUpdateService.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("multi_file_update");
    auto metadata = test_helpers::metadata();
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    test_helpers::writeVersionJson(version_dir, metadata);

    map_update::VDBPointRecord a;
    a.voxel_coord = {1, 1, 1};
    a.time_begin = 100;
    map_update::VDBPointRecord b;
    b.voxel_coord = {2, 2, 2};
    b.time_begin = 100;
    assert(test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb", {a, b}, metadata));

    const auto added_1 = root / "added_1.ply";
    const auto added_2 = root / "added_2.ply";
    const auto removed_1 = root / "removed_1.ply";
    const auto removed_2 = root / "removed_2.ply";
    test_helpers::writeAsciiPly(
        added_1, {{{"0.31", "0.31", "0.11"}}});
    test_helpers::writeAsciiPly(
        added_2, {{{"0.31", "0.31", "0.11"}},
                  {{"0.41", "0.41", "0.11"}}});
    test_helpers::writeAsciiPly(
        removed_1, {{{"0.11", "0.11", "0.11"}}});
    test_helpers::writeAsciiPly(
        removed_2, {{{"0.21", "0.21", "0.21"}}});

    map_update::MapUpdateConfig config;
    config.map_id = metadata.map_id;
    config.version_id = metadata.version_id;
    config.vdb_database_root = root.string();
    config.added_points_paths = {added_1.string(), added_2.string()};
    config.removed_points_paths = {removed_1.string(), removed_2.string()};
    config.input_format = "auto";
    config.update_time_mode = "manual";
    config.update_time = 200;
    config.backup_before_overwrite = true;

    map_update::MapUpdateService service(config);
    assert(service.run());
    assert(service.report().input.added_input_points == 3);
    assert(service.report().input.added_duplicate_voxels == 1);
    assert(service.report().input.added_valid_voxels == 2);
    assert(service.report().input.removed_input_points == 2);
    assert(service.report().input.removed_valid_voxels == 2);
    assert(service.report().result.closed_records == 2);
    assert(service.report().result.added_records == 2);
    assert(service.report().added_points_files.size() == 2);
    assert(service.report().removed_points_files.size() == 2);

    map_update::VDBPointExtractor extractor;
    auto records = extractor.extractRecords(
        (version_dir / "tiles/tile_0_0.vdb").string(), metadata.grid_name);
    assert(extractor.lastError().empty());
    assert(records.size() == 4);

    std::size_t active = 0;
    bool first_closed = false;
    bool second_closed = false;
    bool added_three = false;
    bool added_four = false;
    for (const auto& record : records) {
        if (std::isinf(record.time_end)) ++active;
        if (record.voxel_coord == openvdb::Coord(1, 1, 1)) {
            first_closed = record.time_begin == 100 && record.time_end == 200;
        }
        if (record.voxel_coord == openvdb::Coord(2, 2, 2)) {
            second_closed = record.time_begin == 100 && record.time_end == 200;
        }
        if (record.voxel_coord == openvdb::Coord(3, 3, 1)) {
            added_three = record.time_begin == 200 && std::isinf(record.time_end);
        }
        if (record.voxel_coord == openvdb::Coord(4, 4, 1)) {
            added_four = record.time_begin == 200 && std::isinf(record.time_end);
        }
    }
    assert(active == 2);
    assert(first_closed);
    assert(second_closed);
    assert(added_three);
    assert(added_four);

    Json::Value metadata_json;
    std::string error;
    assert(map_update::JsonFile::read(
        (version_dir / "metadata.json").string(), metadata_json, error));
    Json::Value report_json;
    assert(map_update::JsonFile::read(
        (version_dir / metadata_json["last_update_report"].asString()).string(),
        report_json, error));
    assert(report_json["input"]["added_file_count"].asUInt64() == 2);
    assert(report_json["input"]["removed_file_count"].asUInt64() == 2);
    assert(report_json["input"]["added_points_files"].size() == 2);
    assert(report_json["input"]["removed_points_files"].size() == 2);
}
