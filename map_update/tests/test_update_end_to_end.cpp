#include "TestHelpers.h"

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/service/MapUpdateService.h"
#include "map_update/service/UpdateResultInspector.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>
#include <cmath>

int main() {
    openvdb::initialize();
    const auto root = test_helpers::tempDir("end_to_end");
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
    test_helpers::writeBinaryPlyRgb(
        added, {{{0.21f, 0.21f, 0.11f}}}, {{{12, 34, 56}}});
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
    config.backup_before_overwrite = true;
    map_update::MapUpdateService service(config);
    assert(service.run());
    assert(service.report().result.closed_records == 1);
    assert(service.report().result.added_records == 1);

    map_update::VDBPointExtractor extractor;
    auto records = extractor.extractRecords(
        (version_dir / "tiles/tile_0_0.vdb").string(), "points");
    assert(records.size() == 2);
    std::size_t active = 0;
    std::vector<double> voxel_one_times;
    for (const auto& record : records) {
        if (std::isinf(record.time_end)) {
            ++active;
            assert(record.rgb_r == 12);
            assert(record.rgb_g == 34);
            assert(record.rgb_b == 56);
        }
        if (record.voxel_coord == openvdb::Coord(1, 1, 1)) {
            voxel_one_times.push_back(record.time_begin);
        }
    }
    assert(active == 1);
    assert(voxel_one_times.size() == 1);
    assert(voxel_one_times[0] == 100);

    Json::Value manifest;
    std::string error;
    assert(map_update::JsonFile::read(
        (version_dir / "manifest.json").string(), manifest, error));
    assert(manifest["versions"][0]["tiles"].size() == 1);
    assert(manifest["update_count"].asUInt64() == 1);
    const auto inspection = map_update::UpdateResultInspector().inspect(
        version_dir.string());
    assert(inspection.passed);
    assert(inspection.checked_vdb_files == 1);
    assert(inspection.checked_leaf_nodes >= 1);
    assert(inspection.checked_voxels == 2);
    assert(inspection.point_records == 2);
    assert(inspection.active_records == 1);
    assert(inspection.historical_records == 1);
    assert(inspection.voxels_with_history == 1);
    assert(inspection.active_uniqueness_violations == 0);
    assert(inspection.interval_overlap_violations == 0);

    Json::Value updated_metadata;
    assert(map_update::JsonFile::read(
        (version_dir / "metadata.json").string(), updated_metadata, error));
    const auto report_relative =
        updated_metadata["last_update_report"].asString();
    assert(!report_relative.empty());
    Json::Value update_report;
    assert(map_update::JsonFile::read(
        (version_dir / report_relative).string(), update_report, error));
    assert(update_report["schema_version"].asString() == "map_update_report_v2");
    assert(update_report["update_result"]["affected_leaf_count"].asUInt64() >= 1);
    assert(update_report["update_result"]["rebuilt_leaf_count"].asUInt64() >= 1);
    assert(update_report["update_result"]["leaf_input_records"].asUInt64() >= 1);
    assert(update_report["update_result"]["leaf_output_records"].asUInt64() >= 1);
    assert(update_report["update_result"]["rewritten_vdb_file_paths"].size() == 1);
    assert(update_report["update_result"]["updated_tile_files"].size() == 1);
    assert(update_report["update_result"]["updated_tile_files"][0].asString() ==
        "tile_0_0.vdb");
    assert(update_report["input"]["overlap_added_removed_voxels"].asUInt64() == 0);
    assert(update_report["history_rule"].isMember(
        "same_update_added_removed_overlap_rule"));
    assert(update_report["timing"].isMember("vdb_read_seconds"));
    assert(update_report["timing"].isMember("vdb_write_seconds"));
    assert(update_report["timing"].isMember("leaf_extract_seconds"));
    assert(update_report["timing"].isMember("leaf_state_update_seconds"));
    assert(update_report["timing"].isMember("leaf_rebuild_seconds"));
    assert(update_report["quantitative_analysis"].isMember(
        "seconds_per_rewritten_vdb_file"));
    assert(update_report["quantitative_analysis"].isMember(
        "leaf_records_per_second"));
    assert(update_report["application_statistics"]["remove_application_rate"]
        .isMember("numerator"));
    assert(update_report["application_statistics"]["add_application_rate"]
        .isMember("denominator"));
    assert(update_report["locality_statistics"]["rewritten_vdb_files"].asUInt64() == 1);
    assert(update_report["resource_statistics"]["peak_rss_mb"].asDouble() > 0.0);
}
