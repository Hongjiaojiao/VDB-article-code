#include "TestQueryHelpers.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "vdb_query/native/VDBNativePointQueryReader.h"

#include <cassert>
#include <limits>

int main() {
    openvdb::initialize();
    const auto dir = query_test_helpers::tempDir("native_reader");
    const auto metadata = query_test_helpers::metadata();
    const auto vdb_path = dir / "tile.vdb";

    map_update::VDBPointRecord active;
    active.voxel_coord = {1, 1, 1};
    active.time_begin = 100.0;
    active.time_end = std::numeric_limits<double>::infinity();
    active.rgb_r = 10; active.rgb_g = 20; active.rgb_b = 30;
    map_update::VDBPointRecord expired;
    expired.voxel_coord = {2, 2, 2};
    expired.time_begin = 100.0;
    expired.time_end = 150.0;
    expired.rgb_r = 40; expired.rgb_g = 50; expired.rgb_b = 60;
    map_update::VDBPointRecord added;
    added.voxel_coord = {3, 3, 3};
    added.time_begin = 180.0;
    added.time_end = std::numeric_limits<double>::infinity();
    added.rgb_r = 70; added.rgb_g = 80; added.rgb_b = 90;
    assert(query_test_helpers::writeVDB(
        vdb_path, {active, expired, added}, metadata));

    initial_vdb_builder::CoordinateTransform transform(0, 0, 0, 1.0);
    vdb_query::VDBNativePointQueryReader reader;

    vdb_query::QueryTime current;
    current.mode = vdb_query::QueryTimeMode::CurrentActive;
    auto result = reader.queryFile(
        vdb_path.string(), current, metadata, transform,
        std::nullopt, std::nullopt);
    assert(result.ok);
    assert(result.statistics.spatial_candidate_records == 3);
    assert(result.statistics.time_tested_records == 3);
    assert(result.statistics.time_valid_records == 2);
    assert(result.points.size() == 2);

    vdb_query::QueryTime at120;
    at120.mode = vdb_query::QueryTimeMode::ExactTimestamp;
    at120.timestamp = 120.0;
    result = reader.queryFile(
        vdb_path.string(), at120, metadata, transform,
        std::nullopt, std::nullopt);
    assert(result.ok);
    assert(result.points.size() == 2);

    vdb_query::QueryTime at200;
    at200.mode = vdb_query::QueryTimeMode::ExactTimestamp;
    at200.timestamp = 200.0;
    result = reader.queryFile(
        vdb_path.string(), at200, metadata, transform,
        std::nullopt, std::nullopt);
    assert(result.ok);
    assert(result.points.size() == 2);

    vdb_query::QueryTime window_added;
    window_added.mode = vdb_query::QueryTimeMode::ChangeWindowAdded;
    window_added.window_start_timestamp = 120.0;
    window_added.window_end_timestamp = 200.0;
    result = reader.queryFile(
        vdb_path.string(), window_added, metadata, transform,
        std::nullopt, std::nullopt);
    assert(result.ok);
    assert(result.statistics.time_tested_records == 3);
    assert(result.statistics.time_valid_records == 1);
    assert(result.points.size() == 1);
    assert(result.points[0].rgb_r == 70 && result.points[0].rgb_g == 80 &&
           result.points[0].rgb_b == 90);

    vdb_query::QueryTime window_removed = window_added;
    window_removed.mode = vdb_query::QueryTimeMode::ChangeWindowRemoved;
    result = reader.queryFile(
        vdb_path.string(), window_removed, metadata, transform,
        std::nullopt, std::nullopt);
    assert(result.ok);
    assert(result.statistics.time_tested_records == 3);
    assert(result.statistics.time_valid_records == 1);
    assert(result.points.size() == 1);
    assert(result.points[0].rgb_r == 40 && result.points[0].rgb_g == 50 &&
           result.points[0].rgb_b == 60);
}
