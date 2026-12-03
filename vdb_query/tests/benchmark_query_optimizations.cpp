#include "TestQueryHelpers.h"

#include "vdb_query/config/VDBQueryConfig.h"
#include "vdb_query/service/VDBQueryService.h"

#include <openvdb/openvdb.h>

#include <cassert>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double elapsedSeconds(const Clock::time_point& start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

struct BenchmarkSummary {
    double best_seconds{std::numeric_limits<double>::infinity()};
    double total_seconds{0.0};
    uint64_t output_points{0};
    uint64_t spatial_candidate_records{0};
};

std::filesystem::path prepareDataset() {
    const auto suffix = std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count());
    const auto root =
        std::filesystem::temp_directory_path() /
        ("vdb_query_perf_eval_" + suffix);
    std::filesystem::create_directories(root);
    auto metadata = query_test_helpers::metadata();
    metadata.tile_size_x_meter = 512.0;
    metadata.tile_size_y_meter = 512.0;
    const auto version_dir =
        root / metadata.map_id / "versions" / metadata.version_id;
    std::filesystem::create_directories(version_dir / "tiles");
    query_test_helpers::writeVersionJson(version_dir, metadata, 1);

    std::vector<map_update::VDBPointRecord> records;
    records.reserve(256 * 256);
    for (int x = 0; x < 256; ++x) {
        for (int y = 0; y < 256; ++y) {
            map_update::VDBPointRecord record;
            record.voxel_coord = {x, y, 0};
            record.time_begin = 100.0;
            record.time_end = std::numeric_limits<double>::infinity();
            records.push_back(record);
        }
    }
    assert(query_test_helpers::writeVDB(
        version_dir / "tiles/tile_0_0.vdb", records, metadata));
    return root;
}

BenchmarkSummary runQuery(
    const std::filesystem::path& root,
    const std::string& name,
    vdb_query::QueryType query_type,
    const vdb_query::XYRange& xy_range,
    bool streaming,
    int iterations) {
    BenchmarkSummary summary;
    for (int i = 0; i < iterations; ++i) {
        vdb_query::VDBQueryConfig config;
        config.map_id = "test_map";
        config.version_id = "v1";
        config.vdb_database_root = root.string();
        config.query_type = query_type;
        config.query_time.mode = vdb_query::QueryTimeMode::CurrentActive;
        config.local_xy = xy_range;
        config.output_path =
            (root / (name + "_" + std::to_string(i) + ".ply")).string();
        config.output_streaming = streaming;
        config.report_path =
            (root / (name + "_" + std::to_string(i) + ".json")).string();

        vdb_query::VDBQueryService service(config);
        const auto start = Clock::now();
        const auto result = service.run();
        const double seconds = elapsedSeconds(start);
        assert(result.ok);
        summary.best_seconds = std::min(summary.best_seconds, seconds);
        summary.total_seconds += seconds;
        summary.output_points = result.statistics.output_points;
        summary.spatial_candidate_records =
            result.statistics.spatial_candidate_records;
    }
    return summary;
}

void printSummary(
    const std::string& name,
    const BenchmarkSummary& summary,
    int iterations) {
    std::cout << name
              << " best_seconds=" << summary.best_seconds
              << " avg_seconds=" << summary.total_seconds / iterations
              << " output_points=" << summary.output_points
              << " spatial_candidate_records=" << summary.spatial_candidate_records
              << '\n';
}

} // namespace

int main() {
    openvdb::initialize();
    const auto root = prepareDataset();
    constexpr int kIterations = 7;

    vdb_query::XYRange global_xy;
    const auto global = runQuery(
        root, "global_buffered", vdb_query::QueryType::GlobalMap,
        global_xy, false, kIterations);

    vdb_query::XYRange local_xy;
    local_xy.enabled = true;
    local_xy.min_x = 0.0;
    local_xy.max_x = 7.0;
    local_xy.min_y = 0.0;
    local_xy.max_y = 7.0;
    const auto local = runQuery(
        root, "local_buffered", vdb_query::QueryType::LocalXYRange,
        local_xy, false, kIterations);

    printSummary("global_current_buffered", global, kIterations);
    printSummary("local_current_buffered", local, kIterations);
    return 0;
}
