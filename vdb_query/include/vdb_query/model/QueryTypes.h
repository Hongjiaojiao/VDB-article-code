#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"

#include <cstdint>
#include <string>
#include <vector>

namespace vdb_query {

enum class QueryType {
    GlobalMap,
    LocalXYRange,
    TileList,
    LocalPriorMap
};

enum class QueryTimeMode {
    CurrentActive,
    ExactTimestamp,
    ChangeWindowAdded,
    ChangeWindowRemoved
};

struct QueryTime {
    QueryTimeMode mode{QueryTimeMode::CurrentActive};
    double timestamp{0.0};
    double window_start_timestamp{0.0};
    double window_end_timestamp{0.0};
};

struct XYRange {
    double min_x{0.0};
    double max_x{0.0};
    double min_y{0.0};
    double max_y{0.0};
    bool enabled{false};
};

struct CircleRange {
    double center_x{0.0};
    double center_y{0.0};
    double radius_meter{100.0};
    bool enabled{false};
};

struct VehiclePose {
    std::string frame_id{"map"};
    std::string source{"manual"};
    double timestamp{0.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double yaw{0.0};
};

struct QueryResultPoint {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    std::uint8_t rgb_r{255};
    std::uint8_t rgb_g{255};
    std::uint8_t rgb_b{255};
};

struct QueryTiming {
    double overall_query_seconds{0.0};
    double metadata_load_seconds{0.0};
    double manifest_load_seconds{0.0};
    double planning_seconds{0.0};
    // 保留旧报告字段；单遍流式导出时固定为 0。
    double count_pass_seconds{0.0};
    // streaming=true 时，单遍扫描并逐点写 PLY；该时间包含扫描和写盘。
    double streaming_write_pass_seconds{0.0};
    double vdb_open_seconds{0.0};
    double native_traversal_seconds{0.0};
    double spatial_candidate_seconds{0.0};
    double time_filter_seconds{0.0};
    double result_collect_seconds{0.0};
    double binary_ply_write_seconds{0.0};
    double report_write_seconds{0.0};
};

struct QueryStatistics {
    uint64_t total_manifest_tile_count{0};
    uint64_t selected_tile_count{0};
    uint64_t scanned_vdb_files{0};
    uint64_t scanned_tiles{0};
    uint64_t scanned_leaf_nodes{0};
    uint64_t spatial_candidate_leaf_nodes{0};
    uint64_t spatial_candidate_voxels{0};
    uint64_t spatial_candidate_records{0};
    uint64_t time_tested_records{0};
    uint64_t time_valid_records{0};
    uint64_t candidate_voxels_with_valid_record{0};
    uint64_t candidate_voxels_without_valid_record{0};
    uint64_t multiple_valid_record_voxels{0};
    uint64_t output_points{0};
    // buffered 模式为全量结果 vector 峰值；streaming 模式为单 leaf/batch 峰值。
    uint64_t peak_buffer_points{0};
    uint64_t invalid_tile_keys{0};
    uint64_t skipped_missing_tiles{0};
    bool streaming_output_enabled{false};
    std::string query_time_mode{"current_active"};
    double query_time_timestamp{0.0};
    double window_start_timestamp{0.0};
    double window_end_timestamp{0.0};
    QueryTiming timing;
};

struct QueryResult {
    bool ok{false};
    std::string message;
    std::vector<QueryResultPoint> points;
    QueryStatistics statistics;
};

struct TileQueryTask {
    initial_vdb_builder::TileKey2D tile_key;
    std::string vdb_path;
};

} // namespace vdb_query
