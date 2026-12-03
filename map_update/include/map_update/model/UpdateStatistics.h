#pragma once

#include "map_update/model/UpdateVoxelSet.h"

#include <cstdint>
#include <string>
#include <vector>

namespace map_update {

struct UpdateStatistics {
    uint64_t closed_records{0};
    uint64_t added_records{0};
    uint64_t removed_no_history_points{0};
    uint64_t removed_latest_not_active_points{0};
    uint64_t removed_time_conflict_points{0};
    uint64_t added_active_latest_exists_points{0};
    uint64_t added_time_conflict_points{0};
    uint64_t p_non_zero_records{0};
    uint64_t history_order_error_voxels{0};
    uint64_t history_validation_failed_voxels{0};
    uint64_t affected_leaf_count{0};
    uint64_t rebuilt_leaf_count{0};
    uint64_t leaf_input_records{0};
    uint64_t leaf_output_records{0};
    uint64_t full_tile_input_records{0};
    uint64_t full_tile_output_records{0};
    uint64_t remove_fast_scanned_records{0};
    uint64_t rewritten_vdb_files{0};
    uint64_t failed_tiles{0};
    double vdb_read_seconds{0.0};
    double vdb_write_seconds{0.0};
    double leaf_extract_seconds{0.0};
    double leaf_sort_validate_seconds{0.0};
    double leaf_state_update_seconds{0.0};
    double leaf_rebuild_seconds{0.0};
    double full_tile_extract_seconds{0.0};
    double full_tile_rebuild_seconds{0.0};
    double remove_fast_scan_seconds{0.0};
    double remove_fast_write_attributes_seconds{0.0};
    std::vector<std::string> rewritten_vdb_paths;

    void merge(const UpdateStatistics& other);
};

struct UpdateTiming {
    double metadata_and_setup_seconds{0.0};
    double point_collection_seconds{0.0};
    double vdb_update_seconds{0.0};
    double pre_report_total_seconds{0.0};
};

struct UpdateReport {
    std::string status{"failed"};
    std::string map_id;
    std::string version_id;
    std::string storage_mode;
    double update_time{0.0};
    std::string added_points_file;
    std::string removed_points_file;
    std::vector<std::string> added_points_files;
    std::vector<std::string> removed_points_files;
    std::string out_of_range_policy{"ignore_and_report"};
    bool compression_enabled{true};
    bool backup_before_overwrite{true};
    UpdateVoxelSet input;
    UpdateStatistics result;
    uint64_t added_tile_queue_count{0};
    uint64_t removed_tile_queue_count{0};
    uint64_t affected_tile_count{0};
    UpdateTiming timing;
};

} // namespace map_update
