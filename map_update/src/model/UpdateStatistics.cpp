// 更新统计合并：
// 将单个 tile/单个 VDB 文件的处理结果累加到整次地图更新统计中，
// 包括成功关闭/新增记录、各类忽略原因、历史校验异常和文件重写结果。

#include "map_update/model/UpdateStatistics.h"

namespace map_update {

void UpdateStatistics::merge(const UpdateStatistics& o) {
    closed_records += o.closed_records;
    added_records += o.added_records;
    removed_no_history_points += o.removed_no_history_points;
    removed_latest_not_active_points += o.removed_latest_not_active_points;
    removed_time_conflict_points += o.removed_time_conflict_points;
    added_active_latest_exists_points += o.added_active_latest_exists_points;
    added_time_conflict_points += o.added_time_conflict_points;
    p_non_zero_records += o.p_non_zero_records;
    history_order_error_voxels += o.history_order_error_voxels;
    history_validation_failed_voxels += o.history_validation_failed_voxels;
    affected_leaf_count += o.affected_leaf_count;
    rebuilt_leaf_count += o.rebuilt_leaf_count;
    leaf_input_records += o.leaf_input_records;
    leaf_output_records += o.leaf_output_records;
    full_tile_input_records += o.full_tile_input_records;
    full_tile_output_records += o.full_tile_output_records;
    remove_fast_scanned_records += o.remove_fast_scanned_records;
    rewritten_vdb_files += o.rewritten_vdb_files;
    failed_tiles += o.failed_tiles;
    vdb_read_seconds += o.vdb_read_seconds;
    vdb_write_seconds += o.vdb_write_seconds;
    leaf_extract_seconds += o.leaf_extract_seconds;
    leaf_sort_validate_seconds += o.leaf_sort_validate_seconds;
    leaf_state_update_seconds += o.leaf_state_update_seconds;
    leaf_rebuild_seconds += o.leaf_rebuild_seconds;
    full_tile_extract_seconds += o.full_tile_extract_seconds;
    full_tile_rebuild_seconds += o.full_tile_rebuild_seconds;
    remove_fast_scan_seconds += o.remove_fast_scan_seconds;
    remove_fast_write_attributes_seconds += o.remove_fast_write_attributes_seconds;
    rewritten_vdb_paths.insert(
        rewritten_vdb_paths.end(),
        o.rewritten_vdb_paths.begin(), o.rewritten_vdb_paths.end());
}

} // namespace map_update
