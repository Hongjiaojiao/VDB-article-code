// 更新报告写入器：
// 将输入收集统计、tile 队列规模、状态更新结果、历史规则、P 规则、
// 属性压缩和覆盖策略序列化为 update_reports/update_<time>.json。

#include "map_update/storage/UpdateReportWriter.h"

#include "map_update/metadata/JsonFile.h"

#include <filesystem>
#include <sys/resource.h>

namespace map_update {
namespace {

double ratio(uint64_t numerator, uint64_t denominator) {
    return denominator == 0
        ? 0.0
        : static_cast<double>(numerator) / static_cast<double>(denominator);
}

Json::Value ratioObject(uint64_t numerator, uint64_t denominator) {
    Json::Value value;
    value["numerator"] = Json::UInt64(numerator);
    value["denominator"] = Json::UInt64(denominator);
    value["value"] = ratio(numerator, denominator);
    return value;
}

double peakRssMb() {
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) return 0.0;
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
}

double rate(uint64_t count, double seconds) {
    return seconds <= 0.0 ? 0.0 : static_cast<double>(count) / seconds;
}

double averageSeconds(double seconds, uint64_t count) {
    return count == 0 ? 0.0 : seconds / static_cast<double>(count);
}

Json::Value stringArray(const std::vector<std::string>& values) {
    Json::Value array(Json::arrayValue);
    for (const auto& value : values) array.append(value);
    return array;
}

Json::Value fileNameArray(const std::vector<std::string>& paths) {
    Json::Value array(Json::arrayValue);
    for (const auto& path : paths) {
        array.append(std::filesystem::path(path).filename().string());
    }
    return array;
}

} // namespace

bool UpdateReportWriter::write(
    const std::string& path, const UpdateReport& r) {
    Json::Value root;
    root["schema_version"] = "map_update_report_v2";
    root["status"] = r.status;
    root["map_id"] = r.map_id;
    root["version_id"] = r.version_id;
    root["storage_mode"] = r.storage_mode;
    root["update_time"] = r.update_time;
    root["coordinate_rule"]["transform_source"] = "initial metadata.json";
    root["coordinate_rule"]["reuse_initial_coordinate_transform"] = true;
    root["coordinate_rule"]["reuse_initial_tile_partitioner"] = true;
    root["coordinate_rule"]["origin_semantic"] =
        "world_position_of_index_0_center";
    root["coordinate_rule"]["voxel_index_rule"] =
        "nearest_integer_center";
    root["coordinate_rule"]["p_rule"] = "constant_zero";
    root["coordinate_rule"]["mapping"] =
        "world=initial_transform.indexToWorld(voxel_coord+P)";
    root["range_check"]["rule"] =
        "update_points_must_inside_existing_vdb_extent";
    root["range_check"]["out_of_range_policy"] = r.out_of_range_policy;
    root["range_check"]["allow_new_tile_creation"] = false;

    // 输入部分记录读取、过滤和体素去重阶段的完整数量闭环。
    auto& input = root["input"];
    input["added_points_file"] = r.added_points_file;
    input["removed_points_file"] = r.removed_points_file;
    input["added_points_files"] = stringArray(r.added_points_files);
    input["removed_points_files"] = stringArray(r.removed_points_files);
    input["added_file_count"] =
        Json::UInt64(r.added_points_files.size());
    input["removed_file_count"] =
        Json::UInt64(r.removed_points_files.size());
    input["added_input_points"] = Json::UInt64(r.input.added_input_points);
    input["removed_input_points"] = Json::UInt64(r.input.removed_input_points);
    input["added_invalid_points"] = Json::UInt64(r.input.added_invalid_points);
    input["removed_invalid_points"] = Json::UInt64(r.input.removed_invalid_points);
    input["added_out_of_range_points"] =
        Json::UInt64(r.input.added_out_of_range_points);
    input["removed_out_of_range_points"] =
        Json::UInt64(r.input.removed_out_of_range_points);
    input["added_duplicate_voxels"] =
        Json::UInt64(r.input.added_duplicate_voxels);
    input["removed_duplicate_voxels"] =
        Json::UInt64(r.input.removed_duplicate_voxels);
    input["added_valid_voxels"] = Json::UInt64(r.input.added_valid_voxels);
    input["removed_valid_voxels"] = Json::UInt64(r.input.removed_valid_voxels);
    input["overlap_added_removed_voxels"] =
        Json::UInt64(r.input.overlap_added_removed_voxels);

    root["tile_queue"]["added_tile_queue_count"] =
        Json::UInt64(r.added_tile_queue_count);
    root["tile_queue"]["removed_tile_queue_count"] =
        Json::UInt64(r.removed_tile_queue_count);
    root["tile_queue"]["affected_tile_count"] =
        Json::UInt64(r.affected_tile_count);

    // 结果部分记录真正改变历史链的数量及所有被忽略/失败原因。
    const auto& s = r.result;
    auto& result = root["update_result"];
    result["closed_records"] = Json::UInt64(s.closed_records);
    result["added_records"] = Json::UInt64(s.added_records);
    result["removed_no_history_points"] =
        Json::UInt64(s.removed_no_history_points);
    result["removed_latest_not_active_points"] =
        Json::UInt64(s.removed_latest_not_active_points);
    result["removed_time_conflict_points"] =
        Json::UInt64(s.removed_time_conflict_points);
    result["added_active_latest_exists_points"] =
        Json::UInt64(s.added_active_latest_exists_points);
    result["added_time_conflict_points"] =
        Json::UInt64(s.added_time_conflict_points);
    result["p_non_zero_records"] = Json::UInt64(s.p_non_zero_records);
    result["history_order_error_voxels"] =
        Json::UInt64(s.history_order_error_voxels);
    result["history_validation_failed_voxels"] =
        Json::UInt64(s.history_validation_failed_voxels);
    result["affected_leaf_count"] = Json::UInt64(s.affected_leaf_count);
    result["rebuilt_leaf_count"] = Json::UInt64(s.rebuilt_leaf_count);
    result["leaf_input_records"] = Json::UInt64(s.leaf_input_records);
    result["leaf_output_records"] = Json::UInt64(s.leaf_output_records);
    result["full_tile_input_records"] =
        Json::UInt64(s.full_tile_input_records);
    result["full_tile_output_records"] =
        Json::UInt64(s.full_tile_output_records);
    result["remove_fast_scanned_records"] =
        Json::UInt64(s.remove_fast_scanned_records);
    result["rewritten_vdb_files"] = Json::UInt64(s.rewritten_vdb_files);
    result["rewritten_vdb_file_paths"] =
        stringArray(s.rewritten_vdb_paths);
    result["updated_tile_files"] =
        fileNameArray(s.rewritten_vdb_paths);
    result["failed_tiles"] = Json::UInt64(s.failed_tiles);

    root["history_rule"]["voxel_history_order"] = "ascending_by_time_begin";
    root["history_rule"]["latest_record_definition"] =
        "last_record_after_time_sort";
    root["history_rule"]["removed_rule"] =
        "remove_only_latest_record_with_infinite_time_end";
    root["history_rule"]["added_rule"] =
        "add_after_removed_only_when_latest_record_is_finite_or_absent";
    root["history_rule"]["same_update_added_removed_overlap_rule"] =
        "drop_from_both_inputs_before_vdb_update";
    root["history_rule"]["max_active_record_per_voxel"] = 1;
    root["p_rule"]["p_offset"] = Json::arrayValue;
    root["p_rule"]["p_offset"].append(0);
    root["p_rule"]["p_offset"].append(0);
    root["p_rule"]["p_offset"].append(0);
    root["p_rule"]["all_history_points_p_zero"] = s.p_non_zero_records == 0;
    root["attribute_compression"]["enabled"] = r.compression_enabled;
    root["attribute_compression"]["p_constant_zero"] = true;
    root["attribute_compression"]["rgb_per_record"] = true;
    root["attribute_compression"]["missing_input_rgb_default_white"] = true;
    root["attribute_compression"]["rgb_collapsed_only_when_uniform"] = true;
    root["overwrite"]["overwrite_original"] = true;
    root["overwrite"]["backup_before_overwrite"] = r.backup_before_overwrite;

    auto& timing = root["timing"];
    timing["metadata_and_setup_seconds"] =
        r.timing.metadata_and_setup_seconds;
    timing["point_collection_seconds"] =
        r.timing.point_collection_seconds;
    timing["vdb_update_seconds"] = r.timing.vdb_update_seconds;
    timing["pre_report_total_seconds"] =
        r.timing.pre_report_total_seconds;
    timing["vdb_read_seconds"] = s.vdb_read_seconds;
    timing["vdb_write_seconds"] = s.vdb_write_seconds;
    timing["leaf_extract_seconds"] = s.leaf_extract_seconds;
    timing["leaf_sort_validate_seconds"] = s.leaf_sort_validate_seconds;
    timing["leaf_state_update_seconds"] = s.leaf_state_update_seconds;
    timing["leaf_rebuild_seconds"] = s.leaf_rebuild_seconds;
    timing["full_tile_extract_seconds"] = s.full_tile_extract_seconds;
    timing["full_tile_rebuild_seconds"] = s.full_tile_rebuild_seconds;
    timing["remove_fast_scan_seconds"] = s.remove_fast_scan_seconds;
    timing["remove_fast_write_attributes_seconds"] =
        s.remove_fast_write_attributes_seconds;

    const uint64_t total_input_points =
        r.input.added_input_points + r.input.removed_input_points;
    const uint64_t total_valid_voxels =
        r.input.added_valid_voxels + r.input.removed_valid_voxels;
    const uint64_t changed_records =
        s.closed_records + s.added_records;
    const uint64_t ignored_removed =
        s.removed_no_history_points +
        s.removed_latest_not_active_points +
        s.removed_time_conflict_points;
    const uint64_t ignored_added =
        s.added_active_latest_exists_points +
        s.added_time_conflict_points;
    auto& analysis = root["quantitative_analysis"];
    analysis["total_input_points"] = Json::UInt64(total_input_points);
    analysis["total_valid_voxels"] = Json::UInt64(total_valid_voxels);
    analysis["overlap_added_removed_voxels"] =
        Json::UInt64(r.input.overlap_added_removed_voxels);
    analysis["changed_records"] = Json::UInt64(changed_records);
    analysis["ignored_removed_voxels"] = Json::UInt64(ignored_removed);
    analysis["ignored_added_voxels"] = Json::UInt64(ignored_added);
    analysis["removed_match_rate"] =
        ratioObject(s.closed_records, r.input.removed_valid_voxels);
    analysis["added_accept_rate"] =
        ratioObject(s.added_records, r.input.added_valid_voxels);
    analysis["input_points_per_second"] =
        rate(total_input_points, r.timing.point_collection_seconds);
    analysis["changed_records_per_second"] =
        rate(changed_records, r.timing.vdb_update_seconds);
    analysis["leaf_input_records_per_leaf"] =
        ratio(s.leaf_input_records, s.affected_leaf_count);
    analysis["leaf_output_records_per_leaf"] =
        ratio(s.leaf_output_records, s.rebuilt_leaf_count);
    analysis["leaf_records_per_second"] =
        rate(s.leaf_input_records + s.leaf_output_records,
             s.leaf_extract_seconds + s.leaf_state_update_seconds +
             s.leaf_rebuild_seconds);
    analysis["remove_fast_scan_records_per_second"] =
        rate(s.remove_fast_scanned_records, s.remove_fast_scan_seconds);
    analysis["seconds_per_rewritten_vdb_file"] =
        averageSeconds(r.timing.vdb_update_seconds, s.rewritten_vdb_files);
    auto& application = root["application_statistics"];
    application["requested_remove_voxels"] =
        Json::UInt64(r.input.removed_valid_voxels);
    application["successful_remove_voxels"] = Json::UInt64(s.closed_records);
    application["remove_application_rate"] =
        ratioObject(s.closed_records, r.input.removed_valid_voxels);
    application["requested_add_voxels"] =
        Json::UInt64(r.input.added_valid_voxels);
    application["successful_add_voxels"] = Json::UInt64(s.added_records);
    application["add_application_rate"] =
        ratioObject(s.added_records, r.input.added_valid_voxels);
    auto& locality = root["locality_statistics"];
    locality["affected_tile_count"] = Json::UInt64(r.affected_tile_count);
    locality["affected_leaf_count"] = Json::UInt64(s.affected_leaf_count);
    locality["rebuilt_leaf_count"] = Json::UInt64(s.rebuilt_leaf_count);
    locality["rewritten_vdb_files"] = Json::UInt64(s.rewritten_vdb_files);
    std::uintmax_t rewritten_resulting_bytes = 0;
    for (const auto& rewritten_path : s.rewritten_vdb_paths) {
        std::error_code ec;
        const auto bytes = std::filesystem::file_size(rewritten_path, ec);
        if (!ec) rewritten_resulting_bytes += bytes;
    }
    root["storage_statistics"]["rewritten_vdb_resulting_bytes"] =
        Json::UInt64(rewritten_resulting_bytes);
    root["storage_statistics"]["byte_metric_semantic"] =
        "resulting_file_size_proxy_not_os_write_bytes";
    root["resource_statistics"]["peak_rss_mb"] = peakRssMb();
    root["resource_statistics"]["peak_rss_source"] = "getrusage_ru_maxrss";
    return JsonFile::writeAtomic(path, root, last_error_);
}

} // namespace map_update
