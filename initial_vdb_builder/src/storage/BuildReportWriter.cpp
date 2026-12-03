// 构建报告 JSON 写入器：
// 将本次运行的输入信息、点数统计、分块数量、默认属性、耗时和输出目录写入
// build_report.json，用于构建结果审计、性能比较和问题排查。

#include "initial_vdb_builder/storage/BuildReportWriter.h"

#include <filesystem>
#include <fstream>
#include <iomanip>

namespace initial_vdb_builder {
namespace {

std::uintmax_t fileBytes(const std::filesystem::path& path) {
    std::error_code ec;
    const auto bytes = std::filesystem::file_size(path, ec);
    return ec ? 0 : bytes;
}

std::pair<std::size_t, std::uintmax_t> vdbStorage(const std::filesystem::path& dir) {
    std::size_t count = 0;
    std::uintmax_t bytes = 0;
    std::error_code ec;
    if (!std::filesystem::exists(dir, ec)) return {count, bytes};
    for (std::filesystem::recursive_directory_iterator it(dir, ec), end;
         !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file() || it->path().extension() != ".vdb") continue;
        ++count;
        bytes += fileBytes(it->path());
    }
    return {count, bytes};
}

} // namespace

bool BuildReportWriter::write(const std::string& path, const InitVDBConfig& config, const BuildReport& report) const {
    std::ofstream out(path);
    if (!out) return false;
    out << std::setprecision(17);
    const std::filesystem::path output_dir(report.output_dir);
    const auto [vdb_file_count, vdb_total_bytes] = vdbStorage(output_dir);
    const std::size_t finite_points = report.input_points - report.invalid_points;
    const double deduplication_ratio = finite_points == 0
        ? 0.0
        : static_cast<double>(report.duplicate_voxel_points) /
            static_cast<double>(finite_points);
    const double overall_seconds =
        report.build_time_seconds + report.metadata_manifest_write_seconds;
    out << "{\n"
        << "  \"schema_version\": \"initial_vdb_build_report_v2\",\n"
        << "  \"status\": \"" << report.status << "\",\n"
        << "  \"map_id\": \"" << config.map_id << "\",\n"
        << "  \"version_id\": \"" << config.version_id << "\",\n"
        << "  \"input\": {\"file\": \"" << report.input_file
        << "\", \"format\": \"" << report.input_format << "\"},\n"
        << "  \"input_statistics\": {\"total_input_points\": " << report.input_points
        << ", \"finite_points\": " << finite_points
        << ", \"invalid_points\": " << report.invalid_points << "},\n"
        << "  \"voxelization_statistics\": {\"unique_voxels\": " << report.written_points
        << ", \"duplicate_input_points\": " << report.duplicate_voxel_points
        << ", \"deduplication_ratio\": " << deduplication_ratio << "},\n"
        << "  \"map_parameters\": {\"voxel_size\": " << report.voxel_size
        << ", \"origin_x\": " << config.origin_x
        << ", \"origin_y\": " << config.origin_y
        << ", \"origin_z\": " << config.origin_z
        << ", \"storage_mode\": \"" << report.storage_mode
        << "\", \"tile_size_x_meter\": " << config.tile_size_x_meter
        << ", \"tile_size_y_meter\": " << config.tile_size_y_meter << "},\n"
        << "  \"topology_statistics\": {\"vdb_file_count\": " << vdb_file_count
        << ", \"tile_count\": " << report.tile_count
        << ", \"leaf_node_count\": " << report.leaf_node_count
        << ", \"active_voxel_count\": " << report.written_points << "},\n"
        << "  \"storage_statistics\": {\"input_file_bytes\": "
        << fileBytes(report.input_file)
        << ", \"vdb_total_bytes\": " << vdb_total_bytes
        << ", \"metadata_bytes\": " << fileBytes(output_dir / "metadata.json")
        << ", \"manifest_bytes\": " << fileBytes(output_dir / "manifest.json") << "},\n"
        << "  \"resource_statistics\": {\"peak_rss_mb\": " << report.peak_rss_mb
        << ", \"peak_rss_source\": \"" << report.peak_rss_source << "\"},\n"
        << "  \"initial_state\": {\"time_begin\": " << report.time_begin
        << ", \"time_end\": \"infinity\", \"p_offset\": [0, 0, 0], "
        << "\"rgb_policy\": \"source_per_point_or_default\", "
        << "\"duplicate_voxel_rgb_policy\": \"channel_mean\", "
        << "\"rgb_default\": {\"r\": "
        << static_cast<int>(config.rgb_r) << ", \"g\": " << static_cast<int>(config.rgb_g)
        << ", \"b\": " << static_cast<int>(config.rgb_b) << "}},\n"
        << "  \"timing\": {\"input_and_bucket_stage_seconds\": "
        << report.input_and_bucket_stage_seconds
        << ", \"tile_load_sort_deduplicate_seconds\": "
        << report.tile_load_sort_deduplicate_seconds
        << ", \"pointdatagrid_build_seconds\": " << report.pointdatagrid_build_seconds
        << ", \"vdb_write_seconds\": " << report.vdb_write_seconds
        << ", \"metadata_manifest_write_seconds\": "
        << report.metadata_manifest_write_seconds
        << ", \"overall_build_seconds\": " << overall_seconds << "},\n"
        << "  \"accounting\": {\"finite_equals_unique_plus_duplicates\": "
        << (finite_points == report.written_points + report.duplicate_voxel_points ? "true" : "false")
        << "},\n"
        << "  \"output_dir\": \"" << report.output_dir << "\"\n"
        << "}\n";
    return true;
}

} // namespace initial_vdb_builder
