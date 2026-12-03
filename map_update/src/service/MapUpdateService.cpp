// 地图更新主服务：
// 编排一次完整更新，包括配置与版本一致性检查、更新时间解析、metadata/manifest 读取、
// 坐标规则复用、更新点云收集、single/tiled 分发、VDB 安全覆盖和 sidecar JSON 更新。
// 服务只覆盖目标版本，不创建新版本，也不扩展现有地图范围。

#include "map_update/service/MapUpdateService.h"

#include "initial_vdb_builder/common/TimeUtils.h"
#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/collect/UpdatePointCloudCollector.h"
#include "map_update/config/MapUpdateConfigLoader.h"
#include "map_update/history/VoxelHistorySorter.h"
#include "map_update/metadata/ManifestReader.h"
#include "map_update/metadata/MetadataReader.h"
#include "map_update/planner/TileUpdatePlanner.h"
#include "map_update/planner/TileUpdateQueueBuilder.h"
#include "map_update/storage/ManifestUpdateWriter.h"
#include "map_update/storage/MetadataUpdateWriter.h"
#include "map_update/storage/UpdateReportWriter.h"
#include "map_update/vdb_update/SingleVDBUpdater.h"
#include "map_update/vdb_update/TiledVDBUpdater.h"
#include "map_update/vdb_update/VDBPointExtractor.h"
#include "map_update/validate/MapExtentValidator.h"

#include <openvdb/openvdb.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

namespace map_update {
namespace {

std::string updateTimeFileName(double value) {
    // 毫秒精度兼顾文件名可读性和连续更新时的区分度。
    std::ostringstream out;
    out << std::fixed << std::setprecision(3) << value;
    return "update_" + out.str() + ".json";
}

bool computeBounds(
    const std::string& path,
    const std::string& grid_name,
    VoxelBounds& bounds,
    std::string& error) {
    // 兼容旧版 single metadata：从已有所有历史记录的体素坐标推导固定更新范围。
    VDBPointExtractor extractor;
    const auto records = extractor.extractRecords(path, grid_name);
    if (!extractor.lastError().empty()) {
        error = extractor.lastError();
        return false;
    }
    if (records.empty()) {
        error = "single VDB contains no points; voxel_bounds cannot be inferred";
        return false;
    }
    bounds.min_x = bounds.max_x = records.front().voxel_coord.x();
    bounds.min_y = bounds.max_y = records.front().voxel_coord.y();
    bounds.min_z = bounds.max_z = records.front().voxel_coord.z();
    for (const auto& record : records) {
        bounds.min_x = std::min<int64_t>(bounds.min_x, record.voxel_coord.x());
        bounds.min_y = std::min<int64_t>(bounds.min_y, record.voxel_coord.y());
        bounds.min_z = std::min<int64_t>(bounds.min_z, record.voxel_coord.z());
        bounds.max_x = std::max<int64_t>(bounds.max_x, record.voxel_coord.x());
        bounds.max_y = std::max<int64_t>(bounds.max_y, record.voxel_coord.y());
        bounds.max_z = std::max<int64_t>(bounds.max_z, record.voxel_coord.z());
    }
    bounds.valid = true;
    return true;
}

bool backupFile(const std::string& path, std::string& error) {
    const std::filesystem::path source(path);
    const std::filesystem::path backup = source.string() + ".bak";
    std::error_code ec;
    std::filesystem::copy_file(
        source, backup,
        std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) {
        error = "failed to backup sidecar: " + backup.string() +
            ": " + ec.message();
        return false;
    }
    return true;
}

bool restoreFileBackup(const std::string& path, std::string& error) {
    const std::filesystem::path target(path);
    const std::filesystem::path backup = target.string() + ".bak";
    if (!std::filesystem::exists(backup)) {
        error = "missing sidecar backup: " + backup.string();
        return false;
    }
    std::error_code ec;
    std::filesystem::copy_file(
        backup, target,
        std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) {
        error = "failed to restore sidecar: " + target.string() +
            ": " + ec.message();
        return false;
    }
    return true;
}

bool restoreVDBBackups(
    const std::vector<std::string>& vdb_paths,
    std::string& error) {
    for (auto it = vdb_paths.rbegin(); it != vdb_paths.rend(); ++it) {
        const std::filesystem::path target(*it);
        const std::filesystem::path backup = target.string() + ".bak";
        if (!std::filesystem::exists(backup)) {
            error = "missing VDB backup: " + backup.string();
            return false;
        }
        std::error_code ec;
        std::filesystem::remove(target, ec);
        ec.clear();
        std::filesystem::rename(backup, target, ec);
        if (ec) {
            error = "failed to restore VDB backup: " +
                target.string() + ": " + ec.message();
            return false;
        }
    }
    return true;
}

void removeFileBestEffort(const std::string& path) {
    std::error_code ec;
    std::filesystem::remove(path, ec);
}

std::vector<std::string> effectivePaths(
    const std::vector<std::string>& paths,
    const std::string& legacy_path) {
    if (!paths.empty()) return paths;
    if (!legacy_path.empty()) return {legacy_path};
    return {};
}

} // namespace

bool MapUpdateService::run() {
    // 初始化 OpenVDB 后，先验证更新配置，再接触目标版本文件。
    using Clock = std::chrono::steady_clock;
    const auto run_start = Clock::now();
    const auto elapsedSeconds = [](const Clock::time_point& start) {
        return std::chrono::duration<double>(Clock::now() - start).count();
    };
    openvdb::initialize();
    last_error_.clear();
    const auto valid_config = MapUpdateConfigLoader::validate(config_);
    if (!valid_config.ok) {
        last_error_ = valid_config.message;
        return false;
    }
    const std::filesystem::path version_dir =
        std::filesystem::path(config_.vdb_database_root) / config_.map_id /
        "versions" / config_.version_id;
    const std::string metadata_path = (version_dir / "metadata.json").string();
    const std::string manifest_path = (version_dir / "manifest.json").string();

    MapMetadata metadata;
    MapManifest manifest;
    auto read_result = MetadataReader().read(metadata_path, metadata);
    if (!read_result.ok) {
        last_error_ = read_result.message;
        return false;
    }
    read_result = ManifestReader().read(manifest_path, manifest);
    if (!read_result.ok) {
        last_error_ = read_result.message;
        return false;
    }
    // 防止因配置路径错误而把更新写入另一个地图或不同存储模式的版本。
    if (metadata.map_id != config_.map_id ||
        metadata.version_id != config_.version_id ||
        manifest.latest_version != config_.version_id ||
        metadata.storage_mode != manifest.storage_mode) {
        last_error_ = "config, metadata and manifest identify different map versions";
        return false;
    }

    // 更新时间必须严格晚于上次更新，保证同体素历史 time_begin 可严格递增。
    const double update_time = config_.update_time_mode == "now"
        ? initial_vdb_builder::TimeUtils::getCurrentUnixTimeAsDouble()
        : config_.update_time;
    if (!std::isfinite(update_time) ||
        (metadata.last_update_time > 0.0 &&
         !(update_time > metadata.last_update_time))) {
        last_error_ = "update_time must be finite and greater than last_update_time";
        return false;
    }

    metadata.attribute_compression_enabled =
        config_.enable_attribute_compression;
    // single 范围必须明确；旧初始版本缺少 bounds 时只从现有 VDB 推导一次。
    if (metadata.storage_mode == "single" && !metadata.voxel_bounds.valid) {
        const std::string single_path =
            (version_dir / manifest.single_vdb_relative_path).string();
        if (!computeBounds(
                single_path, metadata.grid_name,
                metadata.voxel_bounds, last_error_)) {
            return false;
        }
    }

    // 所有空间参数均来自已有 metadata，严格复用初始构建的坐标和分块规则。
    initial_vdb_builder::CoordinateTransform transform(
        metadata.origin_x, metadata.origin_y, metadata.origin_z,
        metadata.voxel_size);
    initial_vdb_builder::TilePartitioner2D partitioner(
        metadata.voxel_size,
        metadata.tile_size_x_meter > 0.0 ? metadata.tile_size_x_meter : metadata.voxel_size,
        metadata.tile_size_y_meter > 0.0 ? metadata.tile_size_y_meter : metadata.voxel_size);
    MapExtentValidator extent(metadata, manifest, partitioner);
    report_.timing.metadata_and_setup_seconds = elapsedSeconds(run_start);

    const auto collection_start = Clock::now();
    UpdatePointCloudCollector collector;
    const auto voxel_set =
        collector.collect(config_, metadata, manifest, transform, extent);
    report_.timing.point_collection_seconds = elapsedSeconds(collection_start);
    if (!collector.lastError().empty()) {
        last_error_ = collector.lastError();
        return false;
    }

    report_.map_id = config_.map_id;
    report_.version_id = config_.version_id;
    report_.storage_mode = metadata.storage_mode;
    report_.update_time = update_time;
    report_.added_points_files =
        effectivePaths(config_.added_points_paths, config_.added_points_path);
    report_.removed_points_files =
        effectivePaths(config_.removed_points_paths, config_.removed_points_path);
    report_.added_points_file = report_.added_points_files.empty()
        ? std::string{}
        : report_.added_points_files.front();
    report_.removed_points_file = report_.removed_points_files.empty()
        ? std::string{}
        : report_.removed_points_files.front();
    report_.out_of_range_policy = config_.out_of_range_policy;
    report_.compression_enabled = config_.enable_attribute_compression;
    report_.backup_before_overwrite = config_.backup_before_overwrite;
    report_.input = voxel_set;

    // tiled 仅重写受影响已有 tile；single 重写唯一 map_init.vdb。
    const auto vdb_update_start = Clock::now();
    if (metadata.storage_mode == "tiled") {
        const auto queues = TileUpdateQueueBuilder(partitioner).buildQueues(voxel_set);
        const auto tasks =
            TileUpdatePlanner().plan(queues, manifest, version_dir.string());
        report_.added_tile_queue_count = queues.added_tile_queues.size();
        report_.removed_tile_queue_count = queues.removed_tile_queues.size();
        report_.affected_tile_count = tasks.size();
        // 后续 report/metadata/manifest 任一步失败都需要能恢复 VDB，
        // 因此只要实际触及 tile，就强制保留本轮覆盖前备份。
        const bool effective_backup =
            config_.backup_before_overwrite || !tasks.empty();
        report_.backup_before_overwrite = effective_backup;
        report_.result = TiledVDBUpdater().update(
            tasks, metadata, update_time, effective_backup);
    } else {
        report_.affected_tile_count =
            (voxel_set.added_voxels.empty() && voxel_set.removed_voxels.empty()) ? 0 : 1;
        report_.result = SingleVDBUpdater().update(
            (version_dir / manifest.single_vdb_relative_path).string(),
            voxel_set, metadata, update_time,
            report_.affected_tile_count > 0
                ? true
                : config_.backup_before_overwrite);
    }
    report_.timing.vdb_update_seconds = elapsedSeconds(vdb_update_start);
    report_.timing.pre_report_total_seconds = elapsedSeconds(run_start);

    // 即使 VDB 更新失败也先写 report，便于定位失败 tile 和历史异常。
    report_.status = report_.result.failed_tiles == 0 ? "success" : "failed";
    const std::string report_name = updateTimeFileName(update_time);
    const std::string report_relative =
        (std::filesystem::path("update_reports") / report_name).string();
    const std::string report_path = (version_dir / report_relative).string();
    if (!UpdateReportWriter().write(report_path, report_)) {
        std::string rollback_error;
        restoreVDBBackups(report_.result.rewritten_vdb_paths, rollback_error);
        last_error_ = "failed to write update report";
        if (!rollback_error.empty()) last_error_ += "; " + rollback_error;
        return false;
    }
    if (report_.status != "success") {
        last_error_ = "one or more VDB files failed to update";
        return false;
    }
    // 只有所有 VDB 文件更新成功后，才推进 metadata/manifest 的更新时间和计数。
    if (!backupFile(metadata_path, last_error_) ||
        !backupFile(manifest_path, last_error_)) {
        std::string rollback_error;
        restoreVDBBackups(report_.result.rewritten_vdb_paths, rollback_error);
        removeFileBestEffort(report_path);
        if (!rollback_error.empty()) last_error_ += "; " + rollback_error;
        return false;
    }
    MetadataUpdateWriter metadata_writer;
    if (!metadata_writer.update(
            metadata_path, metadata, update_time, report_relative,
            config_.enable_attribute_compression)) {
        std::string rollback_error;
        restoreVDBBackups(report_.result.rewritten_vdb_paths, rollback_error);
        restoreFileBackup(metadata_path, rollback_error);
        restoreFileBackup(manifest_path, rollback_error);
        removeFileBestEffort(report_path);
        last_error_ = metadata_writer.lastError();
        if (!rollback_error.empty()) last_error_ += "; " + rollback_error;
        return false;
    }
    ManifestUpdateWriter manifest_writer;
    if (!manifest_writer.update(
            manifest_path, manifest, update_time, report_relative)) {
        std::string rollback_error;
        restoreVDBBackups(report_.result.rewritten_vdb_paths, rollback_error);
        restoreFileBackup(metadata_path, rollback_error);
        restoreFileBackup(manifest_path, rollback_error);
        removeFileBestEffort(report_path);
        last_error_ = manifest_writer.lastError();
        if (!rollback_error.empty()) last_error_ += "; " + rollback_error;
        return false;
    }
    return true;
}

} // namespace map_update
