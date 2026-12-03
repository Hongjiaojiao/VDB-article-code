// 更新结果完整性检查器：
// 读取 metadata/manifest，核对所有清单 VDB 存在且没有清单外新 tile，
// 检查 Grid 类型和体素尺寸，提取 records 验证真实历史顺序、时间区间和 active 约束，
// 最后确认 metadata 指向的 update report 存在并记录了属性压缩状态。

#include "map_update/service/UpdateResultInspector.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "map_update/metadata/JsonFile.h"
#include "map_update/metadata/ManifestReader.h"
#include "map_update/metadata/MetadataReader.h"
#include "map_update/validate/VoxelHistoryValidator.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <openvdb/io/File.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointDataGrid.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <set>
#include <sstream>

namespace map_update {

UpdateInspectionResult UpdateResultInspector::inspect(
    const std::string& version_dir_string,
    bool require_update_report) const {
    UpdateInspectionResult result;
    std::string history_error;
    // 独立检查工具运行时需要显式注册 PointDataGrid 和 uint8 点属性类型。
    openvdb::initialize();
    if (!openvdb::points::PointDataGrid::isRegistered()) {
        openvdb::points::PointDataGrid::registerGrid();
    }
    openvdb::points::TypedAttributeArray<uint8_t>::registerType();
    const std::filesystem::path version_dir(version_dir_string);
    MapMetadata metadata;
    MapManifest manifest;
    auto status = MetadataReader().read(
        (version_dir / "metadata.json").string(), metadata);
    if (!status.ok) {
        result.message = status.message;
        return result;
    }
    status = ManifestReader().read(
        (version_dir / "manifest.json").string(), manifest);
    if (!status.ok) {
        result.message = status.message;
        return result;
    }

    std::vector<std::string> relative_paths;
    if (manifest.storage_mode == "tiled") {
        // expected 同时用于收集待检查文件和发现 tiles 目录中的清单外 VDB。
        std::set<std::string> expected;
        for (const auto& tile : manifest.tiles) {
            relative_paths.push_back(tile.relative_path);
            expected.insert(std::filesystem::path(tile.relative_path).lexically_normal().string());
        }
        const auto tiles_dir = version_dir / "tiles";
        if (std::filesystem::exists(tiles_dir)) {
            for (const auto& entry : std::filesystem::directory_iterator(tiles_dir)) {
                if (entry.is_regular_file() && entry.path().extension() == ".vdb") {
                    const auto relative =
                        std::filesystem::relative(entry.path(), version_dir).string();
                    if (!expected.count(relative)) {
                        result.message = "VDB tile is not listed in manifest: " + relative;
                        return result;
                    }
                }
            }
        }
    } else {
        relative_paths.push_back(manifest.single_vdb_relative_path);
    }

    for (const auto& relative : relative_paths) {
        const auto path = version_dir / relative;
        if (!std::filesystem::exists(path)) {
            result.message = "manifest VDB file does not exist: " + path.string();
            return result;
        }
        try {
            openvdb::io::File file(path.string());
            file.open();
            auto base = file.readGrid(metadata.grid_name);
            file.close();
            auto grid = openvdb::gridPtrCast<openvdb::points::PointDataGrid>(base);
            if (!grid) {
                result.message = "points grid missing or wrong type: " + path.string();
                return result;
            }
            result.checked_leaf_nodes += grid->tree().leafCount();
            const auto voxel = grid->transform().voxelSize();
            if (std::abs(voxel.x() - metadata.voxel_size) > 1e-9 ||
                std::abs(voxel.y() - metadata.voxel_size) > 1e-9 ||
                std::abs(voxel.z() - metadata.voxel_size) > 1e-9) {
                result.message = "voxel size mismatch: " + path.string();
                return result;
            }
            const auto world_origin =
                grid->transform().indexToWorld(openvdb::Vec3d(0.0));
            if (std::abs(world_origin.x() - metadata.origin_x) > 1e-9 ||
                std::abs(world_origin.y() - metadata.origin_y) > 1e-9 ||
                std::abs(world_origin.z() - metadata.origin_z) > 1e-9) {
                result.message = "transform origin mismatch: " + path.string();
                return result;
            }
            initial_vdb_builder::CoordinateTransform coordinate(
                metadata.origin_x, metadata.origin_y, metadata.origin_z,
                metadata.voxel_size);
            const openvdb::Coord probe(13, -17, 29);
            const auto probe_world =
                grid->transform().indexToWorld(probe.asVec3d());
            if (coordinate.worldToVoxel(
                    probe_world.x(), probe_world.y(), probe_world.z()) != probe) {
                result.message = "transform roundtrip mismatch: " + path.string();
                return result;
            }
        } catch (const std::exception& e) {
            result.message = e.what();
            return result;
        }
        // 不预先排序：检查器必须验证文件中实际存储的历史索引顺序。
        VDBPointExtractor extractor;
        auto records = extractor.extractRecords(path.string(), metadata.grid_name);
        if (!extractor.lastError().empty()) {
            result.message = extractor.lastError();
            return result;
        }
        VoxelHistoryValidationReport validation;
        const bool history_valid =
            VoxelHistoryValidator().validate(records, validation);
        result.active_uniqueness_violations +=
            validation.active_uniqueness_violations;
        result.interval_overlap_violations +=
            validation.interval_overlap_violations;
        result.invalid_interval_violations +=
            validation.invalid_interval_violations;
        result.history_order_violations += validation.order_error_voxels;
        result.p_non_zero_records += validation.p_non_zero_records;
        if (!history_valid) {
            if (history_error.empty()) {
                history_error = path.string() + ": " + validation.message;
            }
        }
        result.point_records += records.size();
        struct VoxelHistorySummary {
            uint64_t depth{0};
            bool has_closed_record{false};
        };
        std::map<openvdb::Coord, VoxelHistorySummary> histories;
        for (const auto& record : records) {
            if (std::isinf(record.time_end)) ++result.active_records;
            else ++result.historical_records;
            auto& summary = histories[record.voxel_coord];
            ++summary.depth;
            summary.has_closed_record =
                summary.has_closed_record || std::isfinite(record.time_end);
        }
        result.checked_voxels += histories.size();
        for (const auto& [voxel, summary] : histories) {
            (void)voxel;
            if (summary.depth > 1) ++result.voxels_with_multiple_records;
            if (summary.has_closed_record) ++result.voxels_with_history;
            result.max_history_depth =
                std::max(result.max_history_depth, summary.depth);
        }
        std::error_code size_error;
        const auto bytes = std::filesystem::file_size(path, size_error);
        if (!size_error) result.vdb_bytes += bytes;
        ++result.checked_vdb_files;
    }

    if (result.checked_voxels > 0) {
        result.mean_history_depth =
            static_cast<double>(result.point_records) /
            static_cast<double>(result.checked_voxels);
    }

    if (!history_error.empty()) {
        result.message = history_error;
        return result;
    }

    // sidecar 更新也属于验收内容，不能只检查 VDB 本体。
    if (!require_update_report) {
        result.passed = true;
        result.message = "all full-map state and history checks passed";
        return result;
    }
    if (metadata.last_update_report.empty()) {
        result.message = "metadata.last_update_report is missing";
        return result;
    }
    Json::Value report_json;
    std::string json_error;
    if (!JsonFile::read(
            (version_dir / metadata.last_update_report).string(),
            report_json, json_error)) {
        result.message = json_error;
        return result;
    }
    if (!report_json["attribute_compression"].get("enabled", false).asBool()) {
        result.message = "last update report says attribute compression is disabled";
        return result;
    }
    result.passed = true;
    result.message = "all update checks passed";
    return result;
}

} // namespace map_update
