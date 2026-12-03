// 初始 VDB 构建流程编排：
// 负责校验配置、创建输出目录、流式读取点云、坐标体素化、去重、构建并写出 VDB，
// 最后生成 metadata.json、manifest.json 和 build_report.json。
//
// single 模式将所有唯一体素坐标保存在内存中，适合较小点云。
// tiled 模式采用“流式读取并写入磁盘分桶 -> 逐 tile 读回、排序去重并写 VDB”的两阶段流程，
// 使整体内存占用主要取决于最大 tile，而不是输入点云总点数。

#include "initial_vdb_builder/service/InitialVDBBuildService.h"

#include "initial_vdb_builder/common/FileUtils.h"
#include "initial_vdb_builder/common/Logger.h"
#include "initial_vdb_builder/common/TimeUtils.h"
#include "initial_vdb_builder/config/ConfigLoader.h"
#include "initial_vdb_builder/point/RawPoint.h"
#include "initial_vdb_builder/reader/PointReaderFactory.h"
#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TileKey2DHash.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"
#include "initial_vdb_builder/storage/BuildReportWriter.h"
#include "initial_vdb_builder/storage/ManifestWriter.h"
#include "initial_vdb_builder/storage/MetadataWriter.h"
#include "initial_vdb_builder/storage/OutputPathManager.h"
#include "initial_vdb_builder/vdb/PointDataGridBuilder.h"
#include "initial_vdb_builder/vdb/VDBWriter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <filesystem>
#include <limits>
#include <memory>
#include <sstream>
#include <sys/resource.h>
#include <unordered_map>

namespace initial_vdb_builder {

namespace {
bool isValidPoint(const RawPoint& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

void logProgress(const BuildReport& report) {
    if (report.input_points > 0 && report.input_points % 10000000 == 0) {
        Logger::info("processed points: " + std::to_string(report.input_points) +
            ", written: " + std::to_string(report.written_points) +
            ", duplicates: " + std::to_string(report.duplicate_voxel_points) +
            ", invalid: " + std::to_string(report.invalid_points));
    }
}

std::string tileFileStem(const TileKey2D& key) {
    std::ostringstream oss;
    oss << "tile_" << key.x << "_" << key.y;
    return oss.str();
}

struct CoordDiskRecord {
    int32_t x;
    int32_t y;
    int32_t z;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t padding{0};
};

struct BucketData {
    std::vector<openvdb::Coord> coords;
    std::vector<Rgb8> colors;
};

struct ColorAccumulator {
    uint64_t r{0};
    uint64_t g{0};
    uint64_t b{0};
    uint64_t count{0};
    std::size_t index{0};
};

struct BucketWriter {
    // 一个 tile 对应一个临时二进制文件和持续打开的输出流。
    std::filesystem::path path;
    std::size_t count{0};
    std::unique_ptr<std::ofstream> stream;
};

double elapsedSeconds(const std::chrono::steady_clock::time_point& start) {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
}

double peakRssMb() {
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) return 0.0;
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
}

BucketData readAndDeduplicateBucket(const std::filesystem::path& path, std::size_t count) {
    std::vector<CoordDiskRecord> records;
    records.reserve(count);
    std::ifstream in(path, std::ios::binary);
    CoordDiskRecord record{};
    while (in.read(reinterpret_cast<char*>(&record), sizeof(record))) {
        records.push_back(record);
    }
    std::sort(records.begin(), records.end(), [](const auto& a, const auto& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    });

    BucketData result;
    result.coords.reserve(records.size());
    result.colors.reserve(records.size());
    for (std::size_t begin = 0; begin < records.size();) {
        std::size_t end = begin + 1;
        uint64_t r = records[begin].r;
        uint64_t g = records[begin].g;
        uint64_t b = records[begin].b;
        while (end < records.size() &&
               records[end].x == records[begin].x &&
               records[end].y == records[begin].y &&
               records[end].z == records[begin].z) {
            r += records[end].r;
            g += records[end].g;
            b += records[end].b;
            ++end;
        }
        const uint64_t samples = end - begin;
        result.coords.emplace_back(
            records[begin].x, records[begin].y, records[begin].z);
        result.colors.push_back({
            static_cast<uint8_t>((r + samples / 2) / samples),
            static_cast<uint8_t>((g + samples / 2) / samples),
            static_cast<uint8_t>((b + samples / 2) / samples)});
        begin = end;
    }
    return result;
}

Rgb8 effectiveColor(const RawPoint& point, const InitVDBConfig& config) {
    return point.has_rgb ? point.rgb : Rgb8{config.rgb_r, config.rgb_g, config.rgb_b};
}
}

InitialVDBBuildService::InitialVDBBuildService(const InitVDBConfig& config) : config_(config) {}

const BuildArtifacts& InitialVDBBuildService::artifacts() const { return artifacts_; }

bool InitialVDBBuildService::run() {
    // OpenVDB 类型系统和文件 I/O 使用前必须完成一次全局初始化。
    openvdb::initialize();
    const auto valid = ConfigLoader::validate(config_);
    if (!valid.ok) {
        Logger::error(valid.message);
        return false;
    }
    OutputPathManager paths(config_);
    if (!FileUtils::createDirectories(paths.versionDir())) {
        Logger::error("failed to create output directory: " + paths.versionDir());
        return false;
    }
    cleanupStaleVersionOutputs();
    artifacts_ = {};
    artifacts_.report.input_file = config_.input_path;
    artifacts_.report.input_format = config_.input_format == "auto" ? FileUtils::extensionLower(config_.input_path) : config_.input_format;
    artifacts_.report.storage_mode = config_.storage_mode;
    artifacts_.report.voxel_size = config_.voxel_size;
    artifacts_.report.output_dir = paths.versionDir();

    const auto begin = std::chrono::steady_clock::now();
    // 两种存储模式共享统计报告和 sidecar JSON，区别仅在 VDB 数据组织方式。
    bool ok = config_.storage_mode == "single" ? runSingleMode() : runTiledMode();
    const auto end = std::chrono::steady_clock::now();
    artifacts_.report.build_time_seconds = std::chrono::duration<double>(end - begin).count();
    artifacts_.report.peak_rss_mb = peakRssMb();
    artifacts_.report.status = ok ? "success" : "failed";
    // 只有 VDB 数据全部成功写入后，才发布正式 metadata/manifest。
    // 失败运行只保留 build_report.json，避免后续模块误读半成品版本。
    if (ok) {
        if (!writeSidecarFiles()) ok = false;
    } else {
        writeBuildReportFile();
    }
    if (ok) Logger::info("initial VDB build finished: " + paths.versionDir());
    return ok;
}

bool InitialVDBBuildService::runSingleMode() {
    auto reader = createPointReader(config_);
    if (!reader) {
        Logger::error("unsupported input format: " + config_.input_format);
        return false;
    }
    CoordinateTransform transform(config_.origin_x, config_.origin_y, config_.origin_z, config_.voxel_size);
    // single 模式同时持有体素颜色累计表和全部唯一坐标，点数很大时应改用 tiled。
    std::unordered_map<VoxelKey, ColorAccumulator, VoxelKeyHash> accumulated_colors;
    std::vector<openvdb::Coord> coords;
    const auto input_start = std::chrono::steady_clock::now();
    const bool read_ok = reader->streamPoints(config_.input_path, [&](const RawPoint& point) {
        ++artifacts_.report.input_points;
        if (!isValidPoint(point)) {
            ++artifacts_.report.invalid_points;
            logProgress(artifacts_.report);
            return true;
        }
        const auto coord = transform.worldToVoxel(point.x, point.y, point.z);
        const auto color = effectiveColor(point, config_);
        const VoxelKey key{coord.x(), coord.y(), coord.z()};
        auto [it, inserted] = accumulated_colors.try_emplace(key);
        auto& accumulator = it->second;
        if (inserted) {
            accumulator.index = coords.size();
            coords.push_back(coord);
        } else {
            ++artifacts_.report.duplicate_voxel_points;
        }
        accumulator.r += color.r;
        accumulator.g += color.g;
        accumulator.b += color.b;
        ++accumulator.count;
        artifacts_.report.written_points = coords.size();
        logProgress(artifacts_.report);
        return true;
    });
    artifacts_.report.input_and_bucket_stage_seconds += elapsedSeconds(input_start);
    if (!read_ok) {
        Logger::error(reader->lastError());
        return false;
    }

    std::vector<Rgb8> colors(coords.size());
    for (const auto& [key, accumulator] : accumulated_colors) {
        (void)key;
        colors[accumulator.index] = {
            static_cast<uint8_t>((accumulator.r + accumulator.count / 2) / accumulator.count),
            static_cast<uint8_t>((accumulator.g + accumulator.count / 2) / accumulator.count),
            static_cast<uint8_t>((accumulator.b + accumulator.count / 2) / accumulator.count)};
    }

    artifacts_.report.time_begin = TimeUtils::getCurrentUnixTimeAsDouble();
    PointDataGridBuilder builder(config_);
    const auto grid_start = std::chrono::steady_clock::now();
    auto grid = builder.buildFromVoxelCoords(
        coords, artifacts_.report.time_begin,
        std::numeric_limits<double>::infinity(), colors);
    artifacts_.report.pointdatagrid_build_seconds += elapsedSeconds(grid_start);
    artifacts_.report.leaf_node_count += grid->tree().leafCount();
    artifacts_.report.written_points = coords.size();
    artifacts_.report.tile_count = 0;

    OutputPathManager paths(config_);
    VDBWriter writer;
    const auto write_start = std::chrono::steady_clock::now();
    const bool write_ok = writer.write(paths.singleVdbPath(), {grid});
    artifacts_.report.vdb_write_seconds += elapsedSeconds(write_start);
    return write_ok;
}

bool InitialVDBBuildService::runTiledMode() {
    auto reader = createPointReader(config_);
    if (!reader) {
        Logger::error("unsupported input format: " + config_.input_format);
        return false;
    }
    CoordinateTransform transform(config_.origin_x, config_.origin_y, config_.origin_z, config_.voxel_size);
    TilePartitioner2D partitioner(config_.voxel_size, config_.tile_size_x_meter, config_.tile_size_y_meter);
    OutputPathManager paths(config_);
    const std::filesystem::path version_dir(paths.versionDir());
    const std::filesystem::path temp_dir = version_dir / "tmp_tile_buckets";
    // 新一轮构建先清理同版本遗留的临时桶和旧 tile，防止新旧文件混合。
    std::error_code ec;
    std::filesystem::remove_all(temp_dir, ec);
    std::filesystem::create_directories(temp_dir, ec);
    std::filesystem::remove_all(paths.tilesDir(), ec);
    FileUtils::createDirectories(paths.tilesDir());

    std::unordered_map<TileKey2D, BucketWriter, TileKey2DHash> buckets;
    bool io_ok = true;

    // 第一阶段：逐点体素化并按 tile key 追加到磁盘桶，不在内存累计全部点。
    Logger::info("streaming point cloud into disk tile buckets: " + temp_dir.string());
    const auto input_start = std::chrono::steady_clock::now();
    const bool read_ok = reader->streamPoints(config_.input_path, [&](const RawPoint& point) {
        ++artifacts_.report.input_points;
        if (!isValidPoint(point)) {
            ++artifacts_.report.invalid_points;
            logProgress(artifacts_.report);
            return true;
        }
        const auto coord = transform.worldToVoxel(point.x, point.y, point.z);
        const auto key = partitioner.voxelToTile(coord);
        auto& bucket = buckets[key];
        if (bucket.path.empty()) {
            bucket.path = temp_dir / (tileFileStem(key) + ".bin");
            bucket.stream = std::make_unique<std::ofstream>(bucket.path, std::ios::binary);
            if (!*bucket.stream) {
                io_ok = false;
                Logger::error("failed to open tile bucket: " + bucket.path.string());
                return false;
            }
        }
        const auto color = effectiveColor(point, config_);
        const CoordDiskRecord record{
            coord.x(), coord.y(), coord.z(), color.r, color.g, color.b};
        bucket.stream->write(reinterpret_cast<const char*>(&record), sizeof(record));
        if (!*bucket.stream) {
            io_ok = false;
            Logger::error("failed to write tile bucket: " + bucket.path.string());
            return false;
        }
        ++bucket.count;
        logProgress(artifacts_.report);
        return true;
    });
    artifacts_.report.input_and_bucket_stage_seconds += elapsedSeconds(input_start);
    if (!read_ok) {
        Logger::error(reader->lastError());
        return false;
    }
    if (!io_ok) return false;
    for (auto& [key, bucket] : buckets) {
        (void)key;
        if (bucket.stream) bucket.stream->close();
    }

    artifacts_.report.time_begin = TimeUtils::getCurrentUnixTimeAsDouble();
    PointDataGridBuilder builder(config_);
    VDBWriter writer;
    artifacts_.report.written_points = 0;
    artifacts_.tiles.clear();
    artifacts_.tiles.reserve(buckets.size());

    // unordered_map 遍历顺序不稳定；排序后保证 tile 和 manifest 的输出顺序可复现。
    std::vector<std::pair<TileKey2D, BucketWriter*>> ordered_buckets;
    ordered_buckets.reserve(buckets.size());
    for (auto& [key, bucket] : buckets) ordered_buckets.push_back({key, &bucket});
    std::sort(ordered_buckets.begin(), ordered_buckets.end(), [](const auto& a, const auto& b) { return a.first < b.first; });

    // 第二阶段：一次只加载一个桶，完成去重、Grid 构建和文件写出后释放该 tile 内存。
    Logger::info("building VDB tiles from disk buckets: " + std::to_string(ordered_buckets.size()) + " tiles");
    for (const auto& entry : ordered_buckets) {
        const TileKey2D key = entry.first;
        const BucketWriter& bucket = *entry.second;
        Logger::info("building tile " + tileFileStem(key) + ", bucket points: " + std::to_string(bucket.count));
        const auto deduplicate_start = std::chrono::steady_clock::now();
        auto bucket_data = readAndDeduplicateBucket(bucket.path, bucket.count);
        artifacts_.report.tile_load_sort_deduplicate_seconds +=
            elapsedSeconds(deduplicate_start);
        artifacts_.report.duplicate_voxel_points += bucket.count - bucket_data.coords.size();
        const auto grid_start = std::chrono::steady_clock::now();
        auto grid = builder.buildFromVoxelCoords(
            bucket_data.coords, artifacts_.report.time_begin,
            std::numeric_limits<double>::infinity(), bucket_data.colors);
        artifacts_.report.pointdatagrid_build_seconds += elapsedSeconds(grid_start);
        artifacts_.report.leaf_node_count += grid->tree().leafCount();
        const auto write_start = std::chrono::steady_clock::now();
        const bool write_ok = writer.write(paths.tileVdbPath(key), {grid});
        artifacts_.report.vdb_write_seconds += elapsedSeconds(write_start);
        if (!write_ok) return false;
        artifacts_.report.written_points += bucket_data.coords.size();
        artifacts_.tiles.push_back({key, OutputPathManager::tileRelativePath(key)});
        Logger::info("wrote tile " + tileFileStem(key) + ", unique points: " + std::to_string(bucket_data.coords.size()));
    }
    artifacts_.report.tile_count = artifacts_.tiles.size();
    // 所有 tile 成功落盘后删除中间数据，只保留最终版本文件。
    std::filesystem::remove_all(temp_dir, ec);
    return true;
}

bool InitialVDBBuildService::writeSidecarFiles() {
    // 三个 JSON 分别描述数据模式、文件索引和本次构建统计。
    OutputPathManager paths(config_);
    const std::filesystem::path dir(paths.versionDir());
    bool ok = true;
    const auto sidecar_start = std::chrono::steady_clock::now();
    ok &= MetadataWriter().write((dir / "metadata.json").string(), config_);
    ok &= ManifestWriter().write((dir / "manifest.json").string(), config_, artifacts_);
    artifacts_.report.metadata_manifest_write_seconds = elapsedSeconds(sidecar_start);
    ok &= BuildReportWriter().write((dir / "build_report.json").string(), config_, artifacts_.report);
    if (!ok) Logger::error("failed to write one or more JSON sidecar files");
    return ok;
}

bool InitialVDBBuildService::writeBuildReportFile() {
    OutputPathManager paths(config_);
    const std::filesystem::path dir(paths.versionDir());
    if (!BuildReportWriter().write(
            (dir / "build_report.json").string(), config_, artifacts_.report)) {
        Logger::error("failed to write build_report.json");
        return false;
    }
    return true;
}

void InitialVDBBuildService::cleanupStaleVersionOutputs() {
    // 同一 version_id 重新构建时，先移除旧 sidecar 和另一种存储模式的 VDB。
    // 若本次失败，目录中不会残留可被误认为成功版本的 metadata/manifest。
    OutputPathManager paths(config_);
    const std::filesystem::path dir(paths.versionDir());
    std::error_code ec;
    std::filesystem::remove(dir / "metadata.json", ec);
    ec.clear();
    std::filesystem::remove(dir / "manifest.json", ec);
    ec.clear();
    std::filesystem::remove(dir / "build_report.json", ec);
    ec.clear();
    std::filesystem::remove(paths.singleVdbPath(), ec);
    ec.clear();
    if (config_.storage_mode == "single") {
        std::filesystem::remove_all(paths.tilesDir(), ec);
    }
}

} // namespace initial_vdb_builder
