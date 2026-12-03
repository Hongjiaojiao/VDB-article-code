// 单个 VDB 文件的通用更新流水线：
// 依次执行 records 提取、P 检查、更新前历史排序/校验、removed+added 状态更新、
// PointDataGrid 重建、属性压缩和安全覆盖。single 与 tiled 模式共同复用此流程。

#include "VDBUpdatePipeline.h"

#include "map_update/history/VoxelHistorySorter.h"
#include "map_update/storage/SafeVDBOverwrite.h"
#include "map_update/validate/VoxelHistoryValidator.h"
#include "map_update/vdb_update/PointAttributeCompressionOptimizer.h"
#include "map_update/vdb_update/TileStateUpdater.h"
#include "map_update/vdb_update/VDBPointRecordBuilder.h"

#include "initial_vdb_builder/spatial/VoxelKey.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/io/File.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointDataGrid.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace map_update {
namespace {

using Clock = std::chrono::steady_clock;

double elapsedSeconds(const Clock::time_point& start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

initial_vdb_builder::VoxelKey keyOf(const openvdb::Coord& coord) {
    return {coord.x(), coord.y(), coord.z()};
}

struct LeafPointKey {
    int32_t leaf_x{0};
    int32_t leaf_y{0};
    int32_t leaf_z{0};
    openvdb::Index index{0};

    bool operator==(const LeafPointKey& other) const {
        return leaf_x == other.leaf_x &&
               leaf_y == other.leaf_y &&
               leaf_z == other.leaf_z &&
               index == other.index;
    }
};

struct LeafPointKeyHash {
    std::size_t operator()(const LeafPointKey& key) const noexcept {
        std::size_t seed = 1469598103934665603ull;
        const auto mix = [&seed](std::uint64_t value) {
            seed ^= value + 0x9e3779b97f4a7c15ull + (seed << 6) + (seed >> 2);
        };
        mix(static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.leaf_x)));
        mix(static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.leaf_y)));
        mix(static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.leaf_z)));
        mix(static_cast<std::uint64_t>(key.index));
        return seed;
    }
};

struct LatestCandidate {
    bool found{false};
    openvdb::Coord leaf_origin;
    openvdb::Index point_index{0};
    double time_begin{0.0};
    double time_end{0.0};
};

LeafPointKey leafPointKey(const openvdb::Coord& leaf_origin, openvdb::Index index) {
    return {leaf_origin.x(), leaf_origin.y(), leaf_origin.z(), index};
}

using PointGrid = openvdb::points::PointDataGrid;
using LeafNode = PointGrid::TreeType::LeafNodeType;

openvdb::Coord leafOriginOf(openvdb::Coord coord) {
    const int64_t dim = LeafNode::dim();
    const auto floorDiv = [](int64_t value, int64_t divisor) {
        int64_t q = value / divisor;
        const int64_t r = value % divisor;
        if ((r != 0) && ((r > 0) != (divisor > 0))) --q;
        return q;
    };
    return openvdb::Coord(
        static_cast<int>(floorDiv(coord.x(), dim) * dim),
        static_cast<int>(floorDiv(coord.y(), dim) * dim),
        static_cast<int>(floorDiv(coord.z(), dim) * dim));
}

struct LeafUpdateQueues {
    std::vector<openvdb::Coord> removed_voxels;
    std::vector<AddedVoxelRecord> added_voxels;
};

using LeafUpdateMap = std::unordered_map<
    initial_vdb_builder::VoxelKey, LeafUpdateQueues,
    initial_vdb_builder::VoxelKeyHash>;

LeafUpdateMap groupUpdatesByLeaf(
    const std::vector<openvdb::Coord>& removed_voxels,
    const std::vector<AddedVoxelRecord>& added_voxels) {
    LeafUpdateMap groups;
    groups.reserve(removed_voxels.size() + added_voxels.size());
    for (const auto& voxel : removed_voxels) {
        groups[keyOf(leafOriginOf(voxel))].removed_voxels.push_back(voxel);
    }
    for (const auto& voxel : added_voxels) {
        groups[keyOf(leafOriginOf(voxel.voxel_coord))].added_voxels.push_back(voxel);
    }
    return groups;
}

std::vector<VDBPointRecord> extractLeafRecords(
    const PointGrid& grid,
    const openvdb::Coord& leaf_origin,
    UpdateStatistics& stats,
    bool& ok) {
    std::vector<VDBPointRecord> records;
    const auto* leaf = grid.tree().probeConstLeaf(leaf_origin);
    if (!leaf) return records;

    const auto p_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_P);
    const auto tb_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_BEGIN);
    const auto te_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_END);
    const auto r_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_R);
    const auto g_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_G);
    const auto b_index =
        leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_B);
    const auto invalid = openvdb::points::AttributeSet::INVALID_POS;
    if (p_index == invalid || tb_index == invalid || te_index == invalid ||
        r_index == invalid || g_index == invalid || b_index == invalid) {
        ok = false;
        return records;
    }

    const auto p = openvdb::points::AttributeHandle<openvdb::Vec3f>::create(
        leaf->constAttributeArray(p_index));
    const auto tb = openvdb::points::AttributeHandle<double>::create(
        leaf->constAttributeArray(tb_index));
    const auto te = openvdb::points::AttributeHandle<double>::create(
        leaf->constAttributeArray(te_index));
    const auto r = openvdb::points::AttributeHandle<uint8_t>::create(
        leaf->constAttributeArray(r_index));
    const auto g = openvdb::points::AttributeHandle<uint8_t>::create(
        leaf->constAttributeArray(g_index));
    const auto b = openvdb::points::AttributeHandle<uint8_t>::create(
        leaf->constAttributeArray(b_index));

    records.reserve(static_cast<std::size_t>(leaf->pointCount()));
    for (auto point_iter = leaf->beginIndexOn(); point_iter; ++point_iter) {
        const auto point_index = *point_iter;
        const auto offset = p->get(point_index);
        VDBPointRecord record;
        record.voxel_coord = point_iter.getCoord();
        record.px = offset.x();
        record.py = offset.y();
        record.pz = offset.z();
        record.time_begin = tb->get(point_index);
        record.time_end = te->get(point_index);
        record.rgb_r = r->get(point_index);
        record.rgb_g = g->get(point_index);
        record.rgb_b = b->get(point_index);
        if (offset.lengthSqr() > 1e-12f) ++stats.p_non_zero_records;
        records.push_back(record);
    }
    return records;
}

bool replaceLeavesFromRecords(
    PointGrid& target_grid,
    const std::vector<VDBPointRecord>& records,
    const std::unordered_set<
        initial_vdb_builder::VoxelKey,
        initial_vdb_builder::VoxelKeyHash>& expected_leaf_origins,
    const MapMetadata& metadata) {
    if (records.empty()) return expected_leaf_origins.empty();
    auto replacement_grid =
        VDBPointRecordBuilder().buildFromRecords(records, metadata);
    PointAttributeCompressionOptimizer().optimize(replacement_grid, metadata);

    std::size_t replaced = 0;
    for (auto leaf_iter = replacement_grid->tree().cbeginLeaf();
         leaf_iter; ++leaf_iter) {
        const auto origin = leaf_iter->origin();
        if (expected_leaf_origins.find(keyOf(origin)) ==
            expected_leaf_origins.end()) {
            return false;
        }
        const auto* replacement_leaf =
            replacement_grid->tree().probeConstLeaf(origin);
        if (!replacement_leaf) return false;
        target_grid.tree().addLeaf(new LeafNode(*replacement_leaf));
        ++replaced;
    }
    return replaced == expected_leaf_origins.size();
}

bool updateAffectedLeaves(
    const std::string& path,
    const std::vector<openvdb::Coord>& removed_voxels,
    const std::vector<AddedVoxelRecord>& added_voxels,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite,
    UpdateStatistics& stats) {
    try {
        openvdb::points::TypedAttributeArray<uint8_t>::registerType();
        const auto read_start = Clock::now();
        openvdb::io::File file(path);
        file.open();
        auto base = file.readGrid(metadata.grid_name);
        file.close();
        stats.vdb_read_seconds += elapsedSeconds(read_start);
        auto grid = openvdb::gridPtrCast<PointGrid>(base);
        if (!grid) {
            ++stats.failed_tiles;
            return false;
        }

        const auto groups = groupUpdatesByLeaf(removed_voxels, added_voxels);
        stats.affected_leaf_count += groups.size();
        VoxelHistorySorter sorter;
        std::vector<VDBPointRecord> replacement_records;
        replacement_records.reserve(removed_voxels.size() + added_voxels.size());
        std::unordered_set<
            initial_vdb_builder::VoxelKey,
            initial_vdb_builder::VoxelKeyHash> replacement_leaf_origins;
        replacement_leaf_origins.reserve(groups.size());
        for (const auto& [leaf_key, queues] : groups) {
            const openvdb::Coord leaf_origin(
                leaf_key.x, leaf_key.y, leaf_key.z);
            bool ok = true;
            const auto extract_start = Clock::now();
            auto records = extractLeafRecords(*grid, leaf_origin, stats, ok);
            stats.leaf_extract_seconds += elapsedSeconds(extract_start);
            stats.leaf_input_records += records.size();
            if (!ok || stats.p_non_zero_records != 0) {
                ++stats.failed_tiles;
                return false;
            }
            const auto sort_validate_start = Clock::now();
            if (!sorter.isSorted(records)) sorter.sortInPlace(records);
            VoxelHistoryValidationReport before;
            if (!VoxelHistoryValidator().validate(records, before)) {
                stats.history_order_error_voxels += before.order_error_voxels;
                stats.history_validation_failed_voxels += before.invalid_voxels;
                ++stats.failed_tiles;
                return false;
            }
            stats.leaf_sort_validate_seconds += elapsedSeconds(sort_validate_start);

            const auto update_start = Clock::now();
            auto update_result = TileStateUpdater().updateTileRecords(
                records, queues.removed_voxels, queues.added_voxels, update_time);
            stats.merge(update_result.statistics);
            stats.leaf_state_update_seconds += elapsedSeconds(update_start);
            if (!update_result.success) {
                ++stats.failed_tiles;
                return false;
            }
            stats.leaf_output_records += records.size();
            if (!records.empty()) {
                replacement_records.insert(
                    replacement_records.end(), records.begin(), records.end());
                replacement_leaf_origins.insert(leaf_key);
                ++stats.rebuilt_leaf_count;
            }
        }

        const auto rebuild_start = Clock::now();
        if (!replaceLeavesFromRecords(
                *grid, replacement_records,
                replacement_leaf_origins, metadata)) {
            ++stats.failed_tiles;
            return false;
        }
        stats.leaf_rebuild_seconds += elapsedSeconds(rebuild_start);

        SafeVDBOverwrite overwrite;
        const auto write_start = Clock::now();
        if (!overwrite.writeAndReplace(path, {grid}, backup_before_overwrite)) {
            ++stats.failed_tiles;
            return false;
        }
        stats.vdb_write_seconds += elapsedSeconds(write_start);
        ++stats.rewritten_vdb_files;
        stats.rewritten_vdb_paths.push_back(path);
        return true;
    } catch (const std::exception&) {
        ++stats.failed_tiles;
        return false;
    }
}

bool closeRemovedRecordsInPlace(
    const std::string& path,
    const std::vector<openvdb::Coord>& removed_voxels,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite,
    UpdateStatistics& stats) {
    if (removed_voxels.empty()) return true;
    try {
        openvdb::points::TypedAttributeArray<uint8_t>::registerType();
        const auto read_start = Clock::now();
        openvdb::io::File file(path);
        file.open();
        auto base = file.readGrid(metadata.grid_name);
        file.close();
        stats.vdb_read_seconds += elapsedSeconds(read_start);
        auto grid = openvdb::gridPtrCast<openvdb::points::PointDataGrid>(base);
        if (!grid) {
            ++stats.failed_tiles;
            return false;
        }

        std::unordered_map<
            initial_vdb_builder::VoxelKey, LatestCandidate,
            initial_vdb_builder::VoxelKeyHash> latest_by_voxel;
        latest_by_voxel.reserve(removed_voxels.size());
        for (const auto& voxel : removed_voxels) {
            latest_by_voxel.emplace(keyOf(voxel), LatestCandidate{});
        }
        const auto groups = groupUpdatesByLeaf(removed_voxels, {});
        stats.affected_leaf_count += groups.size();

        const auto scan_start = Clock::now();
        for (const auto& [leaf_key, queues] : groups) {
            (void)queues;
            const openvdb::Coord leaf_origin(
                leaf_key.x, leaf_key.y, leaf_key.z);
            const auto* leaf_ptr = grid->tree().probeConstLeaf(leaf_origin);
            if (!leaf_ptr) continue;
            const auto& leaf = *leaf_ptr;
            const auto p_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_P);
            const auto tb_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_BEGIN);
            const auto te_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_END);
            const auto invalid = openvdb::points::AttributeSet::INVALID_POS;
            if (p_index == invalid || tb_index == invalid || te_index == invalid) {
                ++stats.failed_tiles;
                return false;
            }
            const auto p = openvdb::points::AttributeHandle<openvdb::Vec3f>::create(
                leaf.constAttributeArray(p_index));
            const auto tb = openvdb::points::AttributeHandle<double>::create(
                leaf.constAttributeArray(tb_index));
            const auto te = openvdb::points::AttributeHandle<double>::create(
                leaf.constAttributeArray(te_index));
            for (auto point_iter = leaf.beginIndexOn(); point_iter; ++point_iter) {
                const auto point_index = *point_iter;
                ++stats.remove_fast_scanned_records;
                if (p->get(point_index).lengthSqr() > 1e-12f) {
                    ++stats.p_non_zero_records;
                }
                const auto found = latest_by_voxel.find(keyOf(point_iter.getCoord()));
                if (found == latest_by_voxel.end()) continue;
                auto& candidate = found->second;
                const double begin = tb->get(point_index);
                if (!candidate.found || begin > candidate.time_begin) {
                    candidate.found = true;
                    candidate.leaf_origin = leaf.origin();
                    candidate.point_index = point_index;
                    candidate.time_begin = begin;
                    candidate.time_end = te->get(point_index);
                }
            }
        }
        stats.remove_fast_scan_seconds += elapsedSeconds(scan_start);
        if (stats.p_non_zero_records != 0) {
            ++stats.failed_tiles;
            return false;
        }

        std::unordered_set<LeafPointKey, LeafPointKeyHash> records_to_close;
        records_to_close.reserve(removed_voxels.size());
        for (const auto& voxel : removed_voxels) {
            const auto found = latest_by_voxel.find(keyOf(voxel));
            if (found == latest_by_voxel.end() || !found->second.found) {
                ++stats.removed_no_history_points;
                continue;
            }
            const auto& latest = found->second;
            if (!std::isinf(latest.time_end)) {
                ++stats.removed_latest_not_active_points;
                continue;
            }
            if (!(latest.time_begin < update_time)) {
                ++stats.removed_time_conflict_points;
                continue;
            }
            records_to_close.insert(
                leafPointKey(latest.leaf_origin, latest.point_index));
        }
        if (records_to_close.empty()) return true;

        std::unordered_map<
            initial_vdb_builder::VoxelKey,
            std::unordered_set<openvdb::Index>,
            initial_vdb_builder::VoxelKeyHash> close_by_leaf;
        close_by_leaf.reserve(records_to_close.size());
        for (const auto& record : records_to_close) {
            close_by_leaf[{record.leaf_x, record.leaf_y, record.leaf_z}]
                .insert(record.index);
        }

        const auto write_attr_start = Clock::now();
        for (const auto& [leaf_key, point_indices] : close_by_leaf) {
            auto* leaf_ptr = grid->tree().probeLeaf(
                openvdb::Coord(leaf_key.x, leaf_key.y, leaf_key.z));
            if (!leaf_ptr) {
                ++stats.failed_tiles;
                return false;
            }
            auto& leaf = *leaf_ptr;
            const auto te_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_END);
            if (te_index == openvdb::points::AttributeSet::INVALID_POS) {
                ++stats.failed_tiles;
                return false;
            }
            auto te = openvdb::points::AttributeWriteHandle<double>::create(
                leaf.attributeArray(te_index));
            for (const auto point_index : point_indices) {
                te->set(point_index, update_time);
                ++stats.closed_records;
            }
        }
        stats.remove_fast_write_attributes_seconds += elapsedSeconds(write_attr_start);

        SafeVDBOverwrite overwrite;
        const auto write_start = Clock::now();
        if (!overwrite.writeAndReplace(path, {grid}, backup_before_overwrite)) {
            ++stats.failed_tiles;
            return false;
        }
        stats.vdb_write_seconds += elapsedSeconds(write_start);
        ++stats.rewritten_vdb_files;
        stats.rewritten_vdb_paths.push_back(path);
        return true;
    } catch (const std::exception&) {
        ++stats.failed_tiles;
        return false;
    }
}

} // namespace

UpdateStatistics updateOneVDBFile(
    const std::string& path,
    const std::vector<openvdb::Coord>& removed_voxels,
    const std::vector<AddedVoxelRecord>& added_voxels,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite) {
    UpdateStatistics stats;
    if (added_voxels.empty()) {
        closeRemovedRecordsInPlace(
            path, removed_voxels, metadata, update_time,
            backup_before_overwrite, stats);
        return stats;
    }
    // 局部 leaf 更新函数在每条失败路径都会累计 failed_tiles；旧的全 tile
    // fallback 因而不可达，且会在未来掩盖局部更新错误。保持失败即停止覆盖。
    if (!updateAffectedLeaves(
            path, removed_voxels, added_voxels, metadata, update_time,
            backup_before_overwrite, stats) &&
        stats.failed_tiles == 0) {
        ++stats.failed_tiles;
    }
    return stats;
}

} // namespace map_update
