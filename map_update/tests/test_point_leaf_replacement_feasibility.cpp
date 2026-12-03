#include "TestHelpers.h"

#include "initial_vdb_builder/vdb/VDBWriter.h"
#include "map_update/history/VoxelHistorySorter.h"
#include "map_update/model/VDBPointRecord.h"
#include "map_update/vdb_update/VDBPointExtractor.h"
#include "map_update/vdb_update/VDBPointRecordBuilder.h"

#include <openvdb/points/PointDataGrid.h>

#include <cassert>
#include <cmath>
#include <filesystem>
#include <vector>

namespace {

map_update::VDBPointRecord record(
    const openvdb::Coord& coord,
    double time_begin,
    double time_end = std::numeric_limits<double>::infinity()) {
    map_update::VDBPointRecord value;
    value.voxel_coord = coord;
    value.time_begin = time_begin;
    value.time_end = time_end;
    return value;
}

std::vector<map_update::VDBPointRecord> extractSorted(
    const std::filesystem::path& path) {
    map_update::VDBPointExtractor extractor;
    auto records = extractor.extractRecords(path.string(), "points");
    assert(extractor.lastError().empty());
    map_update::VoxelHistorySorter().sortInPlace(records);
    return records;
}

bool sameRecord(
    const map_update::VDBPointRecord& a,
    const map_update::VDBPointRecord& b) {
    const auto sameDouble = [](double x, double y) {
        if (std::isinf(x) || std::isinf(y)) return std::isinf(x) && std::isinf(y);
        return std::abs(x - y) < 1e-12;
    };
    return a.voxel_coord == b.voxel_coord &&
           sameDouble(a.time_begin, b.time_begin) &&
           sameDouble(a.time_end, b.time_end) &&
           std::abs(a.px - b.px) < 1e-6 &&
           std::abs(a.py - b.py) < 1e-6 &&
           std::abs(a.pz - b.pz) < 1e-6 &&
           a.rgb_r == b.rgb_r &&
           a.rgb_g == b.rgb_g &&
           a.rgb_b == b.rgb_b;
}

void assertSameRecords(
    const std::vector<map_update::VDBPointRecord>& actual,
    const std::vector<map_update::VDBPointRecord>& expected) {
    assert(actual.size() == expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i) {
        assert(sameRecord(actual[i], expected[i]));
    }
}

} // namespace

int main() {
    openvdb::initialize();
    if (!openvdb::points::PointDataGrid::isRegistered()) {
        openvdb::points::PointDataGrid::registerGrid();
    }
    openvdb::points::TypedAttributeArray<uint8_t>::registerType();

    const auto dir = test_helpers::tempDir("point_leaf_replacement");
    const auto metadata = test_helpers::metadata();

    // PointDataGrid 默认 leaf 边长为 8 个 voxel。
    // (1,1,1), (2,2,2), (3,3,3) 位于 leaf origin (0,0,0)；
    // (16,0,0) 位于另一个 leaf origin (16,0,0)，用于验证未受影响 leaf 不变。
    const std::vector<map_update::VDBPointRecord> original_records{
        record({1, 1, 1}, 100.0),
        record({2, 2, 2}, 90.0),
        record({16, 0, 0}, 80.0)};
    const std::vector<map_update::VDBPointRecord> replacement_leaf_records{
        record({1, 1, 1}, 100.0, 200.0),
        record({1, 1, 1}, 200.0),
        record({2, 2, 2}, 90.0),
        record({3, 3, 3}, 200.0)};
    const std::vector<map_update::VDBPointRecord> full_rebuild_records{
        record({1, 1, 1}, 100.0, 200.0),
        record({1, 1, 1}, 200.0),
        record({2, 2, 2}, 90.0),
        record({3, 3, 3}, 200.0),
        record({16, 0, 0}, 80.0)};

    auto original_grid =
        map_update::VDBPointRecordBuilder().buildFromRecords(
            original_records, metadata);
    auto replacement_grid =
        map_update::VDBPointRecordBuilder().buildFromRecords(
            replacement_leaf_records, metadata);
    auto full_rebuild_grid =
        map_update::VDBPointRecordBuilder().buildFromRecords(
            full_rebuild_records, metadata);

    auto replacement_leaf_iter = replacement_grid->tree().cbeginLeaf();
    assert(replacement_leaf_iter);
    const auto replacement_origin = replacement_leaf_iter->origin();
    ++replacement_leaf_iter;
    assert(!replacement_leaf_iter);
    assert(replacement_origin == openvdb::Coord(0, 0, 0));

    using LeafNode = openvdb::points::PointDataGrid::TreeType::LeafNodeType;
    const auto* replacement_leaf =
        replacement_grid->tree().probeConstLeaf(openvdb::Coord(1, 1, 1));
    assert(replacement_leaf);
    original_grid->tree().addLeaf(new LeafNode(*replacement_leaf));

    const auto replaced_path = dir / "leaf_replaced.vdb";
    const auto full_path = dir / "full_rebuild.vdb";
    assert(initial_vdb_builder::VDBWriter().write(
        replaced_path.string(), {original_grid}));
    assert(initial_vdb_builder::VDBWriter().write(
        full_path.string(), {full_rebuild_grid}));

    const auto replaced = extractSorted(replaced_path);
    const auto full = extractSorted(full_path);
    assertSameRecords(replaced, full);

    bool untouched_leaf_preserved = false;
    bool added_same_voxel_history = false;
    for (const auto& item : replaced) {
        if (item.voxel_coord == openvdb::Coord(16, 0, 0) &&
            item.time_begin == 80.0 && std::isinf(item.time_end)) {
            untouched_leaf_preserved = true;
        }
        if (item.voxel_coord == openvdb::Coord(1, 1, 1) &&
            item.time_begin == 200.0 && std::isinf(item.time_end)) {
            added_same_voxel_history = true;
        }
    }
    assert(untouched_leaf_preserved);
    assert(added_same_voxel_history);
}
