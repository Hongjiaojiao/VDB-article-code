#include "vdb_query/native/VDBNativePointQueryReader.h"

#include "vdb_query/config/VDBQueryConfig.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"
#include "vdb_query/filter/TimeStateFilter.h"

#include <openvdb/io/File.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointDataGrid.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iterator>
#include <map>
#include <stdexcept>
#include <vector>

namespace vdb_query {
namespace {

// 查询模块只读 PointDataGrid，不转换成 VDBPointRecord。
// 这样可以直接利用 OpenVDB leaf 和 AttributeHandle 遍历属性，减少中间结构。
constexpr const char* kTimeBeginAttribute = "time_begin";
constexpr const char* kTimeEndAttribute = "time_end";

using Clock = std::chrono::steady_clock;

double elapsed(const Clock::time_point& start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

struct PointAttributeIndices {
    std::size_t time_begin;
    std::size_t time_end;
    std::size_t rgb_r;
    std::size_t rgb_g;
    std::size_t rgb_b;
};

struct XYBounds {
    double min_x;
    double max_x;
    double min_y;
    double max_y;
};

PointAttributeIndices requiredPointAttributeIndices(
    const openvdb::points::PointDataGrid::TreeType::LeafNodeType& leaf) {
    const auto time_begin = leaf.attributeSet().find(kTimeBeginAttribute);
    const auto time_end = leaf.attributeSet().find(kTimeEndAttribute);
    const auto rgb_r = leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_R);
    const auto rgb_g = leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_G);
    const auto rgb_b = leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_B);
    const auto invalid = openvdb::points::AttributeSet::INVALID_POS;
    if (time_begin == invalid || time_end == invalid ||
        rgb_r == invalid || rgb_g == invalid || rgb_b == invalid) {
        throw std::runtime_error(
            "PointDataGrid is missing time or RGB attributes");
    }
    return {time_begin, time_end, rgb_r, rgb_g, rgb_b};
}

XYBounds leafWorldXYBounds(
    const openvdb::points::PointDataGrid::TreeType::LeafNodeType& leaf,
    const initial_vdb_builder::CoordinateTransform& transform) {
    using LeafNode =
        openvdb::points::PointDataGrid::TreeType::LeafNodeType;
    const auto origin = leaf.origin();
    const openvdb::Coord max_coord(
        origin.x() + LeafNode::DIM - 1,
        origin.y() + LeafNode::DIM - 1,
        origin.z());
    const auto a = transform.voxelToWorld(origin);
    const auto b = transform.voxelToWorld({origin.x(), max_coord.y(), origin.z()});
    const auto c = transform.voxelToWorld({max_coord.x(), origin.y(), origin.z()});
    const auto d = transform.voxelToWorld(max_coord);
    return {
        std::min({a.x(), b.x(), c.x(), d.x()}),
        std::max({a.x(), b.x(), c.x(), d.x()}),
        std::min({a.y(), b.y(), c.y(), d.y()}),
        std::max({a.y(), b.y(), c.y(), d.y()})};
}

bool intersectsXYRange(const XYBounds& bounds, const XYRangeFilter& filter) {
    const auto& range = filter.range();
    return bounds.max_x >= range.min_x && bounds.min_x <= range.max_x &&
           bounds.max_y >= range.min_y && bounds.min_y <= range.max_y;
}

bool intersectsCircle(const XYBounds& bounds, const CircleRangeFilter& filter) {
    const auto& range = filter.range();
    double dx = 0.0;
    if (range.center_x < bounds.min_x) {
        dx = bounds.min_x - range.center_x;
    } else if (range.center_x > bounds.max_x) {
        dx = range.center_x - bounds.max_x;
    }
    double dy = 0.0;
    if (range.center_y < bounds.min_y) {
        dy = bounds.min_y - range.center_y;
    } else if (range.center_y > bounds.max_y) {
        dy = range.center_y - bounds.max_y;
    }
    return dx * dx + dy * dy <=
           range.radius_meter * range.radius_meter;
}

bool leafMayIntersectSpatialFilters(
    const openvdb::points::PointDataGrid::TreeType::LeafNodeType& leaf,
    const initial_vdb_builder::CoordinateTransform& transform,
    const std::optional<XYRangeFilter>& xy_filter,
    const std::optional<CircleRangeFilter>& circle_filter) {
    if (!xy_filter && !circle_filter) return true;
    const auto bounds = leafWorldXYBounds(leaf, transform);
    if (xy_filter && !intersectsXYRange(bounds, *xy_filter)) return false;
    if (circle_filter && !intersectsCircle(bounds, *circle_filter)) return false;
    return true;
}

bool spatialPass(
    double x,
    double y,
    const std::optional<XYRangeFilter>& xy_filter,
    const std::optional<CircleRangeFilter>& circle_filter) {
    if (xy_filter && !xy_filter->pass(x, y)) return false;
    if (circle_filter && !circle_filter->pass(x, y)) return false;
    return true;
}

} // namespace

QueryResult VDBNativePointQueryReader::queryFile(
    const std::string& vdb_path,
    const QueryTime& query_time,
    const map_update::MapMetadata& metadata,
    const initial_vdb_builder::CoordinateTransform& transform,
    const std::optional<XYRangeFilter>& xy_filter,
    const std::optional<CircleRangeFilter>& circle_filter) const {
    return scanFile(
        vdb_path, query_time, metadata, transform, xy_filter, circle_filter,
        true);
}

QueryResult VDBNativePointQueryReader::scanFile(
    const std::string& vdb_path,
    const QueryTime& query_time,
    const map_update::MapMetadata& metadata,
    const initial_vdb_builder::CoordinateTransform& transform,
    const std::optional<XYRangeFilter>& xy_filter,
    const std::optional<CircleRangeFilter>& circle_filter,
    bool collect_points,
    const PointConsumer& point_consumer) const {
    QueryResult result;
    result.statistics.query_time_mode = toString(query_time.mode);
    result.statistics.query_time_timestamp = query_time.timestamp;
    result.statistics.window_start_timestamp =
        query_time.window_start_timestamp;
    result.statistics.window_end_timestamp =
        query_time.window_end_timestamp;
    if (!std::filesystem::is_regular_file(vdb_path)) {
        result.message = "VDB file does not exist: " + vdb_path;
        return result;
    }

    try {
        openvdb::points::PointDataGrid::Ptr grid;
        {
            const auto start = Clock::now();
            openvdb::io::File file(vdb_path);
            file.open();
            auto base = file.readGrid(metadata.grid_name);
            file.close();
            result.statistics.timing.vdb_open_seconds += elapsed(start);
            if (!base) {
                result.message = "grid '" + metadata.grid_name +
                    "' does not exist in " + vdb_path;
                return result;
            }
            grid = openvdb::gridPtrCast<openvdb::points::PointDataGrid>(base);
            if (!grid) {
                result.message = "grid '" + metadata.grid_name +
                    "' is not PointDataGrid in " + vdb_path;
                return result;
            }
        }

        const TimeStateFilter time_filter;
        const auto traversal_start = Clock::now();
        // 空间候选按 voxel 分组后才读取时间属性。leaf_points 只保存当前
        // leaf/batch，流式模式不会保留全量输出点。
        std::vector<QueryResultPoint> leaf_points;
        for (auto leaf_iter = grid->tree().cbeginLeaf(); leaf_iter; ++leaf_iter) {
            const auto& leaf = *leaf_iter;
            ++result.statistics.scanned_leaf_nodes;
            const auto spatial_start = Clock::now();
            const bool leaf_may_intersect_spatial =
                leafMayIntersectSpatialFilters(
                    leaf, transform, xy_filter, circle_filter);
            if (!leaf_may_intersect_spatial) {
                result.statistics.timing.spatial_candidate_seconds +=
                    elapsed(spatial_start);
                continue;
            }
            ++result.statistics.spatial_candidate_leaf_nodes;

            std::map<openvdb::Coord, std::vector<openvdb::Index64>> records_by_voxel;
            for (auto point_iter = leaf.beginIndexOn(); point_iter; ++point_iter) {
                records_by_voxel[point_iter.getCoord()].push_back(
                    static_cast<openvdb::Index64>(*point_iter));
            }

            std::vector<std::pair<openvdb::Coord, std::vector<openvdb::Index64>>>
                candidate_voxels;
            candidate_voxels.reserve(records_by_voxel.size());
            for (auto& [voxel, record_indices] : records_by_voxel) {
                const auto world = transform.voxelToWorld(voxel);
                if (!spatialPass(world.x(), world.y(), xy_filter, circle_filter)) {
                    continue;
                }
                ++result.statistics.spatial_candidate_voxels;
                result.statistics.spatial_candidate_records += record_indices.size();
                candidate_voxels.emplace_back(voxel, std::move(record_indices));
            }
            result.statistics.timing.spatial_candidate_seconds += elapsed(spatial_start);

            const auto indices = requiredPointAttributeIndices(leaf);
            const auto time_end =
                openvdb::points::AttributeHandle<double>::create(
                    leaf.constAttributeArray(indices.time_end));
            const auto rgb_r = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(indices.rgb_r));
            const auto rgb_g = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(indices.rgb_g));
            const auto rgb_b = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(indices.rgb_b));
            const bool is_current_active =
                query_time.mode == QueryTimeMode::CurrentActive;
            const bool is_change_window =
                query_time.mode == QueryTimeMode::ChangeWindowAdded ||
                query_time.mode == QueryTimeMode::ChangeWindowRemoved;
            openvdb::points::AttributeHandle<double>::Ptr time_begin;
            if (!is_current_active) {
                time_begin = openvdb::points::AttributeHandle<double>::create(
                    leaf.constAttributeArray(indices.time_begin));
            }
            leaf_points.clear();
            {
                const auto start = Clock::now();
                for (const auto& [voxel, record_indices] : candidate_voxels) {
                    if (is_change_window) {
                        uint64_t active_at_start = 0;
                        uint64_t active_at_end = 0;
                        openvdb::Index64 active_start_index = 0;
                        openvdb::Index64 active_end_index = 0;
                        for (const auto point_index : record_indices) {
                            ++result.statistics.time_tested_records;
                            const double begin = time_begin->get(point_index);
                            const double end = time_end->get(point_index);
                            if (TimeStateFilter::activeAt(
                                    begin, end,
                                    query_time.window_start_timestamp)) {
                                ++active_at_start;
                                active_start_index = point_index;
                            }
                            if (TimeStateFilter::activeAt(
                                    begin, end,
                                    query_time.window_end_timestamp)) {
                                ++active_at_end;
                                active_end_index = point_index;
                            }
                        }
                        if (active_at_start > 1 || active_at_end > 1) {
                            ++result.statistics.multiple_valid_record_voxels;
                        }
                        const bool selected =
                            query_time.mode == QueryTimeMode::ChangeWindowAdded
                                ? (active_at_start == 0 && active_at_end == 1)
                                : (active_at_start == 1 && active_at_end == 0);
                        if (!selected) {
                            ++result.statistics.candidate_voxels_without_valid_record;
                            continue;
                        }
                        ++result.statistics.candidate_voxels_with_valid_record;
                        ++result.statistics.time_valid_records;
                        ++result.statistics.output_points;
                        if (collect_points || point_consumer) {
                            const auto world = transform.voxelToWorld(voxel);
                            const auto color_index =
                                query_time.mode == QueryTimeMode::ChangeWindowAdded
                                    ? active_end_index
                                    : active_start_index;
                            leaf_points.push_back({
                                static_cast<float>(world.x()),
                                static_cast<float>(world.y()),
                                static_cast<float>(world.z()),
                                rgb_r->get(color_index),
                                rgb_g->get(color_index),
                                rgb_b->get(color_index)});
                        }
                        continue;
                    }
                    std::uint64_t valid_records = 0;
                    for (const auto point_index : record_indices) {
                        ++result.statistics.time_tested_records;
                        bool time_pass = false;
                        if (is_current_active) {
                            const double end = time_end->get(point_index);
                            time_pass = std::isinf(end) && end > 0.0;
                        } else {
                            time_pass = time_filter.pass(
                                time_begin->get(point_index),
                                time_end->get(point_index),
                                query_time);
                        }
                        if (!time_pass) continue;
                        ++valid_records;
                        ++result.statistics.time_valid_records;
                        ++result.statistics.output_points;
                        if (collect_points || point_consumer) {
                            const auto world = transform.voxelToWorld(voxel);
                            leaf_points.push_back({
                                static_cast<float>(world.x()),
                                static_cast<float>(world.y()),
                                static_cast<float>(world.z()),
                                rgb_r->get(point_index),
                                rgb_g->get(point_index),
                                rgb_b->get(point_index)});
                        }
                    }
                    if (valid_records == 0) {
                        ++result.statistics.candidate_voxels_without_valid_record;
                    } else {
                        ++result.statistics.candidate_voxels_with_valid_record;
                        if (valid_records > 1) {
                            ++result.statistics.multiple_valid_record_voxels;
                        }
                    }
                }
                result.statistics.timing.time_filter_seconds += elapsed(start);
            }

            {
                const auto start = Clock::now();
                if (collect_points) {
                    result.points.insert(
                        result.points.end(),
                        std::make_move_iterator(leaf_points.begin()),
                        std::make_move_iterator(leaf_points.end()));
                    result.statistics.peak_buffer_points = std::max<uint64_t>(
                        result.statistics.peak_buffer_points,
                        result.points.size());
                }
                if (point_consumer) {
                    for (const auto& point : leaf_points) {
                        if (!point_consumer(point)) {
                            result.message = "point consumer rejected output point";
                            return result;
                        }
                    }
                    result.statistics.peak_buffer_points = std::max<uint64_t>(
                        result.statistics.peak_buffer_points,
                        leaf_points.size());
                }
                result.statistics.timing.result_collect_seconds += elapsed(start);
            }
        }
        result.statistics.timing.native_traversal_seconds +=
            elapsed(traversal_start);
        if (collect_points) result.statistics.output_points = result.points.size();
        result.statistics.scanned_vdb_files = 1;
        result.ok = true;
        return result;
    } catch (const std::exception& e) {
        result.message = e.what();
        return result;
    }
}

} // namespace vdb_query
