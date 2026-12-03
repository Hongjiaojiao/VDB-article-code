// VDBPointRecord 重建器：
// 将已按 voxel/time 排序的历史 records 重建为 PointDataGrid。
// 所有记录继续使用全局体素坐标和 metadata.voxel_size 的统一 Transform，
// 并按 PointIndexGrid 建立的点顺序写回 time_begin、time_end 与 RGB 属性。

#include "map_update/vdb_update/VDBPointRecordBuilder.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointAttribute.h>
#include <openvdb/points/PointConversion.h>
#include <openvdb/tools/PointIndexGrid.h>

namespace map_update {

openvdb::points::PointDataGrid::Ptr VDBPointRecordBuilder::buildFromRecords(
    const std::vector<VDBPointRecord>& records,
    const MapMetadata& metadata) const {
    // 并行数组与 records 保持一一对应，供 populateAttribute 按 PointIndexGrid 映射写入。
    std::vector<openvdb::Vec3d> positions;
    std::vector<double> time_begin, time_end;
    std::vector<uint8_t> rgb_r, rgb_g, rgb_b;
    positions.reserve(records.size());
    time_begin.reserve(records.size());
    time_end.reserve(records.size());
    rgb_r.reserve(records.size());
    rgb_g.reserve(records.size());
    rgb_b.reserve(records.size());
    initial_vdb_builder::CoordinateTransform coordinate(
        metadata.origin_x, metadata.origin_y, metadata.origin_z,
        metadata.voxel_size);
    for (const auto& record : records) {
        positions.emplace_back(coordinate.voxelToWorld(record.voxel_coord));
        time_begin.push_back(record.time_begin);
        time_end.push_back(record.time_end);
        rgb_r.push_back(record.rgb_r);
        rgb_g.push_back(record.rgb_g);
        rgb_b.push_back(record.rgb_b);
    }

    // 严格复用初始地图 metadata 定义的 Transform。
    openvdb::points::PointAttributeVector<openvdb::Vec3d> position_wrapper(positions);
    auto point_index_grid =
        openvdb::tools::createPointIndexGrid<openvdb::tools::PointIndexGrid>(
            position_wrapper, coordinate.transform());
    auto grid = openvdb::points::createPointDataGrid<
        openvdb::points::NullCodec, openvdb::points::PointDataGrid>(
            *point_index_grid, position_wrapper, coordinate.transform());
    grid->setName(metadata.grid_name);

    // createPointDataGrid 已创建 P，下面补齐地图更新需要的时间和颜色属性。
    auto& tree = grid->tree();
    openvdb::points::TypedAttributeArray<uint8_t>::registerType();
    openvdb::points::appendAttribute<double>(
        tree, initial_vdb_builder::VDBSchema::ATTR_TIME_BEGIN);
    openvdb::points::appendAttribute<double>(
        tree, initial_vdb_builder::VDBSchema::ATTR_TIME_END);
    openvdb::points::appendAttribute<uint8_t>(
        tree, initial_vdb_builder::VDBSchema::ATTR_RGB_R);
    openvdb::points::appendAttribute<uint8_t>(
        tree, initial_vdb_builder::VDBSchema::ATTR_RGB_G);
    openvdb::points::appendAttribute<uint8_t>(
        tree, initial_vdb_builder::VDBSchema::ATTR_RGB_B);

    openvdb::points::populateAttribute(
        tree, point_index_grid->tree(),
        initial_vdb_builder::VDBSchema::ATTR_TIME_BEGIN,
        openvdb::points::PointAttributeVector<double>(time_begin));
    openvdb::points::populateAttribute(
        tree, point_index_grid->tree(),
        initial_vdb_builder::VDBSchema::ATTR_TIME_END,
        openvdb::points::PointAttributeVector<double>(time_end));
    openvdb::points::populateAttribute(
        tree, point_index_grid->tree(),
        initial_vdb_builder::VDBSchema::ATTR_RGB_R,
        openvdb::points::PointAttributeVector<uint8_t>(rgb_r));
    openvdb::points::populateAttribute(
        tree, point_index_grid->tree(),
        initial_vdb_builder::VDBSchema::ATTR_RGB_G,
        openvdb::points::PointAttributeVector<uint8_t>(rgb_g));
    openvdb::points::populateAttribute(
        tree, point_index_grid->tree(),
        initial_vdb_builder::VDBSchema::ATTR_RGB_B,
        openvdb::points::PointAttributeVector<uint8_t>(rgb_b));
    return grid;
}

} // namespace map_update
