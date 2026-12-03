// OpenVDB PointDataGrid 构建器：
// 将已经体素化、去重的全局整数坐标转换为 PointDataGrid，并附加时间和 RGB 属性。
// 点的 P 属性固定为零偏移，实际位置完全由所属体素坐标表达。

#include "initial_vdb_builder/vdb/PointDataGridBuilder.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointAttribute.h>
#include <openvdb/points/PointConversion.h>
#include <openvdb/tools/PointIndexGrid.h>

#include <limits>

namespace initial_vdb_builder {

PointDataGridBuilder::PointDataGridBuilder(const InitVDBConfig& config) : config_(config) {}

openvdb::points::PointDataGrid::Ptr PointDataGridBuilder::buildFromVoxelCoords(
    const std::vector<openvdb::Coord>& voxel_coords,
    double time_begin,
    double time_end,
    const std::vector<Rgb8>& colors) {
    CoordinateTransform coordinate(
        config_.origin_x, config_.origin_y, config_.origin_z,
        config_.voxel_size);
    std::vector<openvdb::Vec3d> positions;
    positions.reserve(voxel_coords.size());
    for (const auto& coord : voxel_coords) {
        positions.emplace_back(coordinate.voxelToWorld(coord));
    }

    openvdb::points::PointAttributeVector<openvdb::Vec3d> position_wrapper(positions);
    auto point_index_grid =
        openvdb::tools::createPointIndexGrid<openvdb::tools::PointIndexGrid>(
            position_wrapper, coordinate.transform());
    auto grid = openvdb::points::createPointDataGrid<
        openvdb::points::NullCodec, openvdb::points::PointDataGrid>(
            *point_index_grid, position_wrapper, coordinate.transform());
    grid->setName(config_.grid_name.empty() ? VDBSchema::GRID_POINTS : config_.grid_name);

    const bool has_point_colors = colors.size() == voxel_coords.size();
    std::vector<uint8_t> rgb_r, rgb_g, rgb_b;
    if (has_point_colors) {
        rgb_r.reserve(colors.size());
        rgb_g.reserve(colors.size());
        rgb_b.reserve(colors.size());
        for (const auto& color : colors) {
            rgb_r.push_back(color.r);
            rgb_g.push_back(color.g);
            rgb_b.push_back(color.b);
        }
    }

    auto& tree = grid->tree();
    openvdb::points::TypedAttributeArray<uint8_t>::registerType();
    openvdb::points::appendAttribute<double>(tree, VDBSchema::ATTR_TIME_BEGIN, time_begin);
    openvdb::points::appendAttribute<double>(tree, VDBSchema::ATTR_TIME_END, time_end);
    openvdb::points::appendAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_R, config_.rgb_r);
    openvdb::points::appendAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_G, config_.rgb_g);
    openvdb::points::appendAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_B, config_.rgb_b);
    if (has_point_colors) {
        openvdb::points::populateAttribute(
            tree, point_index_grid->tree(), VDBSchema::ATTR_RGB_R,
            openvdb::points::PointAttributeVector<uint8_t>(rgb_r));
        openvdb::points::populateAttribute(
            tree, point_index_grid->tree(), VDBSchema::ATTR_RGB_G,
            openvdb::points::PointAttributeVector<uint8_t>(rgb_g));
        openvdb::points::populateAttribute(
            tree, point_index_grid->tree(), VDBSchema::ATTR_RGB_B,
            openvdb::points::PointAttributeVector<uint8_t>(rgb_b));
    }

    openvdb::points::collapseAttribute<openvdb::Vec3f>(
        tree, VDBSchema::ATTR_P, openvdb::Vec3f(0.0f));
    openvdb::points::collapseAttribute<double>(tree, VDBSchema::ATTR_TIME_BEGIN, time_begin);
    openvdb::points::collapseAttribute<double>(tree, VDBSchema::ATTR_TIME_END, time_end);
    if (!has_point_colors) {
        openvdb::points::collapseAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_R, config_.rgb_r);
        openvdb::points::collapseAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_G, config_.rgb_g);
        openvdb::points::collapseAttribute<uint8_t>(tree, VDBSchema::ATTR_RGB_B, config_.rgb_b);
    } else {
        openvdb::points::compactAttributes(tree);
    }
    return grid;
}

} // namespace initial_vdb_builder
