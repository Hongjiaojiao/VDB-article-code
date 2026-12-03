// VDB 完整性检查器：
// 打开指定 VDB 文件并验证 Grid 是否存在、类型和体素尺寸是否正确，
// 同时逐点检查必需属性、P 零偏移、time_end 正无穷、RGB 可读性，
// 以及“每个体素最多一个点”的约束，并统计文件中的总点数。

#include "initial_vdb_builder/vdb/VDBInspector.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/VoxelKeyHash.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/io/File.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointCount.h>
#include <openvdb/points/PointDataGrid.h>

#include <cmath>
#include <limits>
#include <sstream>
#include <unordered_map>

namespace initial_vdb_builder {

namespace {
bool hasAttribute(const openvdb::points::PointDataGrid& grid, const std::string& name) {
    auto leaf = grid.tree().cbeginLeaf();
    // 空 Grid 没有 leaf，也没有实际点需要违反属性约束。
    if (!leaf) return true;
    return leaf->attributeSet().find(name) != openvdb::points::AttributeSet::INVALID_POS;
}
}

VDBInspectionResult VDBInspector::inspectFile(const std::string& path, const InitVDBConfig& config) const {
    VDBInspectionResult result;
    try {
        // 自定义/非默认属性类型在反序列化前必须注册，否则 uint8 RGB 属性无法读取。
        openvdb::points::TypedAttributeArray<uint8_t>::registerType();
        openvdb::io::File file(path);
        file.open();
        result.file_open = true;
        openvdb::GridBase::Ptr base = file.readGrid(config.grid_name);
        file.close();
        result.grid_exists = static_cast<bool>(base);
        if (!base) return result;
        auto grid = openvdb::gridPtrCast<openvdb::points::PointDataGrid>(base);
        result.grid_is_point_data = static_cast<bool>(grid);
        if (!grid) return result;

        const auto voxel = grid->transform().voxelSize();
        result.voxel_size_pass = std::abs(voxel[0] - config.voxel_size) < 1e-9 &&
                                 std::abs(voxel[1] - config.voxel_size) < 1e-9 &&
                                 std::abs(voxel[2] - config.voxel_size) < 1e-9;
        const auto world_origin =
            grid->transform().indexToWorld(openvdb::Vec3d(0.0));
        result.transform_origin_pass =
            std::abs(world_origin.x() - config.origin_x) < 1e-9 &&
            std::abs(world_origin.y() - config.origin_y) < 1e-9 &&
            std::abs(world_origin.z() - config.origin_z) < 1e-9;
        CoordinateTransform expected_transform(
            config.origin_x, config.origin_y, config.origin_z,
            config.voxel_size);
        const openvdb::Coord probe(13, -17, 29);
        const auto probe_world =
            grid->transform().indexToWorld(probe.asVec3d());
        result.transform_roundtrip_pass =
            expected_transform.worldToVoxel(
                probe_world.x(), probe_world.y(), probe_world.z()) == probe;
        result.attributes_pass = hasAttribute(*grid, VDBSchema::ATTR_P) &&
                                 hasAttribute(*grid, VDBSchema::ATTR_TIME_BEGIN) &&
                                 hasAttribute(*grid, VDBSchema::ATTR_TIME_END) &&
                                 hasAttribute(*grid, VDBSchema::ATTR_RGB_R) &&
                                 hasAttribute(*grid, VDBSchema::ATTR_RGB_G) &&
                                 hasAttribute(*grid, VDBSchema::ATTR_RGB_B);

        bool p_ok = true;
        bool time_end_ok = true;
        // 统计每个激活体素中的点数，用于验证构建约束。
        std::unordered_map<VoxelKey, std::size_t, VoxelKeyHash> voxel_counts;
        std::size_t count = 0;
        for (auto leaf_iter = grid->tree().cbeginLeaf(); leaf_iter; ++leaf_iter) {
            ++result.leaf_node_count;
            const auto& leaf = *leaf_iter;
            const auto p_idx = leaf.attributeSet().find(VDBSchema::ATTR_P);
            const auto tb_idx = leaf.attributeSet().find(VDBSchema::ATTR_TIME_BEGIN);
            const auto te_idx = leaf.attributeSet().find(VDBSchema::ATTR_TIME_END);
            const auto r_idx = leaf.attributeSet().find(VDBSchema::ATTR_RGB_R);
            const auto g_idx = leaf.attributeSet().find(VDBSchema::ATTR_RGB_G);
            const auto b_idx = leaf.attributeSet().find(VDBSchema::ATTR_RGB_B);
            if (p_idx == openvdb::points::AttributeSet::INVALID_POS ||
                tb_idx == openvdb::points::AttributeSet::INVALID_POS ||
                te_idx == openvdb::points::AttributeSet::INVALID_POS ||
                r_idx == openvdb::points::AttributeSet::INVALID_POS ||
                g_idx == openvdb::points::AttributeSet::INVALID_POS ||
                b_idx == openvdb::points::AttributeSet::INVALID_POS) {
                result.attributes_pass = false;
                continue;
            }
            auto p_handle = openvdb::points::AttributeHandle<openvdb::Vec3f>::create(leaf.constAttributeArray(p_idx));
            auto tb_handle = openvdb::points::AttributeHandle<double>::create(leaf.constAttributeArray(tb_idx));
            auto te_handle = openvdb::points::AttributeHandle<double>::create(leaf.constAttributeArray(te_idx));
            auto r_handle = openvdb::points::AttributeHandle<uint8_t>::create(leaf.constAttributeArray(r_idx));
            auto g_handle = openvdb::points::AttributeHandle<uint8_t>::create(leaf.constAttributeArray(g_idx));
            auto b_handle = openvdb::points::AttributeHandle<uint8_t>::create(leaf.constAttributeArray(b_idx));
            for (auto index_iter = leaf.beginIndexOn(); index_iter; ++index_iter) {
                const auto coord = index_iter.getCoord();
                ++voxel_counts[VoxelKey{coord.x(), coord.y(), coord.z()}];
                const auto index = *index_iter;
                const auto p = p_handle->get(index);
                if (p.lengthSqr() > 1e-12f) {
                    p_ok = false;
                    ++result.p_nonzero_records;
                } else {
                    ++result.p_zero_records;
                }
                const double time_begin = tb_handle->get(index);
                const double time_end = te_handle->get(index);
                if (!std::isfinite(time_begin) || !std::isinf(time_end) || time_end < 0.0) {
                    time_end_ok = false;
                    ++result.invalid_time_records;
                } else {
                    ++result.initial_active_records;
                }
                const auto world = expected_transform.voxelToWorld(coord);
                if (expected_transform.worldToVoxel(world.x(), world.y(), world.z()) != coord) {
                    ++result.roundtrip_failure_voxels;
                }
                if (r_handle->get(index) != 255 || g_handle->get(index) != 255 ||
                    b_handle->get(index) != 255) {
                    ++result.colored_records;
                }
                ++count;
            }
        }
        result.p_zero_offset_pass = p_ok;
        result.time_end_infinity_pass = time_end_ok;
        result.rgb_attributes_pass = result.attributes_pass;
        result.max_one_point_per_voxel_pass = true;
        for (const auto& entry : voxel_counts) {
            if (entry.second > 1) {
                result.max_one_point_per_voxel_pass = false;
                break;
            }
        }
        result.point_count = count;
        result.checked_voxels = voxel_counts.size();
    } catch (const std::exception& e) {
        result.message = e.what();
    }
    return result;
}

} // namespace initial_vdb_builder
