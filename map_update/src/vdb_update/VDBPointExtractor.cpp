// VDB 历史记录提取器：
// 打开已有 PointDataGrid，逐 leaf/逐点读取全局 voxel_coord、P、time_begin/time_end 和 RGB，
// 恢复为便于排序、校验和更新的 VDBPointRecord 数组，不改变文件中的实际记录顺序。

#include "map_update/vdb_update/VDBPointExtractor.h"

#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/io/File.h>
#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointDataGrid.h>

namespace map_update {

std::vector<VDBPointRecord> VDBPointExtractor::extractRecords(
    const std::string& vdb_path,
    const std::string& grid_name) {
    last_error_.clear();
    std::vector<VDBPointRecord> records;
    try {
        // RGB 使用 uint8，自定义属性类型必须在 VDB 反序列化前注册。
        openvdb::points::TypedAttributeArray<uint8_t>::registerType();
        openvdb::io::File file(vdb_path);
        file.open();
        auto base = file.readGrid(grid_name);
        file.close();
        auto grid = openvdb::gridPtrCast<openvdb::points::PointDataGrid>(base);
        if (!grid) {
            last_error_ = "grid is missing or is not PointDataGrid: " + grid_name;
            return {};
        }
        for (auto leaf_iter = grid->tree().cbeginLeaf(); leaf_iter; ++leaf_iter) {
            const auto& leaf = *leaf_iter;
            const auto p_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_P);
            const auto tb_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_BEGIN);
            const auto te_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_TIME_END);
            const auto r_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_R);
            const auto g_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_G);
            const auto b_index =
                leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_B);
            // 缺少任一 Schema 属性都无法安全维护完整历史，直接中止该文件。
            const auto invalid = openvdb::points::AttributeSet::INVALID_POS;
            if (p_index == invalid || tb_index == invalid || te_index == invalid ||
                r_index == invalid || g_index == invalid || b_index == invalid) {
                last_error_ = "required point attribute is missing in " + vdb_path;
                return {};
            }
            const auto p = openvdb::points::AttributeHandle<openvdb::Vec3f>::create(
                leaf.constAttributeArray(p_index));
            const auto tb = openvdb::points::AttributeHandle<double>::create(
                leaf.constAttributeArray(tb_index));
            const auto te = openvdb::points::AttributeHandle<double>::create(
                leaf.constAttributeArray(te_index));
            const auto r = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(r_index));
            const auto g = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(g_index));
            const auto b = openvdb::points::AttributeHandle<uint8_t>::create(
                leaf.constAttributeArray(b_index));
            for (auto point_iter = leaf.beginIndexOn(); point_iter; ++point_iter) {
                const auto index = *point_iter;
                const auto offset = p->get(index);
                VDBPointRecord record;
                record.voxel_coord = point_iter.getCoord();
                record.px = offset.x();
                record.py = offset.y();
                record.pz = offset.z();
                record.time_begin = tb->get(index);
                record.time_end = te->get(index);
                record.rgb_r = r->get(index);
                record.rgb_g = g->get(index);
                record.rgb_b = b->get(index);
                records.push_back(record);
            }
        }
    } catch (const std::exception& e) {
        last_error_ = e.what();
        records.clear();
    }
    return records;
}

} // namespace map_update
