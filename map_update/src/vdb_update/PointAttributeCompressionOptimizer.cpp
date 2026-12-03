// PointDataGrid 属性压缩优化器：
// 在不改变历史时间属性的前提下，将恒为零的 P 折叠为常量；
// 仅当逐点确认 RGB 全部一致时才折叠三个颜色属性，最后调用通用 compactAttributes。

#include "map_update/vdb_update/PointAttributeCompressionOptimizer.h"

#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/points/AttributeArray.h>
#include <openvdb/points/PointAttribute.h>

#include <array>
#include <optional>

namespace map_update {
namespace {

std::optional<std::array<uint8_t, 3>> uniformRgb(
    const openvdb::points::PointDataGrid& grid) {
    std::optional<std::array<uint8_t, 3>> uniform;
    for (auto leaf_iter = grid.tree().cbeginLeaf(); leaf_iter; ++leaf_iter) {
        const auto& leaf = *leaf_iter;
        const auto r_index =
            leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_R);
        const auto g_index =
            leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_G);
        const auto b_index =
            leaf.attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_B);
        const auto invalid = openvdb::points::AttributeSet::INVALID_POS;
        if (r_index == invalid || g_index == invalid || b_index == invalid)
            return std::nullopt;
        const auto r = openvdb::points::AttributeHandle<uint8_t>::create(
            leaf.constAttributeArray(r_index));
        const auto g = openvdb::points::AttributeHandle<uint8_t>::create(
            leaf.constAttributeArray(g_index));
        const auto b = openvdb::points::AttributeHandle<uint8_t>::create(
            leaf.constAttributeArray(b_index));
        for (auto point_iter = leaf.beginIndexOn(); point_iter; ++point_iter) {
            const auto index = *point_iter;
            const std::array<uint8_t, 3> color{
                r->get(index), g->get(index), b->get(index)};
            if (!uniform) {
                uniform = color;
            } else if (*uniform != color) {
                return std::nullopt;
            }
        }
    }
    return uniform;
}

} // namespace

void PointAttributeCompressionOptimizer::optimize(
    openvdb::points::PointDataGrid::Ptr grid,
    const MapMetadata& metadata) const {
    if (!grid || !metadata.attribute_compression_enabled) return;
    auto& tree = grid->tree();
    // P 始终为零；RGB 仅在实际全图一致时折叠，逐记录颜色不会被覆盖。
    openvdb::points::collapseAttribute<openvdb::Vec3f>(
        tree, initial_vdb_builder::VDBSchema::ATTR_P,
        openvdb::Vec3f(0.0f));
    if (const auto color = uniformRgb(*grid)) {
        openvdb::points::collapseAttribute<uint8_t>(
            tree, initial_vdb_builder::VDBSchema::ATTR_RGB_R, (*color)[0]);
        openvdb::points::collapseAttribute<uint8_t>(
            tree, initial_vdb_builder::VDBSchema::ATTR_RGB_G, (*color)[1]);
        openvdb::points::collapseAttribute<uint8_t>(
            tree, initial_vdb_builder::VDBSchema::ATTR_RGB_B, (*color)[2]);
    }
    // 当前 OpenVDB 提供 compactAttributes；time 属性只做通用 compact，不强制常量值。
    openvdb::points::compactAttributes(tree);
}

} // namespace map_update
