// 世界坐标到全局体素坐标的转换：
// Transform 原点表示 index=(0,0,0) 的体素中心世界坐标。
// 世界点先由 OpenVDB Transform 映射到索引空间，再归属到最近整数体素中心。
// 输出的是整张地图共享的全局体素索引，不会为每个 tile 单独重置坐标系。

#include "initial_vdb_builder/spatial/CoordinateTransform.h"

#include <cmath>

namespace initial_vdb_builder {
namespace {

int nearestCenterIndex(double index_position) {
    // 半体素分界面固定归入较大的索引，正负坐标采用同一规则。
    return static_cast<int>(std::floor(index_position + 0.5));
}

} // namespace

CoordinateTransform::CoordinateTransform(double origin_x, double origin_y, double origin_z, double voxel_size)
    : transform_(openvdb::math::Transform::createLinearTransform(voxel_size)) {
    transform_->postTranslate(openvdb::Vec3d(origin_x, origin_y, origin_z));
}

openvdb::Coord CoordinateTransform::worldToVoxel(double x, double y, double z) const {
    const auto index = transform_->worldToIndex(openvdb::Vec3d(x, y, z));
    return openvdb::Coord(
        nearestCenterIndex(index.x()),
        nearestCenterIndex(index.y()),
        nearestCenterIndex(index.z()));
}

openvdb::Vec3d CoordinateTransform::voxelToWorld(
    const openvdb::Coord& coord) const {
    return transform_->indexToWorld(coord.asVec3d());
}

const openvdb::math::Transform& CoordinateTransform::transform() const {
    return *transform_;
}

} // namespace initial_vdb_builder
