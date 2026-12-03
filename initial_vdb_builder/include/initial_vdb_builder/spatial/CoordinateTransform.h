#pragma once

#include <openvdb/openvdb.h>

namespace initial_vdb_builder {

class CoordinateTransform {
public:
    CoordinateTransform(double origin_x, double origin_y, double origin_z, double voxel_size);
    openvdb::Coord worldToVoxel(double x, double y, double z) const;
    openvdb::Vec3d voxelToWorld(const openvdb::Coord& coord) const;
    const openvdb::math::Transform& transform() const;

private:
    openvdb::math::Transform::Ptr transform_;
};

} // namespace initial_vdb_builder
