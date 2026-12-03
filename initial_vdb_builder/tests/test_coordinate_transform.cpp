#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include <cassert>

int main() {
    initial_vdb_builder::CoordinateTransform t(0.0, 0.0, 0.0, 0.05);
    assert(t.worldToVoxel(0.10, 0.15, 0.20) == openvdb::Coord(2, 3, 4));
    assert(t.worldToVoxel(-0.01, -0.01, -0.01) == openvdb::Coord(0, 0, 0));
    assert(t.worldToVoxel(-0.026, -0.026, -0.026) == openvdb::Coord(-1, -1, -1));

    // 非零 Transform 原点表示 index=(0,0,0) 的体素中心。
    initial_vdb_builder::CoordinateTransform centered(
        0.025, 0.025, 0.025, 0.05);
    assert(centered.worldToVoxel(0.025, 0.025, 0.025) ==
        openvdb::Coord(0, 0, 0));
    assert(centered.voxelToWorld(openvdb::Coord(-75821, 71350, 4)) ==
        openvdb::Vec3d(-3791.025, 3567.525, 0.225));

    // float32 序列化后的中心坐标必须往返到同一整数索引。
    const float negative_center = -3829.975F;
    const float positive_center = 3567.525F;
    assert(centered.worldToVoxel(
        negative_center, positive_center, 0.025F) ==
        openvdb::Coord(-76600, 71350, 0));

    // 半体素分界面固定归入较大的索引。
    assert(centered.worldToVoxel(0.05, 0.0, 0.05) ==
        openvdb::Coord(1, 0, 1));

    const openvdb::Coord probe(-81600, 65166, 19267);
    const auto world = centered.voxelToWorld(probe);
    assert(centered.worldToVoxel(world.x(), world.y(), world.z()) == probe);
    return 0;
}
