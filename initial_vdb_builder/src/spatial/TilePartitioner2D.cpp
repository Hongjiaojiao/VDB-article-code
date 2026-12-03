// 二维 tile 分区实现：
// 将全局体素坐标按 XY 方向映射到整数 tile key，Z 方向不分块。
// 使用数学意义的向下整除，保证负坐标与正坐标采用连续、对称的空间分区规则。

#include "initial_vdb_builder/spatial/TilePartitioner2D.h"

#include <cmath>
#include <stdexcept>

namespace initial_vdb_builder {

int64_t floorDiv(int64_t a, int64_t b) {
    if (b == 0) throw std::invalid_argument("floorDiv divisor must not be zero");
    int64_t q = a / b;
    int64_t r = a % b;
    // C++ 整数除法向 0 截断；异号且有余数时减 1，修正为 floor(a / b)。
    if ((r != 0) && ((r > 0) != (b > 0))) --q;
    return q;
}

TilePartitioner2D::TilePartitioner2D(double voxel_size, double tile_size_x_meter, double tile_size_y_meter)
    // tile 尺寸最终必须对应整数个体素，因此对换算结果向下取整。
    : tile_size_x_voxel_(static_cast<int64_t>(std::floor(tile_size_x_meter / voxel_size))),
      tile_size_y_voxel_(static_cast<int64_t>(std::floor(tile_size_y_meter / voxel_size))) {
    if (tile_size_x_voxel_ <= 0 || tile_size_y_voxel_ <= 0) {
        throw std::invalid_argument("tile size in voxels must be positive");
    }
}

TileKey2D TilePartitioner2D::voxelToTile(const openvdb::Coord& coord) const {
    return {floorDiv(coord.x(), tile_size_x_voxel_), floorDiv(coord.y(), tile_size_y_voxel_)};
}

int64_t TilePartitioner2D::tileSizeXVoxel() const { return tile_size_x_voxel_; }
int64_t TilePartitioner2D::tileSizeYVoxel() const { return tile_size_y_voxel_; }

} // namespace initial_vdb_builder
