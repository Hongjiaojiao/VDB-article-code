// P 零偏移校验器：
// 检查所有历史记录的体素内位置偏移是否保持 (0,0,0)。
// 当前地图用整数 voxel_coord 表达空间位置，读取到非零 P 时必须中止对应 VDB 更新。

#include "map_update/validate/PZeroValidator.h"

#include <cmath>

namespace map_update {

std::size_t PZeroValidator::countNonZero(
    const std::vector<VDBPointRecord>& records) const {
    std::size_t count = 0;
    for (const auto& record : records) {
        // 使用小容差避免浮点序列化产生的无意义极小误差。
        if (std::abs(record.px) > 1e-6f ||
            std::abs(record.py) > 1e-6f ||
            std::abs(record.pz) > 1e-6f) {
            ++count;
        }
    }
    return count;
}

bool PZeroValidator::validate(
    const std::vector<VDBPointRecord>& records) const {
    return countNonZero(records) == 0;
}

} // namespace map_update
