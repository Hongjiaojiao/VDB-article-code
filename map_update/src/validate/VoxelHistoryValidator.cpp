// 体素历史链校验器：
// 要求 records 已按 voxel_coord 和 time_begin 排序，然后逐体素检查：
// P 恒为零、时间有限性与区间合法性、time_begin 严格递增、最多一个 active，
// 且 time_end=+∞ 的 active 记录只能位于该体素历史序列末尾。

#include "map_update/validate/VoxelHistoryValidator.h"

#include "map_update/validate/PZeroValidator.h"

#include <cmath>
#include <sstream>

namespace map_update {
namespace {

bool sameVoxel(const VDBPointRecord& a, const VDBPointRecord& b) {
    return a.voxel_coord == b.voxel_coord;
}

} // namespace

bool VoxelHistoryValidator::validate(
    const std::vector<VDBPointRecord>& records,
    VoxelHistoryValidationReport& report) const {
    report = {};
    report.p_non_zero_records = PZeroValidator().countNonZero(records);
    bool all_valid = report.p_non_zero_records == 0;

    // 排序后同一 voxel 的记录连续，可用 [begin, end) 分组线性扫描。
    std::size_t begin = 0;
    while (begin < records.size()) {
        std::size_t end = begin + 1;
        while (end < records.size() && sameVoxel(records[begin], records[end])) ++end;

        bool valid = true;
        bool order_error = false;
        bool overlap_error = false;
        std::size_t active_count = 0;
        for (std::size_t i = begin; i < end; ++i) {
            const auto& record = records[i];
            // 只接受正无穷作为 active 标记，负无穷属于非法时间。
            const bool positive_infinity =
                std::isinf(record.time_end) && record.time_end > 0.0;
            if (!std::isfinite(record.time_begin) ||
                !(std::isfinite(record.time_end) || positive_infinity) ||
                !(record.time_begin < record.time_end)) {
                valid = false;
                ++report.invalid_interval_violations;
            }
            if (positive_infinity) {
                ++active_count;
                if (i + 1 != end) valid = false;
            }
            if (i > begin) {
                // 严格小于同时排除了乱序和相同 time_begin 的重复历史记录。
                if (!(records[i - 1].time_begin < record.time_begin)) {
                    valid = false;
                    order_error = true;
                }
                if (records[i - 1].time_end > record.time_begin) {
                    valid = false;
                    overlap_error = true;
                }
            }
        }
        if (active_count > 1) {
            valid = false;
            ++report.active_uniqueness_violations;
        }
        if (!valid) {
            ++report.invalid_voxels;
            all_valid = false;
        }
        if (order_error) ++report.order_error_voxels;
        if (overlap_error) ++report.interval_overlap_violations;
        begin = end;
    }
    if (!all_valid) {
        std::ostringstream oss;
        oss << "invalid_voxels=" << report.invalid_voxels
            << ", p_non_zero_records=" << report.p_non_zero_records
            << ", active_uniqueness_violations="
            << report.active_uniqueness_violations
            << ", interval_overlap_violations="
            << report.interval_overlap_violations
            << ", invalid_interval_violations="
            << report.invalid_interval_violations
            << ", order_error_voxels=" << report.order_error_voxels;
        report.message = oss.str();
    }
    return all_valid;
}

} // namespace map_update
