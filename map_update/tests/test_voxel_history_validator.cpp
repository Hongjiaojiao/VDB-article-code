#include "map_update/validate/VoxelHistoryValidator.h"

#include <cassert>
#include <limits>

int main() {
    map_update::VoxelHistoryValidator validator;
    map_update::VoxelHistoryValidationReport report;
    map_update::VDBPointRecord a, b;
    a.voxel_coord = b.voxel_coord = {1, 1, 1};
    a.time_begin = 100;
    a.time_end = 200;
    b.time_begin = 200;
    b.time_end = std::numeric_limits<double>::infinity();
    assert(validator.validate({a, b}, report));

    a.time_end = 100;
    assert(!validator.validate({a}, report));
    assert(report.invalid_interval_violations == 1);
    a.time_end = std::numeric_limits<double>::infinity();
    b.time_begin = 200;
    assert(!validator.validate({a, b}, report));
    assert(report.interval_overlap_violations == 1);
    a.time_end = 200;
    b.time_begin = 100;
    assert(!validator.validate({a, b}, report));
    assert(report.order_error_voxels == 1);
    b.time_begin = 200;
    b.px = 0.1f;
    assert(!validator.validate({a, b}, report));
    assert(report.p_non_zero_records == 1);
}
