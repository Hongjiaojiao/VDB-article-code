#pragma once

#include "vdb_query/model/QueryTypes.h"

namespace vdb_query {

class CircleRangeFilter {
public:
    explicit CircleRangeFilter(CircleRange range) : range_(range) {}

    bool pass(double x, double y) const {
        const double dx = x - range_.center_x;
        const double dy = y - range_.center_y;
        return dx * dx + dy * dy <=
               range_.radius_meter * range_.radius_meter;
    }

    const CircleRange& range() const { return range_; }

private:
    CircleRange range_;
};

} // namespace vdb_query
