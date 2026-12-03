#pragma once

#include "vdb_query/model/QueryTypes.h"

namespace vdb_query {

class XYRangeFilter {
public:
    explicit XYRangeFilter(XYRange range) : range_(range) {}

    bool pass(double x, double y) const {
        return x >= range_.min_x && x <= range_.max_x &&
               y >= range_.min_y && y <= range_.max_y;
    }

    const XYRange& range() const { return range_; }

private:
    XYRange range_;
};

} // namespace vdb_query
