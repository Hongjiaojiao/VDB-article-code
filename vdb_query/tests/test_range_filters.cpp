#include "vdb_query/filter/CircleRangeFilter.h"
#include "vdb_query/filter/XYRangeFilter.h"

#include <cassert>

int main() {
    vdb_query::XYRange xy;
    xy.min_x = -1.0;
    xy.max_x = 1.0;
    xy.min_y = -2.0;
    xy.max_y = 2.0;
    vdb_query::XYRangeFilter xy_filter(xy);
    assert(xy_filter.pass(0.0, 0.0));
    assert(!xy_filter.pass(2.0, 0.0));

    vdb_query::CircleRange circle;
    circle.center_x = 0.0;
    circle.center_y = 0.0;
    circle.radius_meter = 10.0;
    vdb_query::CircleRangeFilter circle_filter(circle);
    assert(circle_filter.pass(6.0, 8.0));
    assert(!circle_filter.pass(11.0, 0.0));
}
