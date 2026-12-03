#include "vdb_query/filter/TimeStateFilter.h"

#include <cassert>
#include <cmath>
#include <limits>

int main() {
    vdb_query::TimeStateFilter filter;
    vdb_query::QueryTime active;
    active.mode = vdb_query::QueryTimeMode::CurrentActive;
    assert(filter.pass(100.0, std::numeric_limits<double>::infinity(), active));
    assert(!filter.pass(100.0, 150.0, active));

    vdb_query::QueryTime exact;
    exact.mode = vdb_query::QueryTimeMode::ExactTimestamp;
    exact.timestamp = 120.0;
    assert(filter.pass(100.0, 150.0, exact));
    exact.timestamp = 200.0;
    assert(!filter.pass(100.0, 150.0, exact));
    assert(filter.pass(100.0, std::numeric_limits<double>::infinity(), exact));

    vdb_query::QueryTime added;
    added.mode = vdb_query::QueryTimeMode::ChangeWindowAdded;
    added.window_start_timestamp = 120.0;
    added.window_end_timestamp = 200.0;
    assert(!filter.pass(150.0, std::numeric_limits<double>::infinity(), added));
}
