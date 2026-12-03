#pragma once

#include "vdb_query/model/QueryTypes.h"

#include <cmath>

namespace vdb_query {

class TimeStateFilter {
public:
    static bool activeAt(double time_begin, double time_end, double timestamp) {
        return time_begin <= timestamp && timestamp < time_end;
    }

    bool pass(double time_begin, double time_end, const QueryTime& query_time) const {
        if (query_time.mode == QueryTimeMode::CurrentActive) {
            return std::isinf(time_end) && time_end > 0.0;
        }
        if (query_time.mode == QueryTimeMode::ExactTimestamp) {
            return activeAt(time_begin, time_end, query_time.timestamp);
        }
        return false;
    }
};

} // namespace vdb_query
