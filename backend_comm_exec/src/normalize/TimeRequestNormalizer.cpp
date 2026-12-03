#include "backend_comm_exec/normalize/TimeRequestNormalizer.h"

#include <cmath>

namespace backend_comm_exec {

ApiResponse TimeRequestNormalizer::normalize(const TimeRequest& request,
                                             QueryTimeMode& mode,
                                             double& unix_timestamp) const
{
    mode = request.mode;
    unix_timestamp = request.timestamp;

    if (request.mode == QueryTimeMode::CurrentActive) {
        unix_timestamp = 0.0;
        return {true, "", "ok"};
    }
    if (request.mode == QueryTimeMode::ExactTimestamp) {
        if (!std::isfinite(request.timestamp) || request.timestamp <= 0.0) {
            return {false, "INVALID_QUERY_TIME", "exact_timestamp requires a positive finite Unix timestamp"};
        }
        return {true, "", "ok"};
    }
    return {false,
            "INVALID_QUERY_TIME",
            "unsupported query time mode"};
}

} // namespace backend_comm_exec
