#pragma once

#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"

namespace backend_comm_exec {

class TimeRequestNormalizer {
public:
    ApiResponse normalize(const TimeRequest& request,
                          QueryTimeMode& mode,
                          double& unix_timestamp) const;
};

} // namespace backend_comm_exec
