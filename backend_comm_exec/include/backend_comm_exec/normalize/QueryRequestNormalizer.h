#pragma once

#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"
#include "backend_comm_exec/normalize/TimeRequestNormalizer.h"

namespace backend_comm_exec {

class QueryRequestNormalizer {
public:
    ApiResponse normalizeDesktopQuery(const BackendCommExecConfig& config,
                                      const DesktopQueryRequest& request,
                                      NormalizedQueryRequest& output) const;

private:
    TimeRequestNormalizer time_normalizer_;
};

} // namespace backend_comm_exec
