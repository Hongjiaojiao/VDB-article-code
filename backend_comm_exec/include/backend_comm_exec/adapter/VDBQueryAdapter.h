#pragma once

#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"
#include "backend_comm_exec/model/TaskPaths.h"

namespace backend_comm_exec {

class VDBQueryAdapter {
public:
    explicit VDBQueryAdapter(const BackendCommExecConfig& config);
    AdapterResult runQuery(const NormalizedQueryRequest& request,
                           const TaskPaths& paths) const;

private:
    const BackendCommExecConfig& config_;
};

} // namespace backend_comm_exec
