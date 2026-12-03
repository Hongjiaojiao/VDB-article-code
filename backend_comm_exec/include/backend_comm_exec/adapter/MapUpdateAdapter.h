#pragma once

#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"
#include "backend_comm_exec/model/TaskPaths.h"

namespace backend_comm_exec {

class MapUpdateAdapter {
public:
    explicit MapUpdateAdapter(const BackendCommExecConfig& config);

    AdapterResult runUpdate(const NormalizedMapUpdateRequest& request,
                            const TaskPaths& paths) const;

private:
    BackendCommExecConfig config_;
};

} // namespace backend_comm_exec
