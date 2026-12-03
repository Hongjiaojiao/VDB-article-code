#pragma once

#include <filesystem>
#include <string>

#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/model/TaskPaths.h"

namespace backend_comm_exec {

class ResultPathBuilder {
public:
    TaskPaths buildTaskPaths(const BackendCommExecConfig& config,
                             const std::string& task_id) const;
};

} // namespace backend_comm_exec
