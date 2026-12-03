#pragma once

#include <filesystem>

#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"
#include "backend_comm_exec/model/TaskPaths.h"

namespace backend_comm_exec {

class InitialVDBBuildAdapter {
public:
    explicit InitialVDBBuildAdapter(const BackendCommExecConfig& config);

    AdapterResult runBuild(const InitialMapBuildRequest& request,
                           const std::filesystem::path& uploaded_file,
                           const TaskPaths& paths) const;

private:
    const BackendCommExecConfig& config_;
};

} // namespace backend_comm_exec
