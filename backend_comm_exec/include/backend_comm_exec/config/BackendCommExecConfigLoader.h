#pragma once

#include <string>

#include "backend_comm_exec/config/BackendCommExecConfig.h"

namespace backend_comm_exec {

class BackendCommExecConfigLoader {
public:
    static bool load(const std::string& path,
                     BackendCommExecConfig& config,
                     std::string& error);
};

} // namespace backend_comm_exec
