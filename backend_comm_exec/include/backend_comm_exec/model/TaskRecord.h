#pragma once

#include <string>

#include "backend_comm_exec/model/ApiModels.h"

namespace backend_comm_exec {

struct TaskRecord {
    std::string task_id;
    TaskType task_type = TaskType::DesktopQuery;
    TaskStatus status = TaskStatus::Pending;
    ClientType source_client = ClientType::System;
    std::string source_id;
    std::string map_id;
    std::string version_id;
    double create_time = 0.0;
    double start_time = 0.0;
    double finish_time = 0.0;
    double progress = 0.0;
    std::string message;
    std::string result_id;
    std::string error_code;
    std::string error_message;
};

} // namespace backend_comm_exec
