#pragma once

#include <filesystem>

namespace backend_comm_exec {

struct TaskPaths {
    std::filesystem::path root;
    std::filesystem::path input;
    std::filesystem::path generated_config;
    std::filesystem::path output;
    std::filesystem::path reports;
    std::filesystem::path logs;
    std::filesystem::path task_json;
    std::filesystem::path result_json;
};

} // namespace backend_comm_exec
