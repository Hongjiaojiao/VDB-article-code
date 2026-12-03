#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace backend_comm_exec {

struct ProcessResult {
    bool started = false;
    int exit_code = -1;
    std::string error;
};

class ProcessRunner {
public:
    ProcessResult run(const std::vector<std::string>& arguments,
                      const std::filesystem::path& log_path) const;
};

} // namespace backend_comm_exec
