#pragma once

#include <cstdint>
#include <string>

namespace backend_comm_exec {

struct ResultArtifact {
    std::string result_id;
    std::string task_id;
    std::string artifact_type;
    std::string file_name;
    std::string local_path;
    std::string download_url;
    std::uint64_t file_size_bytes = 0;
    double create_time = 0.0;
    std::string status = "ready";
    std::string message;
};

} // namespace backend_comm_exec
