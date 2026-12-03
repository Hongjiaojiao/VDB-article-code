#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "backend_comm_exec/model/ResultArtifact.h"

namespace backend_comm_exec {

class ArtifactManager {
public:
    ResultArtifact registerArtifact(const std::string& task_id,
                                    const std::string& artifact_type,
                                    const std::string& local_path,
                                    const std::string& status = "ready",
                                    const std::string& message = "");

    std::vector<ResultArtifact> artifactsForTask(const std::string& task_id) const;
    bool findArtifact(const std::string& result_id,
                      const std::string& file_name,
                      ResultArtifact& artifact) const;

private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, ResultArtifact> artifacts_by_result_id_;
    std::unordered_map<std::string, std::vector<std::string>> result_ids_by_task_;
    std::uint64_t next_id_ = 1;
};

} // namespace backend_comm_exec
