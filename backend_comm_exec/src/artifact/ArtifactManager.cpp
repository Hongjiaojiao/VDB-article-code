#include "backend_comm_exec/artifact/ArtifactManager.h"

#include <filesystem>
#include <system_error>

namespace backend_comm_exec {

ResultArtifact ArtifactManager::registerArtifact(const std::string& task_id,
                                                 const std::string& artifact_type,
                                                 const std::string& local_path,
                                                 const std::string& status,
                                                 const std::string& message)
{
    std::lock_guard<std::mutex> lock(mutex_);

    ResultArtifact artifact;
    artifact.result_id = "result_" + std::to_string(next_id_++);
    artifact.task_id = task_id;
    artifact.artifact_type = artifact_type;
    artifact.local_path = local_path;
    artifact.file_name = std::filesystem::path(local_path).filename().string();
    // Logical MQTT artifact reference. The vehicle downloads it through the
    // artifact_info/artifact_chunk operations; this is not an HTTP URL.
    artifact.download_url = "mqtt:artifact/" + artifact.result_id + "/" + artifact.file_name;
    artifact.status = status;
    artifact.message = message;
    if (!local_path.empty()) {
        std::error_code ec;
        if (std::filesystem::exists(local_path, ec)) {
            artifact.file_size_bytes =
                static_cast<std::uint64_t>(std::filesystem::file_size(local_path, ec));
            if (ec) {
                artifact.file_size_bytes = 0;
            }
        }
    }

    result_ids_by_task_[task_id].push_back(artifact.result_id);
    artifacts_by_result_id_[artifact.result_id] = artifact;
    return artifact;
}

std::vector<ResultArtifact> ArtifactManager::artifactsForTask(const std::string& task_id) const
{
    std::lock_guard<std::mutex> lock(mutex_);

    std::vector<ResultArtifact> artifacts;
    const auto it = result_ids_by_task_.find(task_id);
    if (it == result_ids_by_task_.end()) {
        return artifacts;
    }
    artifacts.reserve(it->second.size());
    for (const std::string& result_id : it->second) {
        const auto artifact_it = artifacts_by_result_id_.find(result_id);
        if (artifact_it != artifacts_by_result_id_.end()) {
            artifacts.push_back(artifact_it->second);
        }
    }
    return artifacts;
}

bool ArtifactManager::findArtifact(const std::string& result_id,
                                   const std::string& file_name,
                                   ResultArtifact& artifact) const
{
    std::lock_guard<std::mutex> lock(mutex_);

    const auto it = artifacts_by_result_id_.find(result_id);
    if (it == artifacts_by_result_id_.end() || it->second.file_name != file_name) {
        return false;
    }
    artifact = it->second;
    return true;
}

} // namespace backend_comm_exec
