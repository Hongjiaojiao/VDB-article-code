#include "backend_comm_exec/artifact/DownloadFileManager.h"

namespace backend_comm_exec {

bool DownloadFileManager::resolveRegisteredFile(const ArtifactManager& artifacts,
                                                const std::string& result_id,
                                                const std::string& requested_file_name,
                                                std::filesystem::path& local_path) const
{
    if (requested_file_name.find('/') != std::string::npos ||
        requested_file_name.find('\\') != std::string::npos ||
        requested_file_name == "." ||
        requested_file_name == "..") {
        return false;
    }

    ResultArtifact artifact;
    if (!artifacts.findArtifact(result_id, requested_file_name, artifact)) {
        return false;
    }
    local_path = artifact.local_path;
    return true;
}

} // namespace backend_comm_exec
