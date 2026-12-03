#pragma once

#include <filesystem>
#include <string>

#include "backend_comm_exec/artifact/ArtifactManager.h"

namespace backend_comm_exec {

class DownloadFileManager {
public:
    bool resolveRegisteredFile(const ArtifactManager& artifacts,
                               const std::string& result_id,
                               const std::string& requested_file_name,
                               std::filesystem::path& local_path) const;
};

} // namespace backend_comm_exec
