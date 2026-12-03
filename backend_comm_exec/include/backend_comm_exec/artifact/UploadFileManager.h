#pragma once

#include <filesystem>
#include <string>

#include "backend_comm_exec/config/BackendCommExecConfig.h"

namespace backend_comm_exec {

class UploadFileManager {
public:
    bool isAllowedExtension(const BackendCommExecConfig& config,
                            const std::filesystem::path& file_path) const;
    bool isAllowedSize(const BackendCommExecConfig& config,
                       std::uint64_t file_size_bytes) const;
};

} // namespace backend_comm_exec
