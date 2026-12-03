#include "backend_comm_exec/artifact/UploadFileManager.h"

#include <algorithm>
#include <cctype>

namespace backend_comm_exec {

namespace {

std::string normalizedExtension(std::filesystem::path file_path)
{
    std::string ext = file_path.extension().string();
    if (!ext.empty() && ext.front() == '.') {
        ext.erase(ext.begin());
    }
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

} // namespace

bool UploadFileManager::isAllowedExtension(const BackendCommExecConfig& config,
                                           const std::filesystem::path& file_path) const
{
    const std::string ext = normalizedExtension(file_path);
    return std::any_of(config.upload.allowed_extensions.begin(),
                       config.upload.allowed_extensions.end(),
                       [&ext](const std::string& allowed) {
                           std::string normalized = allowed;
                           std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                                          [](unsigned char c) {
                                              return static_cast<char>(std::tolower(c));
                                          });
                           return normalized == ext;
                       });
}

bool UploadFileManager::isAllowedSize(const BackendCommExecConfig& config,
                                      std::uint64_t file_size_bytes) const
{
    return file_size_bytes <= config.upload.max_file_size_bytes;
}

} // namespace backend_comm_exec
