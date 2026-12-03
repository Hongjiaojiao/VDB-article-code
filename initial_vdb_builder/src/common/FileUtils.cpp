// 文件工具实现：
// 提供路径存在性检查、递归创建目录、提取小写扩展名和路径拼接等基础能力。
// 上层的配置识别、输出目录创建及 VDB 写入均通过这里统一处理文件系统操作。

#include "initial_vdb_builder/common/FileUtils.h"

#include <algorithm>

namespace initial_vdb_builder::FileUtils {

bool exists(const std::string& path) {
    return std::filesystem::exists(path);
}

bool createDirectories(const std::string& path) {
    std::error_code ec;
    // 目录已存在也视为成功，便于重复构建同一版本目录。
    return std::filesystem::create_directories(path, ec) || std::filesystem::exists(path);
}

std::string extensionLower(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    if (!ext.empty() && ext.front() == '.') ext.erase(ext.begin());
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

std::string join(const std::string& a, const std::string& b) {
    return (std::filesystem::path(a) / b).string();
}

} // namespace initial_vdb_builder::FileUtils
