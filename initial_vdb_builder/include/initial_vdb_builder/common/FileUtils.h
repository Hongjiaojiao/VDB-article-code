#pragma once

#include <filesystem>
#include <string>

namespace initial_vdb_builder::FileUtils {

bool exists(const std::string& path);
bool createDirectories(const std::string& path);
std::string extensionLower(const std::string& path);
std::string join(const std::string& a, const std::string& b);

} // namespace initial_vdb_builder::FileUtils

