#pragma once

#include <json/json.h>

#include <string>

namespace map_update::JsonFile {

bool read(const std::string& path, Json::Value& root, std::string& error);
bool writeAtomic(const std::string& path, const Json::Value& root, std::string& error);

} // namespace map_update::JsonFile
