#pragma once

#include "initial_vdb_builder/common/Result.h"
#include "initial_vdb_builder/config/InitVDBConfig.h"

#include <string>

namespace initial_vdb_builder {

class ConfigLoader {
public:
    static Result load(const std::string& path, InitVDBConfig& config);
    static Result validate(const InitVDBConfig& config);
};

} // namespace initial_vdb_builder

