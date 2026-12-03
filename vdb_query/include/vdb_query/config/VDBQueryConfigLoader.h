#pragma once

#include "initial_vdb_builder/common/Result.h"
#include "vdb_query/config/VDBQueryConfig.h"

#include <string>

namespace vdb_query {

class VDBQueryConfigLoader {
public:
    initial_vdb_builder::Result load(
        const std::string& path, VDBQueryConfig& config) const;
    static initial_vdb_builder::Result validate(const VDBQueryConfig& config);
};

} // namespace vdb_query
