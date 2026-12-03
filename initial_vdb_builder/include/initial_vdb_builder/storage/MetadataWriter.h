#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"

#include <string>

namespace initial_vdb_builder {

class MetadataWriter {
public:
    bool write(const std::string& path, const InitVDBConfig& config) const;
};

} // namespace initial_vdb_builder

