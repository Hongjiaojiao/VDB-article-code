#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/storage/BuildArtifacts.h"

#include <string>

namespace initial_vdb_builder {

class ManifestWriter {
public:
    bool write(const std::string& path, const InitVDBConfig& config, const BuildArtifacts& artifacts) const;
};

} // namespace initial_vdb_builder

