#pragma once

#include "initial_vdb_builder/common/Result.h"
#include "map_update/metadata/MapMetadata.h"

#include <string>

namespace map_update {

class MetadataReader {
public:
    initial_vdb_builder::Result read(
        const std::string& path, MapMetadata& metadata) const;
};

} // namespace map_update
