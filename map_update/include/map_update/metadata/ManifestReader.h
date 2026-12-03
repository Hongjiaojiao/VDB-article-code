#pragma once

#include "initial_vdb_builder/common/Result.h"
#include "map_update/metadata/MapManifest.h"

#include <string>

namespace map_update {

class ManifestReader {
public:
    initial_vdb_builder::Result read(
        const std::string& path, MapManifest& manifest) const;
};

} // namespace map_update
