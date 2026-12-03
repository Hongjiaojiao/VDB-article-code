#pragma once

#include "initial_vdb_builder/common/Result.h"
#include "map_update/config/MapUpdateConfig.h"

#include <string>

namespace map_update {

class MapUpdateConfigLoader {
public:
    static initial_vdb_builder::Result load(const std::string& path, MapUpdateConfig& config);
    static initial_vdb_builder::Result validate(const MapUpdateConfig& config);
};

} // namespace map_update
