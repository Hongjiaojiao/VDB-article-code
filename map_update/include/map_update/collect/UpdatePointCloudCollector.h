#pragma once

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "map_update/config/MapUpdateConfig.h"
#include "map_update/metadata/MapManifest.h"
#include "map_update/metadata/MapMetadata.h"
#include "map_update/model/UpdateVoxelSet.h"
#include "map_update/validate/MapExtentValidator.h"

namespace map_update {

class UpdatePointCloudCollector {
public:
    UpdateVoxelSet collect(
        const MapUpdateConfig& config,
        const MapMetadata& metadata,
        const MapManifest& manifest,
        const initial_vdb_builder::CoordinateTransform& transform,
        const MapExtentValidator& extent_validator);

    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
