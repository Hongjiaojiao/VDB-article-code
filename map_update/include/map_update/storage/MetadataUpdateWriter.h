#pragma once

#include "map_update/metadata/MapMetadata.h"

#include <string>

namespace map_update {

class MetadataUpdateWriter {
public:
    bool update(
        const std::string& path,
        const MapMetadata& metadata,
        double update_time,
        const std::string& report_relative_path,
        bool compression_enabled);
    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
