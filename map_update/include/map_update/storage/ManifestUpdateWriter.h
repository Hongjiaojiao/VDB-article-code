#pragma once

#include "map_update/metadata/MapManifest.h"

#include <string>

namespace map_update {

class ManifestUpdateWriter {
public:
    bool update(
        const std::string& path,
        const MapManifest& manifest,
        double update_time,
        const std::string& report_relative_path);
    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
