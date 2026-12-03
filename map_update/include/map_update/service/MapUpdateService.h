#pragma once

#include "map_update/config/MapUpdateConfig.h"
#include "map_update/model/UpdateStatistics.h"

#include <string>

namespace map_update {

class MapUpdateService {
public:
    explicit MapUpdateService(const MapUpdateConfig& config) : config_(config) {}
    bool run();
    const UpdateReport& report() const { return report_; }
    const std::string& lastError() const { return last_error_; }

private:
    MapUpdateConfig config_;
    UpdateReport report_;
    std::string last_error_;
};

} // namespace map_update
