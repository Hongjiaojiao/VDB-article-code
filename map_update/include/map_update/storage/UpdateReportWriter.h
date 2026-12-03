#pragma once

#include "map_update/model/UpdateStatistics.h"

#include <string>

namespace map_update {

class UpdateReportWriter {
public:
    bool write(const std::string& path, const UpdateReport& report);
    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
