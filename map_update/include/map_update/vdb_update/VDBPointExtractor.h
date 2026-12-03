#pragma once

#include "map_update/model/VDBPointRecord.h"

#include <string>
#include <vector>

namespace map_update {

class VDBPointExtractor {
public:
    std::vector<VDBPointRecord> extractRecords(
        const std::string& vdb_path,
        const std::string& grid_name);

    const std::string& lastError() const { return last_error_; }

private:
    std::string last_error_;
};

} // namespace map_update
