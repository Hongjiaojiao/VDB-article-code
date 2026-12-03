#pragma once

#include "map_update/model/VDBPointRecord.h"

#include <vector>

namespace map_update {

class PZeroValidator {
public:
    bool validate(const std::vector<VDBPointRecord>& records) const;
    std::size_t countNonZero(const std::vector<VDBPointRecord>& records) const;
};

} // namespace map_update
