#pragma once

#include "map_update/model/UpdateStatistics.h"

namespace map_update {

struct TileUpdateResult {
    bool success{true};
    UpdateStatistics statistics;
};

} // namespace map_update
