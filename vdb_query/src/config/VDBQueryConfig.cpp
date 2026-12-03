#include "vdb_query/config/VDBQueryConfig.h"

namespace vdb_query {

std::string toString(QueryType type) {
    switch (type) {
    case QueryType::GlobalMap: return "global";
    case QueryType::LocalXYRange: return "local_xy";
    case QueryType::TileList: return "tile_list";
    case QueryType::LocalPriorMap: return "local_prior_map";
    }
    return "unknown";
}

std::string toString(QueryTimeMode mode) {
    switch (mode) {
    case QueryTimeMode::CurrentActive: return "current_active";
    case QueryTimeMode::ExactTimestamp: return "exact_timestamp";
    case QueryTimeMode::ChangeWindowAdded: return "change_window_added";
    case QueryTimeMode::ChangeWindowRemoved: return "change_window_removed";
    }
    return "unknown";
}

} // namespace vdb_query
