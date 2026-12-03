#include "backend_comm_exec/model/ApiModels.h"

namespace backend_comm_exec {

const char* toString(ClientType value)
{
    switch (value) {
    case ClientType::Vehicle: return "vehicle";
    case ClientType::Desktop: return "desktop";
    case ClientType::System: return "system";
    }
    return "unknown";
}

const char* toString(TaskType value)
{
    switch (value) {
    case TaskType::InitialMapBuild: return "initial_map_build";
    case TaskType::VehicleMapUpdate: return "vehicle_map_update";
    case TaskType::DesktopQuery: return "desktop_query";
    }
    return "unknown";
}

const char* toString(TaskStatus value)
{
    switch (value) {
    case TaskStatus::Pending: return "pending";
    case TaskStatus::Running: return "running";
    case TaskStatus::Success: return "success";
    case TaskStatus::Failed: return "failed";
    case TaskStatus::Cancelled: return "cancelled";
    }
    return "unknown";
}

const char* toString(QueryType value)
{
    switch (value) {
    case QueryType::Global: return "global";
    case QueryType::LocalXY: return "local_xy";
    case QueryType::TileList: return "tile_list";
    case QueryType::LocalPriorMap: return "local_prior_map";
    }
    return "unknown";
}

const char* toString(QueryTimeMode value)
{
    switch (value) {
    case QueryTimeMode::CurrentActive: return "current_active";
    case QueryTimeMode::ExactTimestamp: return "exact_timestamp";
    }
    return "unknown";
}

} // namespace backend_comm_exec
