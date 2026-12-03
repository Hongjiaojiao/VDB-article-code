#include "backend_comm_exec/normalize/MapUpdateRequestNormalizer.h"

#include <cmath>

namespace backend_comm_exec {

ApiResponse MapUpdateRequestNormalizer::normalize(const MapUpdateUploadRequest& request,
                                                  NormalizedMapUpdateRequest& output) const
{
    if (request.map_id.empty() || request.version_id.empty()) {
        return {false, "MAP_VERSION_REQUIRED", "map_id and version_id are required"};
    }
    if (request.added_points_paths.empty() && request.removed_points_paths.empty()) {
        return {false, "UPLOAD_FILE_MISSING", "at least one added or removed point cloud is required"};
    }
    if (request.update_time_mode == UpdateTimeMode::Manual &&
        (!std::isfinite(request.update_time) || request.update_time <= 0.0)) {
        return {false, "INVALID_UPDATE_TIME", "manual update_time must be a positive finite Unix timestamp"};
    }

    output.map_id = request.map_id;
    output.version_id = request.version_id;
    output.added_points_paths = request.added_points_paths;
    output.removed_points_paths = request.removed_points_paths;
    output.input_format = request.input_format.empty() ? "auto" : request.input_format;
    output.update_time_mode = request.update_time_mode;
    output.update_time = request.update_time;
    return {true, "", "ok"};
}

} // namespace backend_comm_exec
