#include "backend_comm_exec/normalize/QueryRequestNormalizer.h"

#include <cmath>

namespace backend_comm_exec {

namespace {

bool emptyMapVersion(const std::string& map_id, const std::string& version_id)
{
    return map_id.empty() || version_id.empty();
}

bool finitePose(const VehiclePose& pose)
{
    return std::isfinite(pose.timestamp) &&
           std::isfinite(pose.x) &&
           std::isfinite(pose.y) &&
           std::isfinite(pose.z) &&
           std::isfinite(pose.roll) &&
           std::isfinite(pose.pitch) &&
           std::isfinite(pose.yaw);
}

} // namespace

ApiResponse QueryRequestNormalizer::normalizeDesktopQuery(const BackendCommExecConfig& config,
                                                          const DesktopQueryRequest& request,
                                                          NormalizedQueryRequest& output) const
{
    if (emptyMapVersion(request.map_id, request.version_id)) {
        return {false, "MAP_VERSION_REQUIRED", "map_id and version_id are required"};
    }
    if (request.query_type == QueryType::TileList && request.tile_list.empty()) {
        return {false, "INVALID_TILE_KEY", "tile_list query requires at least one tile"};
    }
    if (request.query_type == QueryType::LocalXY &&
        !(request.local_xy.min_x <= request.local_xy.max_x &&
          request.local_xy.min_y <= request.local_xy.max_y)) {
        return {false, "INVALID_QUERY_RANGE", "local_xy range is invalid"};
    }
    if (request.query_type == QueryType::LocalPriorMap &&
        (!std::isfinite(request.radius_meter) ||
         request.radius_meter <= 0.0 ||
         request.radius_meter > config.query.max_local_prior_radius_meter)) {
        return {false, "INVALID_LOCAL_PRIOR_RADIUS", "local_prior_map radius is outside configured bounds"};
    }
    if (request.query_type == QueryType::LocalPriorMap &&
        request.local_prior_pose.frame_id != config.vehicle.allowed_frame_id) {
        return {false, "INVALID_FRAME_ID", "local_prior_map pose is not in the configured VDB map frame"};
    }
    if (request.query_type == QueryType::LocalPriorMap && !finitePose(request.local_prior_pose)) {
        return {false, "INVALID_VEHICLE_POSE", "local_prior_map pose contains non-finite values"};
    }

    QueryTimeMode time_mode;
    double timestamp = 0.0;
    ApiResponse time_response = time_normalizer_.normalize(request.time, time_mode, timestamp);
    if (!time_response.ok) {
        return time_response;
    }

    output.map_id = request.map_id;
    output.version_id = request.version_id;
    output.query_type = request.query_type;
    output.time_mode = time_mode;
    output.query_timestamp = timestamp;
    output.local_xy = request.local_xy;
    output.tile_keys = request.tile_list;
    output.local_prior_pose = request.local_prior_pose;
    output.radius_meter = request.radius_meter;
    output.streaming = request.output.streaming;
    output.output_format = request.output.format.empty()
                               ? config.query.default_output_format
                               : request.output.format;
    return {true, "", "ok"};
}

} // namespace backend_comm_exec
