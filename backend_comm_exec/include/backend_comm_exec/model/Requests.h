#pragma once

#include <optional>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/VehiclePose.h"

namespace backend_comm_exec {

struct InitialMapBuildRequest {
    std::string upload_id;
    std::string map_id;
    std::string version_id{"v000001_initial"};
    std::string input_format{"auto"};
    std::string storage_mode{"tiled"};
    double voxel_size{0.05};
    double origin_x{0.0};
    double origin_y{0.0};
    double origin_z{0.0};
    double tile_size_x_meter{100.0};
    double tile_size_y_meter{100.0};
};

struct TimeRequest {
    QueryTimeMode mode = QueryTimeMode::CurrentActive;
    double timestamp = 0.0;
};

struct XYRangeRequest {
    double min_x = 0.0;
    double max_x = 0.0;
    double min_y = 0.0;
    double max_y = 0.0;
};

struct QueryOutputRequest {
    bool streaming = true;
    std::string format = "binary_ply";
};

struct DesktopQueryRequest {
    std::string map_id;
    std::string version_id;
    QueryType query_type = QueryType::Global;
    TimeRequest time;
    XYRangeRequest local_xy;
    std::vector<std::pair<int, int>> tile_list;
    VehiclePose local_prior_pose;
    double radius_meter = 100.0;
    QueryOutputRequest output;
};

struct MapUpdateUploadRequest {
    std::string map_id;
    std::string version_id;
    UpdateTimeMode update_time_mode = UpdateTimeMode::Now;
    double update_time = 0.0;
    std::string input_format = "auto";
    std::vector<std::string> added_points_paths;
    std::vector<std::string> removed_points_paths;
};

struct MapUpdateApiRequest {
    std::string map_id;
    std::string version_id;
    std::string vehicle_id;
    std::string batch_id;
    std::string idempotency_key;
    UpdateTimeMode update_time_mode = UpdateTimeMode::Now;
    double update_time = 0.0;
    std::string input_format = "auto";
    std::vector<std::string> added_upload_ids;
    std::vector<std::string> removed_upload_ids;
};

// A vehicle submits one accumulated change batch per backend-defined window.
// The point-cloud files are kept separate; the window scheduler passes every
// accepted file path to one map_update invocation when the window closes.
struct ChangeBatchApiRequest {
    std::string map_id;
    std::string version_id;
    // The car obtains this from current-update-window before uploading. Older
    // callers may leave it empty and are assigned to the current window.
    std::string window_id;
    std::string vehicle_id;
    std::string batch_id;
    std::optional<std::uint64_t> base_update_count;
    double observation_start_time = 0.0;
    double observation_end_time = 0.0;
    std::string input_format = "auto";
    std::vector<std::string> added_upload_ids;
    std::vector<std::string> removed_upload_ids;
};

struct NormalizedQueryRequest {
    std::string map_id;
    std::string version_id;
    QueryType query_type = QueryType::Global;
    QueryTimeMode time_mode = QueryTimeMode::CurrentActive;
    double query_timestamp = 0.0;
    XYRangeRequest local_xy;
    std::vector<std::pair<int, int>> tile_keys;
    VehiclePose local_prior_pose;
    double radius_meter = 100.0;
    bool streaming = true;
    std::string output_format = "binary_ply";
};

struct NormalizedMapUpdateRequest {
    std::string map_id;
    std::string version_id;
    std::vector<std::string> added_points_paths;
    std::vector<std::string> removed_points_paths;
    std::string input_format = "auto";
    UpdateTimeMode update_time_mode = UpdateTimeMode::Now;
    double update_time = 0.0;
};

} // namespace backend_comm_exec
