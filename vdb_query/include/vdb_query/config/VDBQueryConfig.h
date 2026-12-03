#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"
#include "vdb_query/model/QueryTypes.h"

#include <string>
#include <vector>

namespace vdb_query {

struct VDBQueryConfig {
    std::string map_id;
    std::string version_id;
    std::string vdb_database_root;

    QueryType query_type{QueryType::GlobalMap};
    QueryTime query_time;

    XYRange local_xy;
    std::vector<initial_vdb_builder::TileKey2D> tile_keys;

    std::string local_prior_center_source{"manual"};
    VehiclePose manual_pose;
    std::string pose_json_path;
    double local_prior_radius_meter{100.0};

    std::string output_format{"binary_ply"};
    std::string output_path;
    bool output_streaming{false};
    std::string report_path;
};

std::string toString(QueryType type);
std::string toString(QueryTimeMode mode);

} // namespace vdb_query
