#include "vdb_query/config/VDBQueryConfigLoader.h"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <sstream>

namespace vdb_query {
namespace {

template <typename T>
T readOr(const YAML::Node& node, const char* key, const T& fallback) {
    return node && node[key] ? node[key].as<T>() : fallback;
}

QueryType parseQueryType(const std::string& value) {
    if (value == "global") return QueryType::GlobalMap;
    if (value == "local_xy") return QueryType::LocalXYRange;
    if (value == "tile_list") return QueryType::TileList;
    if (value == "local_prior_map") return QueryType::LocalPriorMap;
    throw std::invalid_argument("unsupported query.type: " + value);
}

QueryTimeMode parseTimeMode(const std::string& value) {
    if (value == "current_active") return QueryTimeMode::CurrentActive;
    if (value == "exact_timestamp") return QueryTimeMode::ExactTimestamp;
    if (value == "change_window_added") return QueryTimeMode::ChangeWindowAdded;
    if (value == "change_window_removed") return QueryTimeMode::ChangeWindowRemoved;
    throw std::invalid_argument("unsupported query.time_mode: " + value);
}

} // namespace

initial_vdb_builder::Result VDBQueryConfigLoader::load(
    const std::string& path, VDBQueryConfig& config) const {
    try {
        const YAML::Node root = YAML::LoadFile(path);
        const auto map = root["map"];
        const auto database = root["database"];
        const auto query = root["query"];
        const auto local_xy = root["local_xy"];
        const auto tile_list = root["tile_list"];
        const auto local_prior = root["local_prior_map"];
        const auto output = root["output"];
        const auto report = root["report"];

        config.map_id = readOr<std::string>(map, "map_id", config.map_id);
        config.version_id =
            readOr<std::string>(map, "version_id", config.version_id);
        config.vdb_database_root =
            readOr<std::string>(database, "root_dir", config.vdb_database_root);

        config.query_type = parseQueryType(
            readOr<std::string>(query, "type", toString(config.query_type)));
        config.query_time.mode = parseTimeMode(readOr<std::string>(
            query, "time_mode", toString(config.query_time.mode)));
        config.query_time.timestamp = readOr<double>(
            query, "query_time_timestamp", config.query_time.timestamp);
        config.query_time.window_start_timestamp = readOr<double>(
            query, "window_start_timestamp",
            config.query_time.window_start_timestamp);
        config.query_time.window_end_timestamp = readOr<double>(
            query, "window_end_timestamp",
            config.query_time.window_end_timestamp);

        config.local_xy.min_x =
            readOr<double>(local_xy, "min_x", config.local_xy.min_x);
        config.local_xy.max_x =
            readOr<double>(local_xy, "max_x", config.local_xy.max_x);
        config.local_xy.min_y =
            readOr<double>(local_xy, "min_y", config.local_xy.min_y);
        config.local_xy.max_y =
            readOr<double>(local_xy, "max_y", config.local_xy.max_y);
        config.local_xy.enabled = local_xy && local_xy.IsMap();

        config.tile_keys.clear();
        if (tile_list && tile_list["tiles"]) {
            for (const auto& item : tile_list["tiles"]) {
                if (!item.IsSequence() || item.size() != 2) {
                    return initial_vdb_builder::Result::failure(
                        "tile_list.tiles entries must be [x, y]");
                }
                config.tile_keys.push_back(
                    {item[0].as<int64_t>(), item[1].as<int64_t>()});
            }
        }

        config.local_prior_center_source = readOr<std::string>(
            local_prior, "center_source", config.local_prior_center_source);
        config.pose_json_path = readOr<std::string>(
            local_prior, "pose_json_path", config.pose_json_path);
        config.manual_pose.source = config.local_prior_center_source;
        config.manual_pose.x =
            readOr<double>(local_prior, "center_x", config.manual_pose.x);
        config.manual_pose.y =
            readOr<double>(local_prior, "center_y", config.manual_pose.y);
        config.manual_pose.z =
            readOr<double>(local_prior, "center_z", config.manual_pose.z);
        config.manual_pose.frame_id = readOr<std::string>(
            local_prior, "frame_id", config.manual_pose.frame_id);
        config.local_prior_radius_meter = readOr<double>(
            local_prior, "radius_meter", config.local_prior_radius_meter);

        config.output_format =
            readOr<std::string>(output, "format", config.output_format);
        config.output_path =
            readOr<std::string>(output, "path", config.output_path);
        config.output_streaming =
            readOr<bool>(output, "streaming", config.output_streaming);
        config.report_path =
            readOr<std::string>(report, "path", config.report_path);
    } catch (const std::exception& e) {
        return initial_vdb_builder::Result::failure(
            std::string("failed to load query config: ") + e.what());
    }
    return validate(config);
}

initial_vdb_builder::Result VDBQueryConfigLoader::validate(
    const VDBQueryConfig& config) {
    std::ostringstream errors;
    if (config.map_id.empty()) errors << "map.map_id is required; ";
    if (config.version_id.empty()) errors << "map.version_id is required; ";
    if (config.vdb_database_root.empty()) {
        errors << "database.root_dir is required; ";
    }
    if (config.output_format != "binary_ply") {
        errors << "output.format must be binary_ply; ";
    }
    if (config.output_path.empty()) errors << "output.path is required; ";
    if (config.report_path.empty()) errors << "report.path is required; ";
    if (config.query_time.mode == QueryTimeMode::ExactTimestamp &&
        (!std::isfinite(config.query_time.timestamp) ||
         config.query_time.timestamp <= 0.0)) {
        errors << "query.query_time_timestamp must be positive and finite in exact_timestamp mode; ";
    }
    if ((config.query_time.mode == QueryTimeMode::ChangeWindowAdded ||
         config.query_time.mode == QueryTimeMode::ChangeWindowRemoved) &&
        (!std::isfinite(config.query_time.window_start_timestamp) ||
         !std::isfinite(config.query_time.window_end_timestamp) ||
         config.query_time.window_start_timestamp <= 0.0 ||
         !(config.query_time.window_end_timestamp >
           config.query_time.window_start_timestamp))) {
        errors << "query change window must satisfy 0 < window_start_timestamp < window_end_timestamp; ";
    }
    if (config.query_type == QueryType::LocalXYRange) {
        if (!config.local_xy.enabled) errors << "local_xy section is required; ";
        if (!(config.local_xy.min_x <= config.local_xy.max_x) ||
            !(config.local_xy.min_y <= config.local_xy.max_y)) {
            errors << "local_xy bounds are invalid; ";
        }
    }
    if (config.query_type == QueryType::TileList && config.tile_keys.empty()) {
        errors << "tile_list.tiles must not be empty; ";
    }
    if (config.query_type == QueryType::LocalPriorMap) {
        if (config.local_prior_center_source != "manual" &&
            config.local_prior_center_source != "pose_json") {
            errors << "local_prior_map.center_source must be manual or pose_json; ";
        }
        if (config.local_prior_center_source == "pose_json" &&
            config.pose_json_path.empty()) {
            errors << "local_prior_map.pose_json_path is required; ";
        }
        if (!(config.local_prior_radius_meter > 0.0) ||
            !std::isfinite(config.local_prior_radius_meter)) {
            errors << "local_prior_map.radius_meter must be positive and finite; ";
        }
    }
    const auto message = errors.str();
    return message.empty() ? initial_vdb_builder::Result::success()
                           : initial_vdb_builder::Result::failure(message);
}

} // namespace vdb_query
