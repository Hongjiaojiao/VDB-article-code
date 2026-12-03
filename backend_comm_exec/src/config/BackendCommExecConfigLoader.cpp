#include "backend_comm_exec/config/BackendCommExecConfigLoader.h"

#include <yaml-cpp/yaml.h>

#include <exception>

namespace backend_comm_exec {
namespace {

template <typename T>
T readOr(const YAML::Node& node, const char* key, const T& fallback)
{
    return node && node[key] ? node[key].as<T>() : fallback;
}

} // namespace

bool BackendCommExecConfigLoader::load(const std::string& path,
                                       BackendCommExecConfig& config,
                                       std::string& error)
{
    try {
        const YAML::Node root = YAML::LoadFile(path);
        const auto server = root["server"];
        const auto mqtt = root["mqtt"];
        const auto database = root["database"];
        const auto tools = root["core_tools"];
        const auto vehicle = root["vehicle"];
        const auto query = root["query"];
        const auto update = root["update"];
        const auto update_window = root["update_window"];
        const auto upload = root["upload"];

        config.server.worker_threads =
            readOr(server, "worker_threads", config.server.worker_threads);
        config.mqtt.host = readOr(mqtt, "host", config.mqtt.host);
        config.mqtt.port = readOr(mqtt, "port", config.mqtt.port);
        config.mqtt.client_id = readOr(mqtt, "client_id", config.mqtt.client_id);
        config.mqtt.topic_prefix = readOr(mqtt, "topic_prefix", config.mqtt.topic_prefix);
        config.mqtt.keepalive_seconds = readOr(
            mqtt, "keepalive_seconds", config.mqtt.keepalive_seconds);
        config.mqtt.chunk_size_bytes = readOr(
            mqtt, "chunk_size_bytes", config.mqtt.chunk_size_bytes);
        config.database.vdb_root_dir =
            readOr(database, "vdb_root_dir", config.database.vdb_root_dir);
        config.database.task_root_dir =
            readOr(database, "task_root_dir", config.database.task_root_dir);
        config.core_tools.build_executable =
            readOr(tools, "build_executable", config.core_tools.build_executable);
        config.core_tools.query_executable =
            readOr(tools, "query_executable", config.core_tools.query_executable);
        config.core_tools.update_executable =
            readOr(tools, "update_executable", config.core_tools.update_executable);
        config.vehicle.allowed_frame_id =
            readOr(vehicle, "allowed_frame_id", config.vehicle.allowed_frame_id);
        config.query.default_output_format =
            readOr(query, "default_output_format", config.query.default_output_format);
        config.query.max_local_prior_radius_meter = readOr(
            query, "max_local_prior_radius_meter",
            config.query.max_local_prior_radius_meter);
        config.update.backup_before_overwrite = readOr(
            update, "backup_before_overwrite", config.update.backup_before_overwrite);
        config.update.enable_attribute_compression = readOr(
            update, "enable_attribute_compression",
            config.update.enable_attribute_compression);
        config.update_window.enabled =
            readOr(update_window, "enabled", config.update_window.enabled);
        config.update_window.duration_seconds = readOr(
            update_window, "duration_seconds", config.update_window.duration_seconds);
        config.update_window.scheduler_interval_milliseconds = readOr(
            update_window, "scheduler_interval_milliseconds",
            config.update_window.scheduler_interval_milliseconds);
        config.update_window.accelerated_single_vehicle_demo_mode = readOr(
            update_window, "accelerated_single_vehicle_demo_mode",
            config.update_window.accelerated_single_vehicle_demo_mode);
        config.upload.max_file_size_bytes = readOr(
            upload, "max_file_size_bytes", config.upload.max_file_size_bytes);
        if (upload && upload["allowed_extensions"]) {
            config.upload.allowed_extensions =
                upload["allowed_extensions"].as<std::vector<std::string>>();
        }
    } catch (const std::exception& e) {
        error = std::string("failed to load backend config: ") + e.what();
        return false;
    }

    if (config.server.worker_threads <= 0) {
        error = "server.worker_threads must be positive";
    } else if (config.mqtt.host.empty() || config.mqtt.port <= 0 ||
               config.mqtt.port > 65535 || config.mqtt.client_id.empty() ||
               config.mqtt.topic_prefix.empty() || config.mqtt.keepalive_seconds <= 0 ||
               config.mqtt.chunk_size_bytes == 0 ||
               config.mqtt.chunk_size_bytes > 1024 * 1024) {
        error = "invalid mqtt host/port/client/topic/keepalive/chunk_size_bytes";
    } else if (config.database.vdb_root_dir.empty() ||
               config.database.task_root_dir.empty()) {
        error = "database roots must not be empty";
    } else if (config.core_tools.build_executable.empty() ||
               config.core_tools.query_executable.empty()) {
        error = "build_executable and query_executable are required";
    } else if (config.upload.allowed_extensions.empty()) {
        error = "upload.allowed_extensions must not be empty";
    } else if (config.update_window.duration_seconds < 600 ||
               config.update_window.duration_seconds > 3600 ||
               config.update_window.duration_seconds % 300 != 0 ||
               config.update_window.scheduler_interval_milliseconds <= 0) {
        error = "update_window.duration_seconds must be 600..3600 in 300-second steps";
    } else {
        error.clear();
    }
    return error.empty();
}

} // namespace backend_comm_exec
