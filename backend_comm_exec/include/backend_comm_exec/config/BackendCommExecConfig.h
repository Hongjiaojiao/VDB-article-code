#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace backend_comm_exec {

struct BackendCommExecConfig {
    struct Server {
        int worker_threads = 2;
    } server;

    struct Mqtt {
        std::string host = "127.0.0.1";
        int port = 1883;
        std::string client_id = "openpit-backend";
        std::string topic_prefix = "openpit/v1";
        int keepalive_seconds = 30;
        std::uint64_t chunk_size_bytes = 524288;
    } mqtt;

    struct Database {
        std::string vdb_root_dir = "/home/hx/vdb_database";
        std::string task_root_dir = "/home/hx/vdb_database/backend_comm_exec";
    } database;

    struct CoreTools {
        std::string build_executable =
            "/home/hx/vscode_/openpit_system/build/initial_vdb_builder/build_initial_vdb";
        std::string query_executable =
            "/home/hx/vscode_/openpit_system/build/vdb_query/query_vdb_map";
        std::string update_executable =
            "/home/hx/vscode_/openpit_system/build/map_update/update_vdb_map";
    } core_tools;

    struct Vehicle {
        std::string allowed_frame_id = "map";
    } vehicle;

    struct Query {
        std::string default_output_format = "binary_ply";
        double max_local_prior_radius_meter = 300.0;
    } query;

    struct Update {
        bool backup_before_overwrite = true;
        bool enable_attribute_compression = true;
    } update;

    struct UpdateWindow {
        bool enabled = true;
        int duration_seconds = 600;
        int scheduler_interval_milliseconds = 500;
        // Explicit single-vehicle replay mode for local demonstrations. The
        // logical window duration remains unchanged, but a received batch
        // closes the window immediately instead of waiting for wall time.
        bool accelerated_single_vehicle_demo_mode = false;
    } update_window;

    struct Upload {
        std::vector<std::string> allowed_extensions = {"ply", "pcd", "las", "laz"};
        std::uint64_t max_file_size_bytes = 268435456ULL;
    } upload;
};

} // namespace backend_comm_exec
