#include "car_detection/BackendMapClient.h"

#include <algorithm>
#include <filesystem>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using car_detection::BackendMapClient;
using car_detection::BackendMapClientConfig;
using car_detection::BackendTaskState;
using car_detection::BackendUpdateWindow;
using car_detection::BackendChangeBatchState;

namespace {

struct Config {
    std::string mqtt_host{"127.0.0.1"};
    int mqtt_port{1883};
    std::string map_id;
    std::string version_id;
    std::string vehicle_id;
    std::string batch_id;
    fs::path output_dir;
    fs::path added_points;
    fs::path removed_points;
    double center_x = 0.0;
    double center_y = 0.0;
    double center_z = 0.0;
    double radius_meter = 100.0;
    double observation_start_time = -1.0;
    double observation_end_time = -1.0;
    bool skip_prior = false;
};

void usage(const char* program)
{
    std::cout << "Usage: " << program
              << " --map_id <id> --version_id <id> --vehicle_id <id>"
                 " --batch_id <id> --output_dir <dir> [options]\n"
              << "  --mqtt_host <host>        default 127.0.0.1\n"
              << "  --mqtt_port <port>        default 1883\n"
              << "  --center_x/y/z <meter>    local-prior center, default 0\n"
              << "  --radius <meter>          local-prior radius, default 100\n"
              << "  --added_points <pcd>      optional car_detection add output\n"
              << "  --removed_points <pcd>    optional car_detection remove output\n"
              << "  --observation_start <s>  detector window start Unix timestamp\n"
              << "  --observation_end <s>    detector window end Unix timestamp\n"
              << "  --skip_prior              submit update without querying prior\n";
}

Config parse(int argc, char** argv)
{
    Config config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            std::exit(0);
        }
        if (arg == "--skip_prior") {
            config.skip_prior = true;
            continue;
        }
        if (i + 1 >= argc) throw std::runtime_error("missing value for " + arg);
        const std::string value = argv[++i];
        if (arg == "--mqtt_host") config.mqtt_host = value;
        else if (arg == "--mqtt_port") config.mqtt_port = std::stoi(value);
        else if (arg == "--map_id") config.map_id = value;
        else if (arg == "--version_id") config.version_id = value;
        else if (arg == "--vehicle_id") config.vehicle_id = value;
        else if (arg == "--batch_id") config.batch_id = value;
        else if (arg == "--output_dir") config.output_dir = value;
        else if (arg == "--added_points") config.added_points = value;
        else if (arg == "--removed_points") config.removed_points = value;
        else if (arg == "--center_x") config.center_x = std::stod(value);
        else if (arg == "--center_y") config.center_y = std::stod(value);
        else if (arg == "--center_z") config.center_z = std::stod(value);
        else if (arg == "--radius") config.radius_meter = std::stod(value);
        else if (arg == "--observation_start") config.observation_start_time = std::stod(value);
        else if (arg == "--observation_end") config.observation_end_time = std::stod(value);
        else throw std::runtime_error("unknown option: " + arg);
    }
    if (config.map_id.empty() || config.version_id.empty() ||
        config.vehicle_id.empty() || config.batch_id.empty() ||
        config.output_dir.empty()) {
        throw std::runtime_error("map/version/vehicle/batch/output_dir are required");
    }
    if (config.radius_meter <= 0.0) throw std::runtime_error("radius must be positive");
    if (!config.added_points.empty() && !fs::is_regular_file(config.added_points))
        throw std::runtime_error("added_points is not a regular file");
    if (!config.removed_points.empty() && !fs::is_regular_file(config.removed_points))
        throw std::runtime_error("removed_points is not a regular file");
    return config;
}

} // namespace

int main(int argc, char** argv)
{
    try {
        const Config config = parse(argc, argv);
        fs::create_directories(config.output_dir);
        BackendMapClientConfig client_config;
        client_config.mqtt_host = config.mqtt_host;
        client_config.mqtt_port = config.mqtt_port;
        client_config.mqtt_client_id = "openpit-car-" + config.vehicle_id;
        BackendMapClient client(client_config);
        std::string error;
        BackendTaskState state;
        BackendUpdateWindow update_window;
        if (!client.requestCurrentUpdateWindow(config.map_id, config.version_id,
                                               update_window, error)) {
            throw std::runtime_error("update-window query failed: " + error);
        }
        std::cout << "backend update window: " << update_window.window_id
                  << " (" << update_window.duration_minutes << " minutes)\n";

        if (!config.skip_prior) {
            std::string query_task;
            if (!client.requestLocalPrior(config.map_id, config.version_id,
                                          config.center_x, config.center_y,
                                          config.center_z, config.radius_meter,
                                          query_task, error) ||
                !client.waitForTask(query_task, state, error) ||
                !client.downloadTaskArtifact(query_task, "point_cloud",
                                             config.output_dir / "prior_map.ply", error) ||
                !client.downloadTaskArtifact(query_task, "metadata",
                                             config.output_dir / "metadata.json", error) ||
                !client.downloadTaskArtifact(query_task, "query_report",
                                             config.output_dir / "query_report.json", error)) {
                throw std::runtime_error("prior query failed: " + error);
            }
            std::cout << "prior query task: " << query_task << '\n';
        }

        std::vector<std::string> added_uploads;
        std::vector<std::string> removed_uploads;
        if (!config.added_points.empty()) {
            std::string upload_id;
            if (!client.uploadPointCloud(config.added_points, upload_id, error))
                throw std::runtime_error("added upload failed: " + error);
            added_uploads.push_back(upload_id);
        }
        if (!config.removed_points.empty()) {
            std::string upload_id;
            if (!client.uploadPointCloud(config.removed_points, upload_id, error))
                throw std::runtime_error("removed upload failed: " + error);
            removed_uploads.push_back(upload_id);
        }
        if (added_uploads.empty() && removed_uploads.empty()) return 0;

        const double now = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const double observation_start = config.observation_start_time >= 0.0
            ? config.observation_start_time : update_window.start_time;
        const double observation_end = config.observation_end_time >= 0.0
            ? config.observation_end_time : std::min(now, update_window.end_time);
        std::string receipt_id;
        BackendChangeBatchState batch_state;
        if (!client.submitChangeBatch(config.map_id, config.version_id,
                                      update_window, config.vehicle_id,
                                      config.batch_id, observation_start,
                                      observation_end, added_uploads,
                                      removed_uploads, receipt_id, error) ||
            !client.waitForChangeBatch(receipt_id, batch_state, error)) {
            throw std::runtime_error("windowed map update failed: " + error);
        }
        if (batch_state.task_id.empty()) {
            throw std::runtime_error("committed batch response is missing update task_id");
        }
        if (!client.downloadTaskArtifact(batch_state.task_id, "update_report",
                                         config.output_dir / "update_report.json", error) ||
            !client.downloadTaskArtifact(batch_state.task_id, "metadata",
                                         config.output_dir / "metadata_after_update.json", error)) {
            throw std::runtime_error("update artifact download failed: " + error);
        }
        std::cout << "change batch receipt: " << receipt_id << '\n';
        std::cout << "map update task: " << batch_state.task_id << '\n';
        std::cout << "backend update: success; detector may ACK batch; "
                     "refresh_prior_required=true\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << '\n';
        return 1;
    }
}
