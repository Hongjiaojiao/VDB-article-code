#include "backend_comm_exec/adapter/VDBQueryAdapter.h"

#include "backend_comm_exec/process/ProcessRunner.h"

#include <json/json.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace backend_comm_exec {

namespace {

std::string yamlQuote(const std::string& value)
{
    std::string quoted = "'";
    for (char c : value) quoted += c == '\'' ? "''" : std::string(1, c);
    quoted += '\'';
    return quoted;
}

bool validateQueryReport(const std::filesystem::path& path,
                         const NormalizedQueryRequest& request)
{
    std::ifstream input(path);
    if (!input) return false;
    Json::Value report;
    Json::CharReaderBuilder builder;
    std::string error;
    if (!Json::parseFromStream(builder, input, &report, &error) ||
        report.get("status", "").asString() != "success") {
        return false;
    }
    const auto& target = report["query_target"];
    if (target.get("map_id", "").asString() != request.map_id ||
        target.get("version_id", "").asString() != request.version_id) {
        return false;
    }
    if (request.time_mode == QueryTimeMode::ExactTimestamp) {
        const auto& state = report["resolved_time_state"];
        if (!state["requested_timestamp"].isNumeric() ||
            !state["resolved_timestamp"].isNumeric() ||
            std::abs(state["requested_timestamp"].asDouble() -
                     request.query_timestamp) > 1e-9 ||
            std::abs(state["resolved_timestamp"].asDouble() -
                     request.query_timestamp) > 1e-9) {
            return false;
        }
    }
    return true;
}

} // namespace

VDBQueryAdapter::VDBQueryAdapter(const BackendCommExecConfig& config)
    : config_(config)
{
}

AdapterResult VDBQueryAdapter::runQuery(const NormalizedQueryRequest& request,
                                        const TaskPaths& paths) const
{
    std::error_code ec;
    const auto version_dir = std::filesystem::path(config_.database.vdb_root_dir) /
                             request.map_id / "versions" / request.version_id;
    if (!std::filesystem::is_regular_file(version_dir / "metadata.json", ec) ||
        !std::filesystem::is_regular_file(version_dir / "manifest.json", ec)) {
        return {false, "MAP_VERSION_NOT_FOUND", "map metadata or manifest is missing"};
    }
    std::filesystem::create_directories(paths.generated_config, ec);
    std::filesystem::create_directories(paths.output, ec);
    std::filesystem::create_directories(paths.reports, ec);
    if (ec) return {false, "TASK_DIRECTORY_ERROR", ec.message()};

    const auto output_path = paths.output / "query_result.ply";
    const auto report_path = paths.reports / "query_report.json";
    const auto config_path = paths.generated_config / "history_query.yaml";
    std::ofstream out(config_path);
    if (!out) return {false, "CONFIG_WRITE_FAILED", "cannot write query config"};

    out << std::setprecision(17)
        << "map:\n  map_id: " << yamlQuote(request.map_id)
        << "\n  version_id: " << yamlQuote(request.version_id)
        << "\ndatabase:\n  root_dir: " << yamlQuote(config_.database.vdb_root_dir)
        << "\nquery:\n  type: " << toString(request.query_type)
        << "\n  time_mode: " << toString(request.time_mode)
        << "\n  query_time_timestamp: " << request.query_timestamp
        << "\nlocal_xy:\n  min_x: " << request.local_xy.min_x
        << "\n  max_x: " << request.local_xy.max_x
        << "\n  min_y: " << request.local_xy.min_y
        << "\n  max_y: " << request.local_xy.max_y
        << "\ntile_list:\n  tiles:";
    if (request.tile_keys.empty()) {
        out << " []\n";
    } else {
        out << "\n";
        for (const auto& tile : request.tile_keys) {
            out << "    - [" << tile.first << ", " << tile.second << "]\n";
        }
    }
    out << "local_prior_map:\n  center_source: manual\n"
        << "  center_x: " << request.local_prior_pose.x << "\n"
        << "  center_y: " << request.local_prior_pose.y << "\n"
        << "  center_z: " << request.local_prior_pose.z << "\n"
        << "  frame_id: " << yamlQuote(request.local_prior_pose.frame_id) << "\n"
        << "  radius_meter: " << request.radius_meter << "\n"
        << "output:\n  format: binary_ply\n  path: " << yamlQuote(output_path.string())
        << "\n  streaming: " << (request.streaming ? "true" : "false") << "\n"
        << "report:\n  path: " << yamlQuote(report_path.string()) << "\n";
    out.close();
    if (!out) return {false, "CONFIG_WRITE_FAILED", "failed while writing query config"};

    const auto process = ProcessRunner().run(
        {config_.core_tools.query_executable, "--config", config_path.string()},
        paths.logs / "history_query.log");
    if (!process.started || process.exit_code != 0) {
        std::ostringstream message;
        message << "query_vdb_map failed with exit code " << process.exit_code;
        if (!process.error.empty()) message << ": " << process.error;
        return {false, "HISTORY_QUERY_FAILED", message.str()};
    }
    if (!std::filesystem::is_regular_file(output_path, ec) ||
        !std::filesystem::is_regular_file(report_path, ec)) {
        return {false, "QUERY_ARTIFACT_MISSING",
                "history query did not produce PLY and report"};
    }
    if (!validateQueryReport(report_path, request)) {
        return {false, "QUERY_REPORT_INVALID",
                "query report status, map target, or resolved timestamp is invalid"};
    }
    const auto metadata_snapshot = paths.reports / "metadata_snapshot.json";
    std::filesystem::copy_file(version_dir / "metadata.json", metadata_snapshot,
                               std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) {
        return {false, "QUERY_METADATA_SNAPSHOT_FAILED", ec.message()};
    }
    AdapterResult result;
    result.ok = true;
    result.message = "history query completed";
    result.artifact_paths = {output_path.string(), report_path.string(),
                             metadata_snapshot.string(),
                             (paths.logs / "history_query.log").string()};
    return result;
}

} // namespace backend_comm_exec
