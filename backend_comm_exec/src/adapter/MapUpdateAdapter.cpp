#include "backend_comm_exec/adapter/MapUpdateAdapter.h"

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

void writePathList(std::ostream& out, const char* key,
                   const std::vector<std::string>& paths)
{
    out << "  " << key << ":";
    if (paths.empty()) {
        out << " []\n";
        return;
    }
    out << "\n";
    for (const auto& path : paths) out << "    - " << yamlQuote(path) << "\n";
}

bool readJson(const std::filesystem::path& path, Json::Value& root,
              std::string& error)
{
    std::ifstream input(path);
    if (!input) {
        error = "cannot open JSON file: " + path.string();
        return false;
    }
    Json::CharReaderBuilder builder;
    if (!Json::parseFromStream(builder, input, &root, &error)) {
        error = "invalid JSON in " + path.string() + ": " + error;
        return false;
    }
    return true;
}

bool safeRelativePath(const std::filesystem::path& path)
{
    if (path.empty() || path.is_absolute()) return false;
    for (const auto& part : path) {
        if (part == "..") return false;
    }
    return true;
}

} // namespace

MapUpdateAdapter::MapUpdateAdapter(const BackendCommExecConfig& config)
    : config_(config)
{
}

AdapterResult MapUpdateAdapter::runUpdate(
    const NormalizedMapUpdateRequest& request,
    const TaskPaths& paths) const
{
    const auto version_dir = std::filesystem::path(config_.database.vdb_root_dir) /
                             request.map_id / "versions" / request.version_id;
    const auto metadata_path = version_dir / "metadata.json";
    const auto manifest_path = version_dir / "manifest.json";
    std::error_code ec;
    if (!std::filesystem::is_regular_file(metadata_path, ec) ||
        !std::filesystem::is_regular_file(manifest_path, ec)) {
        return {false, "MAP_VERSION_NOT_FOUND", "map metadata or manifest is missing"};
    }

    Json::Value before_metadata;
    std::string json_error;
    if (!readJson(metadata_path, before_metadata, json_error) ||
        before_metadata.get("map_id", "").asString() != request.map_id ||
        before_metadata.get("version_id", "").asString() != request.version_id) {
        return {false, "MAP_METADATA_INVALID", json_error.empty()
                    ? "metadata targets a different map version" : json_error};
    }
    const Json::UInt64 before_count =
        before_metadata.get("update_count", Json::UInt64(0)).asUInt64();

    std::filesystem::create_directories(paths.generated_config, ec);
    if (ec) return {false, "TASK_DIRECTORY_ERROR", ec.message()};
    const auto config_path = paths.generated_config / "map_update.yaml";
    std::ofstream out(config_path);
    if (!out) return {false, "CONFIG_WRITE_FAILED", "cannot write map update config"};
    out << std::setprecision(17)
        << "map:\n  map_id: " << yamlQuote(request.map_id)
        << "\n  version_id: " << yamlQuote(request.version_id)
        << "\ndatabase:\n  root_dir: " << yamlQuote(config_.database.vdb_root_dir)
        << "\ninput:\n";
    writePathList(out, "added_points_paths", request.added_points_paths);
    writePathList(out, "removed_points_paths", request.removed_points_paths);
    out << "  format: " << yamlQuote(request.input_format)
        << "\nupdate:\n  update_time_mode: "
        << (request.update_time_mode == UpdateTimeMode::Manual ? "manual" : "now")
        << "\n  update_time: " << request.update_time
        << "\n  overwrite_original: true"
        << "\n  backup_before_overwrite: "
        << (config_.update.backup_before_overwrite ? "true" : "false")
        << "\npolicy:\n  out_of_range_policy: ignore_and_report"
        << "\n  removed_no_active_latest_policy: ignore_and_report"
        << "\n  added_active_latest_exists_policy: ignore_and_report"
        << "\ncompression:\n  enable_attribute_compression: "
        << (config_.update.enable_attribute_compression ? "true" : "false") << "\n";
    out.close();
    if (!out) return {false, "CONFIG_WRITE_FAILED", "failed while writing map update config"};

    const auto log_path = paths.logs / "map_update.log";
    const auto process = ProcessRunner().run(
        {config_.core_tools.update_executable, "--config", config_path.string()},
        log_path);
    if (!process.started || process.exit_code != 0) {
        std::ostringstream message;
        message << "update_vdb_map failed with exit code " << process.exit_code;
        if (!process.error.empty()) message << ": " << process.error;
        return {false, "MAP_UPDATE_FAILED", message.str()};
    }

    Json::Value metadata;
    Json::Value manifest;
    if (!readJson(metadata_path, metadata, json_error) ||
        !readJson(manifest_path, manifest, json_error)) {
        return {false, "MAP_UPDATE_ARTIFACT_INVALID", json_error};
    }
    const auto report_relative =
        std::filesystem::path(metadata.get("last_update_report", "").asString());
    const double actual_time = metadata.get("last_update_time", 0.0).asDouble();
    if (metadata.get("map_id", "").asString() != request.map_id ||
        metadata.get("version_id", "").asString() != request.version_id ||
        manifest.get("map_id", "").asString() != request.map_id ||
        manifest.get("latest_version", "").asString() != request.version_id ||
        metadata.get("update_count", Json::UInt64(0)).asUInt64() != before_count + 1 ||
        manifest.get("update_count", Json::UInt64(0)).asUInt64() != before_count + 1 ||
        !std::isfinite(actual_time) || actual_time <= 0.0 ||
        (request.update_time_mode == UpdateTimeMode::Manual &&
         std::abs(actual_time - request.update_time) > 1e-9) ||
        !safeRelativePath(report_relative)) {
        return {false, "MAP_UPDATE_ARTIFACT_INVALID",
                "metadata or manifest did not advance exactly one valid update"};
    }
    const auto report_path = version_dir / report_relative;
    Json::Value report;
    if (!std::filesystem::is_regular_file(report_path, ec) ||
        !readJson(report_path, report, json_error) ||
        report.get("status", "").asString() != "success" ||
        report.get("map_id", "").asString() != request.map_id ||
        report.get("version_id", "").asString() != request.version_id ||
        !report["update_time"].isNumeric() ||
        std::abs(report["update_time"].asDouble() - actual_time) > 1e-9) {
        return {false, "MAP_UPDATE_REPORT_INVALID", json_error.empty()
                    ? "update report is missing or inconsistent" : json_error};
    }

    std::filesystem::create_directories(paths.reports, ec);
    if (ec) return {false, "TASK_DIRECTORY_ERROR", ec.message()};
    const auto metadata_snapshot = paths.reports / "metadata_after_update.json";
    const auto manifest_snapshot = paths.reports / "manifest_after_update.json";
    std::filesystem::copy_file(metadata_path, metadata_snapshot,
                               std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) return {false, "UPDATE_SNAPSHOT_FAILED", ec.message()};
    std::filesystem::copy_file(manifest_path, manifest_snapshot,
                               std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) return {false, "UPDATE_SNAPSHOT_FAILED", ec.message()};

    AdapterResult result;
    result.ok = true;
    result.message = "VDB map update completed";
    result.artifact_paths = {report_path.string(), metadata_snapshot.string(),
                             manifest_snapshot.string(), log_path.string()};
    return result;
}

} // namespace backend_comm_exec
