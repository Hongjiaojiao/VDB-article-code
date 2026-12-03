#include "backend_comm_exec/adapter/InitialVDBBuildAdapter.h"

#include "backend_comm_exec/process/ProcessRunner.h"

#include <json/json.h>

#include <fstream>
#include <iomanip>
#include <sstream>

namespace backend_comm_exec {
namespace {

std::string yamlQuote(const std::string& value)
{
    std::string quoted = "'";
    for (char c : value) {
        if (c == '\'') quoted += "''";
        else quoted += c;
    }
    quoted += '\'';
    return quoted;
}

bool hasVdbFile(const std::filesystem::path& directory)
{
    std::error_code ec;
    for (std::filesystem::recursive_directory_iterator it(directory, ec), end;
         !ec && it != end; it.increment(ec)) {
        if (it->is_regular_file() && it->path().extension() == ".vdb") return true;
    }
    return false;
}

bool readJson(const std::filesystem::path& path, Json::Value& root)
{
    std::ifstream input(path);
    if (!input) return false;
    Json::CharReaderBuilder builder;
    std::string error;
    return Json::parseFromStream(builder, input, &root, &error);
}

bool writeJsonAtomic(const std::filesystem::path& path, const Json::Value& root)
{
    const auto temporary = path.string() + ".backend.tmp";
    std::ofstream output(temporary);
    if (!output) return false;
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &output);
    output << '\n';
    output.close();
    if (!output) return false;
    std::error_code ec;
    std::filesystem::rename(temporary, path, ec);
    return !ec;
}

} // namespace

InitialVDBBuildAdapter::InitialVDBBuildAdapter(const BackendCommExecConfig& config)
    : config_(config)
{
}

AdapterResult InitialVDBBuildAdapter::runBuild(
    const InitialMapBuildRequest& request,
    const std::filesystem::path& uploaded_file,
    const TaskPaths& paths) const
{
    std::error_code ec;
    const auto staging_root = paths.root / "staging_vdb_root";
    const auto staging_version = staging_root / request.map_id / "versions" /
                                 request.version_id;
    const auto final_version = std::filesystem::path(config_.database.vdb_root_dir) /
                               request.map_id / "versions" / request.version_id;
    if (std::filesystem::exists(final_version, ec)) {
        return {false, "MAP_VERSION_EXISTS", "target map version already exists"};
    }
    std::filesystem::create_directories(paths.generated_config, ec);
    if (ec) {
        return {false, "TASK_DIRECTORY_ERROR", ec.message()};
    }
    std::filesystem::create_directories(staging_root, ec);
    if (ec) {
        return {false, "STAGING_DIRECTORY_ERROR", ec.message()};
    }

    const auto config_path = paths.generated_config / "initial_build.yaml";
    std::ofstream out(config_path);
    if (!out) {
        return {false, "CONFIG_WRITE_FAILED", "cannot write initial build config"};
    }
    out << std::setprecision(17)
        << "map:\n"
        << "  map_id: " << yamlQuote(request.map_id) << "\n"
        << "  version_id: " << yamlQuote(request.version_id) << "\n"
        << "input:\n"
        << "  pointcloud_path: " << yamlQuote(uploaded_file.string()) << "\n"
        << "  format: " << yamlQuote(request.input_format) << "\n"
        << "output:\n"
        << "  root_dir: " << yamlQuote(staging_root.string()) << "\n"
        << "  storage_mode: " << yamlQuote(request.storage_mode) << "\n"
        << "vdb:\n"
        << "  voxel_size: " << request.voxel_size << "\n"
        << "  grid_name: points\n"
        << "coordinate:\n"
        << "  mode: openvdb_transform\n"
        << "  origin_x: " << request.origin_x << "\n"
        << "  origin_y: " << request.origin_y << "\n"
        << "  origin_z: " << request.origin_z << "\n"
        << "attributes:\n"
        << "  rgb_default: {r: 255, g: 255, b: 255}\n"
        << "tiling:\n"
        << "  tile_size_x_meter: " << request.tile_size_x_meter << "\n"
        << "  tile_size_y_meter: " << request.tile_size_y_meter << "\n";
    out.close();
    if (!out) {
        return {false, "CONFIG_WRITE_FAILED", "failed while writing initial build config"};
    }

    const auto process = ProcessRunner().run(
        {config_.core_tools.build_executable, "--config", config_path.string()},
        paths.logs / "initial_build.log");
    if (!process.started || process.exit_code != 0) {
        std::ostringstream message;
        message << "build_initial_vdb failed with exit code " << process.exit_code;
        if (!process.error.empty()) message << ": " << process.error;
        return {false, "INITIAL_BUILD_FAILED", message.str()};
    }

    const auto metadata = staging_version / "metadata.json";
    const auto manifest = staging_version / "manifest.json";
    const auto report = staging_version / "build_report.json";
    if (!std::filesystem::is_regular_file(metadata, ec) ||
        !std::filesystem::is_regular_file(manifest, ec) ||
        !std::filesystem::is_regular_file(report, ec) ||
        !hasVdbFile(staging_version)) {
        return {false, "INITIAL_BUILD_ARTIFACT_MISSING",
                "initial build did not produce a complete map version"};
    }

    Json::Value metadata_json;
    Json::Value manifest_json;
    Json::Value report_json;
    if (!readJson(metadata, metadata_json) || !readJson(manifest, manifest_json) ||
        !readJson(report, report_json) ||
        metadata_json.get("map_id", "").asString() != request.map_id ||
        metadata_json.get("version_id", "").asString() != request.version_id ||
        manifest_json.get("map_id", "").asString() != request.map_id ||
        manifest_json.get("latest_version", "").asString() != request.version_id ||
        report_json.get("status", "").asString() != "success" ||
        report_json.get("map_id", request.map_id).asString() != request.map_id ||
        report_json.get("version_id", request.version_id).asString() != request.version_id) {
        return {false, "INITIAL_BUILD_ARTIFACT_INVALID",
                "initial build JSON artifacts are invalid or target a different map"};
    }
    // The core builder ran in staging. Publish reports must point at the durable path.
    report_json["output_dir"] = final_version.string();
    if (!writeJsonAtomic(report, report_json)) {
        return {false, "INITIAL_BUILD_REPORT_REWRITE_FAILED",
                "failed to finalize build_report output_dir"};
    }

    std::filesystem::create_directories(final_version.parent_path(), ec);
    if (ec) return {false, "MAP_PUBLISH_FAILED", ec.message()};
    if (std::filesystem::exists(final_version, ec)) {
        return {false, "MAP_VERSION_EXISTS", "target map version appeared before publish"};
    }
    std::filesystem::rename(staging_version, final_version, ec);
    if (ec) return {false, "MAP_PUBLISH_FAILED", ec.message()};

    AdapterResult result;
    result.ok = true;
    result.message = "initial VDB map built and published";
    result.artifact_paths = {
        (final_version / "metadata.json").string(),
        (final_version / "manifest.json").string(),
        (final_version / "build_report.json").string(),
        (paths.logs / "initial_build.log").string()};
    return result;
}

} // namespace backend_comm_exec
