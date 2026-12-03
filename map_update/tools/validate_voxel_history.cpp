#include "map_update/metadata/JsonFile.h"
#include "map_update/service/UpdateResultInspector.h"

#include <json/json.h>

#include <iostream>
#include <string>

namespace {

Json::Value toJson(const map_update::UpdateInspectionResult& result) {
    Json::Value root(Json::objectValue);
    root["schema_version"] = "vdb_history_validation_report_v1";
    root["validation_scope"] = "full_map";
    root["status"] = result.passed ? "passed" : "failed";
    root["checked_vdb_files"] = Json::UInt64(result.checked_vdb_files);
    root["checked_leaf_nodes"] = Json::UInt64(result.checked_leaf_nodes);
    root["checked_voxels"] = Json::UInt64(result.checked_voxels);
    root["checked_records"] = Json::UInt64(result.point_records);
    root["active_uniqueness_violations"] =
        Json::UInt64(result.active_uniqueness_violations);
    root["interval_overlap_violations"] =
        Json::UInt64(result.interval_overlap_violations);
    root["invalid_interval_violations"] =
        Json::UInt64(result.invalid_interval_violations);
    root["history_order_violations"] =
        Json::UInt64(result.history_order_violations);
    root["p_non_zero_records"] = Json::UInt64(result.p_non_zero_records);
    root["total_records"] = Json::UInt64(result.point_records);
    root["active_records"] = Json::UInt64(result.active_records);
    root["historical_records"] = Json::UInt64(result.historical_records);
    root["voxels_with_history"] = Json::UInt64(result.voxels_with_history);
    root["voxels_with_multiple_records"] =
        Json::UInt64(result.voxels_with_multiple_records);
    root["mean_history_depth"] = result.mean_history_depth;
    root["max_history_depth"] = Json::UInt64(result.max_history_depth);
    root["vdb_bytes"] = Json::UInt64(result.vdb_bytes);
    root["message"] = result.message;
    return root;
}

} // namespace

int main(int argc, char** argv) {
    std::string version_dir;
    std::string output;
    for (int i = 1; i + 1 < argc; ++i) {
        const std::string key(argv[i]);
        if (key == "--version-dir") version_dir = argv[++i];
        else if (key == "--output") output = argv[++i];
    }
    if (version_dir.empty() || output.empty()) {
        std::cerr << "usage: validate_voxel_history --version-dir <dir> "
                     "--output <report.json>\n";
        return 2;
    }

    const auto result =
        map_update::UpdateResultInspector().inspect(version_dir, false);
    std::string error;
    if (!map_update::JsonFile::writeAtomic(output, toJson(result), error)) {
        std::cerr << error << '\n';
        return 2;
    }
    std::cout << output << '\n';
    return result.passed ? 0 : 1;
}
