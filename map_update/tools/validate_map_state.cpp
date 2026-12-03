#include "map_update/metadata/JsonFile.h"
#include "map_update/service/UpdateResultInspector.h"

#include <json/json.h>

#include <iostream>
#include <string>

namespace {

Json::Value stateJson(const map_update::UpdateInspectionResult& state) {
    Json::Value value(Json::objectValue);
    value["validation_passed"] = state.passed;
    value["checked_vdb_files"] = Json::UInt64(state.checked_vdb_files);
    value["checked_leaf_nodes"] = Json::UInt64(state.checked_leaf_nodes);
    value["occupied_record_voxels"] = Json::UInt64(state.checked_voxels);
    value["total_records"] = Json::UInt64(state.point_records);
    value["active_records"] = Json::UInt64(state.active_records);
    value["historical_records"] = Json::UInt64(state.historical_records);
    value["vdb_bytes"] = Json::UInt64(state.vdb_bytes);
    value["message"] = state.message;
    return value;
}

} // namespace

int main(int argc, char** argv) {
    std::string before_dir;
    std::string after_dir;
    std::string update_report_path;
    std::string output;
    for (int i = 1; i + 1 < argc; ++i) {
        const std::string key(argv[i]);
        if (key == "--before-version-dir") before_dir = argv[++i];
        else if (key == "--after-version-dir") after_dir = argv[++i];
        else if (key == "--update-report") update_report_path = argv[++i];
        else if (key == "--output") output = argv[++i];
    }
    if (before_dir.empty() || after_dir.empty() ||
        update_report_path.empty() || output.empty()) {
        std::cerr << "usage: validate_map_state --before-version-dir <dir> "
                     "--after-version-dir <dir> --update-report <report.json> "
                     "--output <report.json>\n";
        return 2;
    }

    const auto before =
        map_update::UpdateResultInspector().inspect(before_dir, false);
    const auto after =
        map_update::UpdateResultInspector().inspect(after_dir, false);
    Json::Value update_report;
    std::string error;
    const bool report_read = map_update::JsonFile::read(
        update_report_path, update_report, error);
    const uint64_t added = report_read
        ? update_report["update_result"].get("added_records", 0).asUInt64()
        : 0;
    const uint64_t closed = report_read
        ? update_report["update_result"].get("closed_records", 0).asUInt64()
        : 0;
    const uint64_t expected_total = before.point_records + added;
    const uint64_t expected_active =
        before.active_records >= closed
            ? before.active_records - closed + added
            : 0;
    const bool total_closed = report_read &&
        after.point_records == expected_total;
    const bool active_closed = report_read && before.active_records >= closed &&
        after.active_records == expected_active;
    const bool passed = before.passed && after.passed &&
        total_closed && active_closed;

    Json::Value root(Json::objectValue);
    root["schema_version"] = "vdb_map_state_validation_report_v1";
    root["validation_scope"] = "full_map";
    root["status"] = passed ? "passed" : "failed";
    root["map_state_before"] = stateJson(before);
    root["map_state_after"] = stateJson(after);
    root["update_report_path"] = update_report_path;
    root["update_effects"]["successfully_added_records"] = Json::UInt64(added);
    root["update_effects"]["successfully_closed_records"] = Json::UInt64(closed);
    root["closure"]["expected_total_records_after"] =
        Json::UInt64(expected_total);
    root["closure"]["actual_total_records_after"] =
        Json::UInt64(after.point_records);
    root["closure"]["total_records_closed"] = total_closed;
    root["closure"]["expected_active_records_after"] =
        Json::UInt64(expected_active);
    root["closure"]["actual_active_records_after"] =
        Json::UInt64(after.active_records);
    root["closure"]["active_records_closed"] = active_closed;
    if (!report_read) root["error"] = error;

    if (!map_update::JsonFile::writeAtomic(output, root, error)) {
        std::cerr << error << '\n';
        return 2;
    }
    std::cout << output << '\n';
    return passed ? 0 : 1;
}
