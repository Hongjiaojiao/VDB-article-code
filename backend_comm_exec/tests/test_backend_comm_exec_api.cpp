#include <cassert>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <thread>
#include <unistd.h>

#include <json/json.h>
#include <yaml-cpp/yaml.h>

#include "backend_comm_exec/service/BackendApplication.h"

using namespace backend_comm_exec;

namespace {

int fakeTool(const std::string& config_path)
{
    const YAML::Node root = YAML::LoadFile(config_path);
    if (config_path.find("initial_build.yaml") != std::string::npos) {
        const std::string map_id = root["map"]["map_id"].as<std::string>();
        const std::string version_id = root["map"]["version_id"].as<std::string>();
        const std::filesystem::path version =
            std::filesystem::path(root["output"]["root_dir"].as<std::string>()) /
            map_id / "versions" / version_id;
        std::filesystem::create_directories(version);
        std::ofstream(version / "map_init.vdb", std::ios::binary) << "fake-vdb";
        std::ofstream(version / "metadata.json")
            << "{\"map_id\":\"" << map_id << "\",\"version_id\":\""
            << version_id << "\",\"storage_mode\":\"single\","
            << "\"update_count\":0,\"last_update_time\":0,\"update_history\":[]}";
        std::ofstream(version / "manifest.json")
            << "{\"map_id\":\"" << map_id << "\",\"latest_version\":\""
            << version_id << "\",\"update_count\":0,\"update_history\":[]}";
        std::ofstream(version / "build_report.json")
            << "{\"status\":\"success\",\"initial_state\":{\"time_begin\":1789870488.8824282}}";
        return 0;
    }
    if (config_path.find("map_update.yaml") != std::string::npos) {
        const std::string map_id = root["map"]["map_id"].as<std::string>();
        const std::string version_id = root["map"]["version_id"].as<std::string>();
        const double update_time = root["update"]["update_time"].as<double>();
        const std::filesystem::path version =
            std::filesystem::path(root["database"]["root_dir"].as<std::string>()) /
            map_id / "versions" / version_id;
        Json::CharReaderBuilder reader;
        Json::Value metadata;
        Json::Value manifest;
        std::string error;
        {
            std::ifstream input(version / "metadata.json");
            assert(Json::parseFromStream(reader, input, &metadata, &error));
        }
        const auto previous_count = metadata.get("update_count", Json::UInt64(0)).asUInt64();
        if (previous_count == 1) {
            assert(root["input"]["added_points_paths"].size() == 2);
            assert(root["input"]["removed_points_paths"].size() == 1);
        }
        {
            std::ifstream input(version / "manifest.json");
            assert(Json::parseFromStream(reader, input, &manifest, &error));
        }
        const std::string relative = "update_reports/update_test.json";
        std::filesystem::create_directories(version / "update_reports");
        std::ofstream(version / relative)
            << "{\"status\":\"success\",\"map_id\":\"" << map_id
            << "\",\"version_id\":\"" << version_id
            << "\",\"update_time\":" << std::setprecision(17) << update_time << "}";
        metadata["update_count"] = Json::UInt64(previous_count + 1);
        metadata["last_update_time"] = update_time;
        metadata["last_update_report"] = relative;
        Json::Value history;
        history["update_time"] = update_time;
        history["report_path"] = relative;
        metadata["update_history"].append(history);
        manifest["update_count"] = Json::UInt64(previous_count + 1);
        manifest["last_update_time"] = update_time;
        manifest["update_history"].append(history);
        Json::StreamWriterBuilder writer;
        writer["indentation"] = "";
        std::ofstream metadata_output(version / "metadata.json");
        std::unique_ptr<Json::StreamWriter> metadata_writer(writer.newStreamWriter());
        metadata_writer->write(metadata, &metadata_output);
        metadata_output.close();
        std::ofstream manifest_output(version / "manifest.json");
        std::unique_ptr<Json::StreamWriter> manifest_writer(writer.newStreamWriter());
        manifest_writer->write(manifest, &manifest_output);
        manifest_output.close();
        return 0;
    }
    if (config_path.find("history_query.yaml") != std::string::npos) {
        assert(root["query"]["query_time_timestamp"].as<double>() == 1789870488.8824282);
        const std::filesystem::path output(root["output"]["path"].as<std::string>());
        const std::filesystem::path report(root["report"]["path"].as<std::string>());
        std::filesystem::create_directories(output.parent_path());
        std::filesystem::create_directories(report.parent_path());
        std::ofstream(output, std::ios::binary)
            << "ply\nformat binary_little_endian 1.0\nelement vertex 0\n"
               "property float x\nproperty float y\nproperty float z\nend_header\n";
        std::ofstream(report)
            << "{\"status\":\"success\","
            << "\"query_target\":{\"map_id\":\""
            << root["map"]["map_id"].as<std::string>()
            << "\",\"version_id\":\""
            << root["map"]["version_id"].as<std::string>()
            << "\"},\"resolved_time_state\":{\"requested_timestamp\":"
            << std::setprecision(17)
            << root["query"]["query_time_timestamp"].as<double>()
            << ",\"resolved_timestamp\":"
            << root["query"]["query_time_timestamp"].as<double>()
            << "},\"point_statistics\":{\"output_points\":0}}";
        return 0;
    }
    return 2;
}

TaskRecord waitForTask(BackendApplication& application, const std::string& task_id)
{
    for (int i = 0; i < 500; ++i) {
        const auto task = application.task(task_id);
        assert(task.has_value());
        if (task->status == TaskStatus::Success || task->status == TaskStatus::Failed) {
            return *task;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    assert(false && "task timed out");
    return {};
}

} // namespace

int main(int argc, char** argv)
{
    if (argc == 3 && std::string(argv[1]) == "--config") {
        return fakeTool(argv[2]);
    }

    const auto unique = std::to_string(::getpid());
    const std::filesystem::path root =
        std::filesystem::path("/tmp") / ("backend_comm_exec_api_test_" + unique);
    std::filesystem::remove_all(root);

    BackendCommExecConfig config;
    config.database.vdb_root_dir = (root / "vdb").string();
    config.database.task_root_dir = (root / "backend").string();
    config.core_tools.build_executable = std::filesystem::absolute(argv[0]).string();
    config.core_tools.query_executable = std::filesystem::absolute(argv[0]).string();
    config.core_tools.update_executable = std::filesystem::absolute(argv[0]).string();
    config.server.worker_threads = 1;
    config.update_window.scheduler_interval_milliseconds = 60000;

    BackendApplication application(config);
    std::string error;
    assert(application.start(error));

    UploadRecord upload;
    assert(application.beginUpload("sample.ply", 4, upload, error));
    std::ofstream(upload.local_path, std::ios::binary) << "data";
    assert(application.finishUpload(upload.upload_id, error));

    InitialMapBuildRequest build;
    build.upload_id = upload.upload_id;
    build.map_id = "mine_test";
    build.version_id = "v000001_initial";
    build.storage_mode = "single";
    const auto submitted_build = application.submitInitialBuild(build, 1780000000.0);
    assert(submitted_build.ok);
    const auto build_task = waitForTask(application, submitted_build.task_id);
    assert(build_task.status == TaskStatus::Success);
    assert(std::filesystem::exists(root / "vdb/mine_test/versions/v000001_initial/map_init.vdb"));
    assert(application.taskArtifacts(build_task.task_id).size() == 4);

    Json::Value catalog;
    assert(application.listMaps(catalog, error));
    assert(catalog["maps"].size() == 1);
    assert(catalog["maps"][0]["map_id"].asString() == "mine_test");
    assert(catalog["maps"][0]["version_id"].asString() == "v000001_initial");
    assert(catalog["maps"][0]["initial_time"].asDouble() == 1789870488.8824282);

    Json::Value history;
    assert(application.readMapHistory("mine_test", "v000001_initial", history, error));
    assert(history["initial_time"].asDouble() == 1789870488.8824282);
    assert(history["updates"].isArray());

    DesktopQueryRequest query;
    query.map_id = "mine_test";
    query.version_id = "v000001_initial";
    query.query_type = QueryType::Global;
    query.time.mode = QueryTimeMode::ExactTimestamp;
    query.time.timestamp = 1789870488.8824282;
    const auto submitted_query = application.submitHistoryQuery(query, 1780000001.0);
    assert(submitted_query.ok);
    const auto query_task = waitForTask(application, submitted_query.task_id);
    assert(query_task.status == TaskStatus::Success);
    const auto query_artifacts = application.taskArtifacts(query_task.task_id);
    assert(query_artifacts.size() == 4);
    assert(query_artifacts[2].artifact_type == "metadata");
    std::filesystem::path resolved;
    assert(application.resolveArtifact(query_artifacts.front().result_id,
                                       query_artifacts.front().file_name,
                                       resolved));
    assert(std::filesystem::is_regular_file(resolved));

    UploadRecord added_upload;
    assert(application.beginUpload("added.pcd", 4, added_upload, error));
    std::ofstream(added_upload.local_path, std::ios::binary) << "data";
    assert(application.finishUpload(added_upload.upload_id, error));

    MapUpdateApiRequest missing_update;
    missing_update.map_id = "mine_test";
    missing_update.version_id = "v000001_initial";
    assert(application.submitMapUpdate(missing_update, 1780000002.0).error_code ==
           "UPLOAD_FILE_MISSING");
    MapUpdateApiRequest duplicate_update = missing_update;
    duplicate_update.added_upload_ids = {added_upload.upload_id, added_upload.upload_id};
    assert(application.submitMapUpdate(duplicate_update, 1780000002.0).error_code ==
           "DUPLICATE_UPLOAD_ID");

    MapUpdateApiRequest update = missing_update;
    update.added_upload_ids = {added_upload.upload_id};
    update.vehicle_id = "truck_001";
    update.batch_id = "batch_0001";
    update.idempotency_key = "truck_001_batch_0001";
    update.update_time_mode = UpdateTimeMode::Manual;
    update.update_time = 1789870500.25;
    const auto submitted_update = application.submitMapUpdate(update, 1780000002.0);
    assert(submitted_update.ok);
    const auto repeated_update = application.submitMapUpdate(update, 1780000002.1);
    assert(repeated_update.ok);
    assert(repeated_update.task_id == submitted_update.task_id);
    MapUpdateApiRequest conflicting_update = update;
    conflicting_update.added_upload_ids.clear();
    conflicting_update.removed_upload_ids = {added_upload.upload_id};
    const auto conflict = application.submitMapUpdate(conflicting_update, 1780000002.2);
    assert(!conflict.ok);
    assert(conflict.error_code == "IDEMPOTENCY_CONFLICT");
    const auto update_task = waitForTask(application, submitted_update.task_id);
    assert(update_task.status == TaskStatus::Success);
    assert(application.taskArtifacts(update_task.task_id).size() == 4);
    assert(application.readMapHistory("mine_test", "v000001_initial", history, error));
    assert(history["update_count"].asUInt64() == 1);
    assert(history["last_update_time"].asDouble() == 1789870500.25);
    assert(history["updates"].size() == 1);

    auto makeUpload = [&](const std::string& name) {
        UploadRecord value;
        assert(application.beginUpload(name, 4, value, error));
        std::ofstream(value.local_path, std::ios::binary) << "data";
        assert(application.finishUpload(value.upload_id, error));
        return value;
    };
    const auto truck1_added = makeUpload("truck1_added.pcd");
    const auto truck1_removed = makeUpload("truck1_removed.pcd");
    const auto truck2_added = makeUpload("truck2_added.pcd");

    constexpr double window_now = 1780000061.0;
    Json::Value current_window;
    std::string window_error_code;
    assert(application.currentUpdateWindow("mine_test", "v000001_initial",
                                           window_now, current_window,
                                           window_error_code, error));
    assert(current_window["status"].asString() == "collecting");
    assert(current_window["end_time"].asDouble() == 1780000200.0);
    const std::string window_id = current_window["window_id"].asString();

    ChangeBatchApiRequest truck1;
    truck1.map_id = "mine_test";
    truck1.version_id = "v000001_initial";
    truck1.window_id = window_id;
    truck1.vehicle_id = "truck_001";
    truck1.batch_id = "window_batch_001";
    truck1.base_update_count = 1;
    truck1.observation_start_time = 1780000000.0;
    truck1.observation_end_time = window_now;
    truck1.added_upload_ids = {truck1_added.upload_id};
    truck1.removed_upload_ids = {truck1_removed.upload_id};
    Json::Value truck1_receipt;
    assert(application.submitChangeBatch(truck1, window_now, truck1_receipt,
                                         window_error_code, error));
    const std::string receipt1 = truck1_receipt["receipt_id"].asString();
    assert(truck1_receipt["window_id"].asString() == window_id);
    Json::Value repeated_receipt;
    assert(application.submitChangeBatch(truck1, window_now + 0.1,
                                         repeated_receipt,
                                         window_error_code, error));
    assert(repeated_receipt["receipt_id"].asString() == receipt1);
    auto conflicting_batch = truck1;
    conflicting_batch.batch_id = "window_batch_002";
    Json::Value ignored;
    assert(!application.submitChangeBatch(conflicting_batch, window_now + 0.2,
                                          ignored, window_error_code, error));
    assert(window_error_code == "VEHICLE_WINDOW_BATCH_CONFLICT");

    ChangeBatchApiRequest truck2 = truck1;
    truck2.vehicle_id = "truck_002";
    truck2.batch_id = "window_batch_001";
    truck2.added_upload_ids = {truck2_added.upload_id};
    truck2.removed_upload_ids.clear();
    Json::Value truck2_receipt;
    assert(application.submitChangeBatch(truck2, window_now + 0.3,
                                         truck2_receipt,
                                         window_error_code, error));

    {
        std::ifstream input(root / "backend/status/current.json");
        Json::CharReaderBuilder reader;
        Json::Value status;
        assert(input && Json::parseFromStream(reader, input, &status, &error));
        assert(status["schema_version"].asString() == "backend_runtime_status_v1");
        assert(status["service_status"].asString() == "running");
        bool found_window = false;
        for (const auto& value : status["windows"]) {
            if (value["window_id"].asString() != window_id) continue;
            found_window = true;
            assert(value["status"].asString() == "collecting");
            assert(value["batches"].size() == 2);
            assert(value["added_file_count"].asUInt64() == 2);
            assert(value["removed_file_count"].asUInt64() == 1);
        }
        assert(found_window);
    }
    {
        const auto logs = root / "backend/update_logs";
        assert(std::filesystem::is_directory(logs));
        std::string contents;
        for (const auto& entry : std::filesystem::directory_iterator(logs)) {
            std::ifstream input(entry.path());
            contents.append(std::istreambuf_iterator<char>(input), {});
        }
        assert(contents.find("\"event\":\"window_opened\"") != std::string::npos);
        assert(contents.find("\"event\":\"batch_received\"") != std::string::npos);
    }

    application.processDueUpdateWindows(current_window["end_time"].asDouble());
    Json::Value closed_window;
    assert(application.readUpdateWindow(window_id, closed_window));
    assert(closed_window["status"].asString() == "updating" ||
           closed_window["status"].asString() == "committed");
    assert(closed_window["batch_count"].asUInt64() == 2);
    const auto window_task = waitForTask(application,
                                         closed_window["task_id"].asString());
    assert(window_task.status == TaskStatus::Success);
    assert(application.readUpdateWindow(window_id, closed_window));
    assert(closed_window["status"].asString() == "committed");
    Json::Value committed_receipt;
    assert(application.readChangeBatch(receipt1, committed_receipt));
    assert(committed_receipt["status"].asString() == "committed");
    {
        std::ifstream input(root / "backend/status/current.json");
        Json::CharReaderBuilder reader;
        Json::Value status;
        assert(input && Json::parseFromStream(reader, input, &status, &error));
        bool found_committed = false;
        for (const auto& value : status["windows"]) {
            if (value["window_id"].asString() == window_id) {
                found_committed = value["status"].asString() == "committed";
            }
        }
        assert(found_committed);
        std::string contents;
        for (const auto& entry : std::filesystem::directory_iterator(
                 root / "backend/update_logs")) {
            std::ifstream log(entry.path());
            contents.append(std::istreambuf_iterator<char>(log), {});
        }
        assert(contents.find("\"event\":\"window_update_committed\"") !=
               std::string::npos);
    }
    assert(application.submitChangeBatch(truck1, 1780000201.0,
                                         repeated_receipt,
                                         window_error_code, error));
    assert(repeated_receipt["receipt_id"].asString() == receipt1);
    assert(application.readMapHistory("mine_test", "v000001_initial", history, error));
    assert(history["update_count"].asUInt64() == 2);
    assert(history["last_update_time"].asDouble() == 1780000200.0);
    assert(history["updates"].size() == 2);

    Json::Value retained_window;
    assert(application.currentUpdateWindow("mine_test", "v000001_initial",
                                           1780000200.0, retained_window,
                                           window_error_code, error));
    assert(retained_window["duration_minutes"].asInt() == 10);
    assert(retained_window["end_time"].asDouble() == 1780000800.0);
    Json::Value settings;
    assert(!application.setUpdateWindowDurationMinutes(
        12, settings, window_error_code, error));
    assert(window_error_code == "INVALID_WINDOW_DURATION");
    assert(application.setUpdateWindowDurationMinutes(
        15, settings, window_error_code, error));
    assert(settings["duration_minutes"].asInt() == 15);
    Json::Value next_window;
    assert(application.currentUpdateWindow("mine_test", "v000001_initial",
                                           1780000201.0, next_window,
                                           window_error_code, error));
    assert(next_window["start_time"].asDouble() == 1780000200.0);
    assert(next_window["end_time"].asDouble() == 1780000800.0);
    assert(next_window["duration_minutes"].asInt() == 10);

    const auto truck3_added = makeUpload("truck3_added.pcd");
    ChangeBatchApiRequest truck3;
    truck3.map_id = "mine_test";
    truck3.version_id = "v000001_initial";
    truck3.window_id = next_window["window_id"].asString();
    truck3.vehicle_id = "truck_003";
    truck3.batch_id = "window_batch_restart";
    truck3.base_update_count = 2;
    truck3.observation_start_time = 1780000200.0;
    truck3.observation_end_time = 1780000201.0;
    truck3.added_upload_ids = {truck3_added.upload_id};
    Json::Value truck3_receipt;
    assert(application.submitChangeBatch(truck3, 1780000201.0,
                                         truck3_receipt,
                                         window_error_code, error));
    const std::string receipt3 = truck3_receipt["receipt_id"].asString();

    InitialMapBuildRequest duplicate = build;
    const auto duplicate_response = application.submitInitialBuild(duplicate, 1780000002.0);
    assert(!duplicate_response.ok);
    assert(duplicate_response.error_code == "MAP_VERSION_EXISTS");
    assert(!application.readMapHistory("../bad", "v", history, error));

    application.stop();
    {
        std::ifstream input(root / "backend/status/current.json");
        Json::CharReaderBuilder reader;
        Json::Value status;
        assert(input && Json::parseFromStream(reader, input, &status, &error));
        assert(status["service_status"].asString() == "stopped");
    }

    BackendApplication restored(config);
    assert(restored.start(error));
    assert(restored.readChangeBatch(receipt3, committed_receipt));
    assert(committed_receipt["status"].asString() == "accepted");
    assert(restored.readUpdateWindowSettings()["duration_minutes"].asInt() == 15);
    // MineScene changes this shared local file directly; the backend reloads it
    // before creating the next window without requiring an HTTP call or restart.
    std::ofstream(config.database.task_root_dir + "/update_windows/settings.json")
        << "{\"schema_version\":\"backend_update_window_settings_v1\","
           "\"duration_minutes\":20}";
    Json::Value restored_retry;
    assert(restored.submitChangeBatch(truck3, 1780000202.0,
                                      restored_retry,
                                      window_error_code, error));
    assert(restored_retry["receipt_id"].asString() == receipt3);
    auto changed_retry = truck3;
    changed_retry.observation_end_time = 1780000202.0;
    assert(!restored.submitChangeBatch(changed_retry, 1780000202.0,
                                       restored_retry,
                                       window_error_code, error));
    assert(window_error_code == "VEHICLE_WINDOW_BATCH_CONFLICT");
    restored.processDueUpdateWindows(1780000800.0);
    Json::Value restored_window;
    assert(restored.readUpdateWindow(next_window["window_id"].asString(),
                                     restored_window));
    const auto restored_task = waitForTask(restored,
                                            restored_window["task_id"].asString());
    assert(restored_task.status == TaskStatus::Success);
    assert(restored.readChangeBatch(receipt3, committed_receipt));
    assert(committed_receipt["status"].asString() == "committed");
    assert(restored.readMapHistory("mine_test", "v000001_initial", history, error));
    assert(history["update_count"].asUInt64() == 3);
    Json::Value resized_window;
    assert(restored.currentUpdateWindow("mine_test", "v000001_initial",
                                        1780000800.0, resized_window,
                                        window_error_code, error));
    assert(resized_window["start_time"].asDouble() == 1780000800.0);
    assert(resized_window["end_time"].asDouble() == 1780002000.0);
    assert(resized_window["duration_minutes"].asInt() == 20);
    restored.stop();
    std::filesystem::remove_all(root);
    return 0;
}
