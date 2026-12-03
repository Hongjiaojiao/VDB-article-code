#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <json/json.h>

#include "backend_comm_exec/artifact/ArtifactManager.h"
#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/lock/MapVersionLockManager.h"
#include "backend_comm_exec/model/ApiModels.h"
#include "backend_comm_exec/model/Requests.h"
#include "backend_comm_exec/model/TaskRecord.h"
#include "backend_comm_exec/task/TaskStore.h"

namespace backend_comm_exec {

class BackendApplication {
public:
    explicit BackendApplication(BackendCommExecConfig config);
    ~BackendApplication();

    BackendApplication(const BackendApplication&) = delete;
    BackendApplication& operator=(const BackendApplication&) = delete;

    bool start(std::string& error);
    void stop();

    bool beginUpload(const std::string& file_name,
                     std::uint64_t file_size,
                     UploadRecord& upload,
                     std::string& error);
    bool finishUpload(const std::string& upload_id, std::string& error);
    void failUpload(const std::string& upload_id);

    ApiResponse submitInitialBuild(const InitialMapBuildRequest& request,
                                   double now_timestamp);
    ApiResponse submitHistoryQuery(const DesktopQueryRequest& request,
                                   double now_timestamp);
    ApiResponse submitMapUpdate(const MapUpdateApiRequest& request,
                                double now_timestamp);
    bool currentUpdateWindow(const std::string& map_id,
                             const std::string& version_id,
                             double now_timestamp,
                             Json::Value& response,
                             std::string& error_code,
                             std::string& error);
    bool submitChangeBatch(const ChangeBatchApiRequest& request,
                           double now_timestamp,
                           Json::Value& response,
                           std::string& error_code,
                           std::string& error);
    bool readChangeBatch(const std::string& receipt_id,
                         Json::Value& response) const;
    bool readUpdateWindow(const std::string& window_id,
                          Json::Value& response) const;
    Json::Value readUpdateWindowSettings() const;
    bool setUpdateWindowDurationMinutes(int duration_minutes,
                                        Json::Value& response,
                                        std::string& error_code,
                                        std::string& error);
    // Also used by deterministic integration tests; the production scheduler
    // calls this with the server clock.
    void processDueUpdateWindows(double now_timestamp);

    bool readMapHistory(const std::string& map_id,
                        const std::string& version_id,
                        Json::Value& history,
                        std::string& error) const;
    bool listMaps(Json::Value& catalog, std::string& error) const;
    std::optional<TaskRecord> task(const std::string& task_id) const;
    std::vector<ResultArtifact> taskArtifacts(const std::string& task_id) const;
    bool resolveArtifact(const std::string& result_id,
                         const std::string& file_name,
                         std::filesystem::path& path) const;

    const BackendCommExecConfig& config() const { return config_; }

private:
    using Work = std::function<void()>;

    struct IdempotentUpdateEntry {
        std::string request_signature;
        std::string task_id;
    };

    struct ChangeBatchEntry {
        ChangeBatchApiRequest request;
        std::string receipt_id;
        std::string window_id;
        std::string request_signature;
        std::vector<std::string> added_paths;
        std::vector<std::string> removed_paths;
        std::string status = "accepted";
        std::string error_message;
        double accepted_time = 0.0;
    };

    struct UpdateWindowEntry {
        std::string window_id;
        std::string map_id;
        std::string version_id;
        double start_time = 0.0;
        double end_time = 0.0;
        std::uint64_t base_update_count = 0;
        std::string status = "collecting";
        std::vector<std::string> receipt_ids;
        std::string task_id;
        std::string error_message;
    };

    TaskRecord createTask(TaskType type,
                          ClientType client,
                          const std::string& source_id,
                          const std::string& map_id,
                          const std::string& version_id,
                          double create_time);
    void enqueue(Work work);
    void workerLoop();
    void runInitialBuild(TaskRecord task,
                         InitialMapBuildRequest request,
                         std::filesystem::path uploaded_file);
    void runHistoryQuery(TaskRecord task, NormalizedQueryRequest request);
    void runMapUpdate(TaskRecord task, NormalizedMapUpdateRequest request);
    void runWindowMapUpdate(TaskRecord task,
                            NormalizedMapUpdateRequest request,
                            std::string window_id);
    void finishTask(TaskRecord& task,
                    const AdapterResult& result,
                    const std::vector<std::string>& artifact_types);
    void persistTask(const TaskRecord& task) const;
    void persistResult(const TaskRecord& task,
                       const std::vector<ResultArtifact>& artifacts) const;
    static bool safeIdentifier(const std::string& value);
    bool resolveUploads(const std::vector<std::string>& added_ids,
                        const std::vector<std::string>& removed_ids,
                        std::vector<std::string>& added_paths,
                        std::vector<std::string>& removed_paths,
                        std::string& error_code,
                        std::string& error) const;
    UpdateWindowEntry& ensureWindowLocked(const std::string& map_id,
                                          const std::string& version_id,
                                          double now_timestamp);
    Json::Value windowJsonLocked(const UpdateWindowEntry& window) const;
    Json::Value batchJsonLocked(const ChangeBatchEntry& batch) const;
    void persistWindowLocked(const UpdateWindowEntry& window) const;
    void persistBackendStatusLocked(const std::string& service_status) const;
    void appendDailyUpdateLog(const std::string& event,
                              const Json::Value& fields = Json::Value(Json::objectValue)) const;
    bool restoreUpdateWindows(std::string& error);
    bool reloadUpdateWindowSettings(std::string& error);
    void persistUpdateWindowSettings() const;
    void windowSchedulerLoop();

    BackendCommExecConfig config_;
    TaskStore tasks_;
    ArtifactManager artifacts_;
    MapVersionLockManager locks_;

    mutable std::mutex uploads_mutex_;
    std::unordered_map<std::string, UploadRecord> uploads_;
    std::atomic<std::uint64_t> next_upload_id_{1};
    std::atomic<std::uint64_t> next_task_id_{1};
    std::atomic<std::uint64_t> next_receipt_id_{1};
    std::atomic<int> window_duration_seconds_{600};

    std::mutex idempotency_mutex_;
    std::unordered_map<std::string, IdempotentUpdateEntry> idempotent_updates_;

    mutable std::mutex windows_mutex_;
    std::unordered_map<std::string, UpdateWindowEntry> update_windows_;
    std::unordered_map<std::string, std::string> window_scopes_;
    std::unordered_map<std::string, ChangeBatchEntry> change_batches_;
    std::unordered_map<std::string, std::string> vehicle_window_receipts_;
    std::condition_variable window_cv_;
    std::thread window_scheduler_;
    bool window_stopping_ = false;
    std::atomic<bool> service_running_{false};
    mutable std::mutex status_io_mutex_;

    std::mutex work_mutex_;
    std::condition_variable work_cv_;
    std::deque<Work> work_;
    std::vector<std::thread> workers_;
    bool stopping_ = false;
};

} // namespace backend_comm_exec
