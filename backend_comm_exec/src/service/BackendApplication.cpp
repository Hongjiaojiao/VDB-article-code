#include "backend_comm_exec/service/BackendApplication.h"

#include "backend_comm_exec/adapter/InitialVDBBuildAdapter.h"
#include "backend_comm_exec/adapter/MapUpdateAdapter.h"
#include "backend_comm_exec/adapter/VDBQueryAdapter.h"
#include "backend_comm_exec/artifact/DownloadFileManager.h"
#include "backend_comm_exec/artifact/ResultPathBuilder.h"
#include "backend_comm_exec/artifact/UploadFileManager.h"
#include "backend_comm_exec/normalize/MapUpdateRequestNormalizer.h"
#include "backend_comm_exec/normalize/QueryRequestNormalizer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unordered_set>

namespace backend_comm_exec {
namespace {

double unixNow()
{
    return std::chrono::duration<double>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string timestampId(double timestamp, std::uint64_t sequence)
{
    const auto value = static_cast<std::time_t>(timestamp);
    std::tm tm{};
    gmtime_r(&value, &tm);
    std::ostringstream out;
    out << std::put_time(&tm, "%Y%m%dT%H%M%SZ") << "_"
        << std::setw(6) << std::setfill('0') << sequence;
    return out.str();
}

bool readJson(const std::filesystem::path& path, Json::Value& root, std::string& error)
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

void writeJsonAtomic(const std::filesystem::path& path, const Json::Value& root)
{
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    const auto temporary = path.string() + ".tmp";
    std::ofstream output(temporary);
    if (!output) return;
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
    writer->write(root, &output);
    output << '\n';
    output.close();
    if (!output) return;
    std::filesystem::rename(temporary, path, ec);
}

std::string localDate(double timestamp)
{
    const auto value = static_cast<std::time_t>(timestamp);
    std::tm tm{};
    localtime_r(&value, &tm);
    std::ostringstream out;
    out << std::put_time(&tm, "%Y-%m-%d");
    return out.str();
}

Json::Value taskJson(const TaskRecord& task)
{
    Json::Value root;
    root["task_id"] = task.task_id;
    root["task_type"] = toString(task.task_type);
    root["status"] = toString(task.status);
    root["source_client"] = toString(task.source_client);
    root["source_id"] = task.source_id;
    root["map_id"] = task.map_id;
    root["version_id"] = task.version_id;
    root["create_time"] = task.create_time;
    root["start_time"] = task.start_time;
    root["finish_time"] = task.finish_time;
    root["progress"] = task.progress;
    root["message"] = task.message;
    root["result_id"] = task.result_id;
    root["error_code"] = task.error_code;
    root["error_message"] = task.error_message;
    return root;
}

} // namespace

BackendApplication::BackendApplication(BackendCommExecConfig config)
    : config_(std::move(config)),
      locks_(std::filesystem::path(config_.database.vdb_root_dir) / ".locks")
{
    window_duration_seconds_.store(config_.update_window.duration_seconds);
}

BackendApplication::~BackendApplication()
{
    stop();
}

bool BackendApplication::start(std::string& error)
{
    std::error_code ec;
    std::filesystem::create_directories(config_.database.task_root_dir, ec);
    if (ec) {
        error = "failed to create task root: " + ec.message();
        return false;
    }
    std::filesystem::create_directories(
        std::filesystem::path(config_.database.task_root_dir) / "uploads", ec);
    if (ec) {
        error = "failed to create upload root: " + ec.message();
        return false;
    }
    if (!restoreUpdateWindows(error)) return false;
    if (workers_.empty()) {
        stopping_ = false;
        for (int i = 0; i < config_.server.worker_threads; ++i) {
            workers_.emplace_back([this]() { workerLoop(); });
        }
    }
    if (config_.update_window.enabled && !window_scheduler_.joinable()) {
        window_stopping_ = false;
        window_scheduler_ = std::thread([this]() { windowSchedulerLoop(); });
    }
    service_running_.store(true);
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        persistBackendStatusLocked("running");
    }
    appendDailyUpdateLog("service_started");
    error.clear();
    return true;
}

void BackendApplication::stop()
{
    if (!service_running_.exchange(false)) return;
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        window_stopping_ = true;
    }
    window_cv_.notify_all();
    if (window_scheduler_.joinable()) window_scheduler_.join();
    {
        std::lock_guard<std::mutex> lock(work_mutex_);
        stopping_ = true;
    }
    work_cv_.notify_all();
    for (auto& worker : workers_) {
        if (worker.joinable()) worker.join();
    }
    workers_.clear();
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        persistBackendStatusLocked("stopped");
    }
    appendDailyUpdateLog("service_stopped");
}

bool BackendApplication::beginUpload(const std::string& file_name,
                                     std::uint64_t file_size,
                                     UploadRecord& upload,
                                     std::string& error)
{
    const std::filesystem::path original(file_name);
    if (file_name.empty() || original.filename().string() != file_name ||
        file_name == "." || file_name == "..") {
        error = "file_name must be a plain file name";
        return false;
    }
    UploadFileManager validator;
    if (!validator.isAllowedExtension(config_, original)) {
        error = "file extension is not allowed";
        return false;
    }
    if (!validator.isAllowedSize(config_, file_size)) {
        error = "upload exceeds max_file_size_bytes";
        return false;
    }

    const double now = unixNow();
    upload.upload_id = "upload_" +
        timestampId(now, next_upload_id_.fetch_add(1));
    upload.original_file_name = file_name;
    upload.file_size_bytes = file_size;
    upload.status = "uploading";
    const auto directory = std::filesystem::path(config_.database.task_root_dir) /
                           "uploads" / upload.upload_id;
    std::error_code ec;
    std::filesystem::create_directories(directory, ec);
    if (ec) {
        error = "failed to create upload directory: " + ec.message();
        return false;
    }
    upload.local_path = (directory / (file_name + ".part")).string();
    {
        std::lock_guard<std::mutex> lock(uploads_mutex_);
        uploads_[upload.upload_id] = upload;
    }
    error.clear();
    return true;
}

bool BackendApplication::finishUpload(const std::string& upload_id,
                                      std::string& error)
{
    std::lock_guard<std::mutex> lock(uploads_mutex_);
    auto it = uploads_.find(upload_id);
    if (it == uploads_.end() || it->second.status != "uploading") {
        error = "upload session not found or not uploading";
        return false;
    }
    const std::filesystem::path partial(it->second.local_path);
    std::error_code ec;
    if (!std::filesystem::is_regular_file(partial, ec) ||
        std::filesystem::file_size(partial, ec) != it->second.file_size_bytes) {
        error = "uploaded file size does not match Content-Length";
        return false;
    }
    auto final_path = partial;
    final_path.replace_extension();
    std::filesystem::rename(partial, final_path, ec);
    if (ec) {
        error = "failed to finalize upload: " + ec.message();
        return false;
    }
    it->second.local_path = final_path.string();
    it->second.status = "ready";
    Json::Value event;
    event["upload_id"] = upload_id;
    event["file_name"] = it->second.original_file_name;
    event["file_size_bytes"] = Json::UInt64(it->second.file_size_bytes);
    appendDailyUpdateLog("upload_ready", event);
    error.clear();
    return true;
}

void BackendApplication::failUpload(const std::string& upload_id)
{
    std::lock_guard<std::mutex> lock(uploads_mutex_);
    const auto it = uploads_.find(upload_id);
    if (it == uploads_.end()) return;
    it->second.status = "failed";
    std::error_code ec;
    std::filesystem::remove(it->second.local_path, ec);
}

TaskRecord BackendApplication::createTask(TaskType type,
                                          ClientType client,
                                          const std::string& source_id,
                                          const std::string& map_id,
                                          const std::string& version_id,
                                          double create_time)
{
    TaskRecord task;
    task.task_id = "task_" + timestampId(
        create_time, next_task_id_.fetch_add(1));
    task.task_type = type;
    task.status = TaskStatus::Pending;
    task.source_client = client;
    task.source_id = source_id;
    task.map_id = map_id;
    task.version_id = version_id;
    task.create_time = create_time;
    task.message = "queued";
    tasks_.save(task);
    persistTask(task);
    return task;
}

bool BackendApplication::safeIdentifier(const std::string& value)
{
    if (value.empty() || value == "." || value == "..") return false;
    return std::all_of(value.begin(), value.end(), [](unsigned char c) {
        return std::isalnum(c) || c == '_' || c == '-' || c == '.';
    });
}

ApiResponse BackendApplication::submitInitialBuild(
    const InitialMapBuildRequest& request, double now_timestamp)
{
    if (!safeIdentifier(request.map_id) || !safeIdentifier(request.version_id)) {
        return {false, "INVALID_MAP_VERSION", "map_id and version_id contain invalid characters"};
    }
    if (!(std::isfinite(request.voxel_size) && request.voxel_size > 0.0) ||
        !(std::isfinite(request.tile_size_x_meter) && request.tile_size_x_meter > 0.0) ||
        !(std::isfinite(request.tile_size_y_meter) && request.tile_size_y_meter > 0.0) ||
        !std::isfinite(request.origin_x) || !std::isfinite(request.origin_y) ||
        !std::isfinite(request.origin_z) ||
        (request.storage_mode != "single" && request.storage_mode != "tiled")) {
        return {false, "INVALID_BUILD_PARAMETERS", "invalid voxel, origin, tile, or storage_mode parameters"};
    }

    UploadRecord upload;
    {
        std::lock_guard<std::mutex> lock(uploads_mutex_);
        const auto it = uploads_.find(request.upload_id);
        if (it == uploads_.end() || it->second.status != "ready") {
            return {false, "UPLOAD_NOT_READY", "upload_id is not ready"};
        }
        upload = it->second;
    }
    const auto final_version = std::filesystem::path(config_.database.vdb_root_dir) /
                               request.map_id / "versions" / request.version_id;
    std::error_code ec;
    if (std::filesystem::exists(final_version, ec)) {
        return {false, "MAP_VERSION_EXISTS", "target map version already exists"};
    }

    TaskRecord task = createTask(TaskType::InitialMapBuild, ClientType::Desktop,
                                 request.upload_id, request.map_id,
                                 request.version_id, now_timestamp);
    enqueue([this, task, request, path = std::filesystem::path(upload.local_path)]() mutable {
        runInitialBuild(std::move(task), request, path);
    });
    return {true, "", "initial map build task queued", task.task_id};
}

ApiResponse BackendApplication::submitHistoryQuery(
    const DesktopQueryRequest& request, double now_timestamp)
{
    if (!safeIdentifier(request.map_id) || !safeIdentifier(request.version_id)) {
        return {false, "INVALID_MAP_VERSION", "map_id and version_id contain invalid characters"};
    }
    NormalizedQueryRequest normalized;
    const auto validation = QueryRequestNormalizer().normalizeDesktopQuery(
        config_, request, normalized);
    if (!validation.ok) return validation;
    if (normalized.output_format != "binary_ply") {
        return {false, "INVALID_OUTPUT_FORMAT", "only binary_ply is supported"};
    }

    TaskRecord task = createTask(TaskType::DesktopQuery, ClientType::Desktop,
                                 "backend_api", request.map_id, request.version_id,
                                 now_timestamp);
    enqueue([this, task, normalized]() mutable {
        runHistoryQuery(std::move(task), normalized);
    });
    return {true, "", "history query task queued", task.task_id};
}

ApiResponse BackendApplication::submitMapUpdate(
    const MapUpdateApiRequest& request, double now_timestamp)
{
    if (!safeIdentifier(request.map_id) || !safeIdentifier(request.version_id)) {
        return {false, "INVALID_MAP_VERSION",
                "map_id and version_id contain invalid characters"};
    }
    if (request.added_upload_ids.empty() && request.removed_upload_ids.empty()) {
        return {false, "UPLOAD_FILE_MISSING",
                "at least one added_upload_id or removed_upload_id is required"};
    }
    if ((!request.vehicle_id.empty() && !safeIdentifier(request.vehicle_id)) ||
        (!request.batch_id.empty() && !safeIdentifier(request.batch_id)) ||
        (!request.idempotency_key.empty() && !safeIdentifier(request.idempotency_key))) {
        return {false, "INVALID_UPDATE_IDENTITY",
                "vehicle_id, batch_id, and idempotency_key must be safe identifiers"};
    }
    if (!request.idempotency_key.empty() &&
        (request.vehicle_id.empty() || request.batch_id.empty())) {
        return {false, "UPDATE_IDENTITY_REQUIRED",
                "vehicle_id and batch_id are required with idempotency_key"};
    }
    const auto version = std::filesystem::path(config_.database.vdb_root_dir) /
                         request.map_id / "versions" / request.version_id;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(version / "metadata.json", ec) ||
        !std::filesystem::is_regular_file(version / "manifest.json", ec)) {
        return {false, "MAP_VERSION_NOT_FOUND", "map metadata or manifest is missing"};
    }

    std::ostringstream signature_builder;
    signature_builder << std::setprecision(17)
                      << request.vehicle_id << '|' << request.batch_id << '|'
                      << request.input_format << '|'
                      << static_cast<int>(request.update_time_mode) << '|'
                      << request.update_time << "|A";
    for (const auto& id : request.added_upload_ids) signature_builder << '|' << id;
    signature_builder << "|R";
    for (const auto& id : request.removed_upload_ids) signature_builder << '|' << id;
    const std::string request_signature = signature_builder.str();
    const std::string idempotency_scope = request.map_id + "/" + request.version_id + "/" +
                                          request.idempotency_key;
    std::unique_lock<std::mutex> idempotency_lock(idempotency_mutex_, std::defer_lock);
    if (!request.idempotency_key.empty()) {
        idempotency_lock.lock();
        const auto existing = idempotent_updates_.find(idempotency_scope);
        if (existing != idempotent_updates_.end()) {
            if (existing->second.request_signature != request_signature) {
                return {false, "IDEMPOTENCY_CONFLICT",
                        "idempotency_key was already used with a different update request"};
            }
            return {true, "", "existing map update task returned",
                    existing->second.task_id};
        }
    }

    MapUpdateUploadRequest internal;
    internal.map_id = request.map_id;
    internal.version_id = request.version_id;
    internal.update_time_mode = request.update_time_mode;
    internal.update_time = request.update_time;
    internal.input_format = request.input_format;
    std::unordered_set<std::string> seen;
    std::string first_upload_id;
    {
        std::lock_guard<std::mutex> lock(uploads_mutex_);
        auto resolve = [&](const std::vector<std::string>& ids,
                           std::vector<std::string>& paths) -> ApiResponse {
            for (const auto& id : ids) {
                if (!seen.insert(id).second) {
                    return {false, "DUPLICATE_UPLOAD_ID",
                            "an upload_id may occur only once in one update request"};
                }
                const auto it = uploads_.find(id);
                if (it == uploads_.end() || it->second.status != "ready") {
                    return {false, "UPLOAD_NOT_READY", "upload_id is not ready: " + id};
                }
                if (first_upload_id.empty()) first_upload_id = id;
                paths.push_back(it->second.local_path);
            }
            return {true, "", "ok"};
        };
        auto resolved = resolve(request.added_upload_ids, internal.added_points_paths);
        if (!resolved.ok) return resolved;
        resolved = resolve(request.removed_upload_ids, internal.removed_points_paths);
        if (!resolved.ok) return resolved;
    }

    NormalizedMapUpdateRequest normalized;
    const auto validation = MapUpdateRequestNormalizer().normalize(internal, normalized);
    if (!validation.ok) return validation;
    const std::string source_id = request.vehicle_id.empty()
                                      ? first_upload_id : request.vehicle_id;
    TaskRecord task = createTask(TaskType::VehicleMapUpdate, ClientType::Vehicle,
                                 source_id, request.map_id,
                                 request.version_id, now_timestamp);
    if (!request.idempotency_key.empty()) {
        idempotent_updates_[idempotency_scope] = {request_signature, task.task_id};
    }
    enqueue([this, task, normalized]() mutable {
        runMapUpdate(std::move(task), normalized);
    });
    return {true, "", "map update task queued", task.task_id};
}

bool BackendApplication::resolveUploads(
    const std::vector<std::string>& added_ids,
    const std::vector<std::string>& removed_ids,
    std::vector<std::string>& added_paths,
    std::vector<std::string>& removed_paths,
    std::string& error_code,
    std::string& error) const
{
    std::unordered_set<std::string> seen;
    std::lock_guard<std::mutex> lock(uploads_mutex_);
    auto resolve = [&](const std::vector<std::string>& ids,
                       std::vector<std::string>& paths) {
        for (const auto& id : ids) {
            if (!seen.insert(id).second) {
                error_code = "DUPLICATE_UPLOAD_ID";
                error = "an upload_id may occur only once in one change batch";
                return false;
            }
            const auto it = uploads_.find(id);
            if (it == uploads_.end() || it->second.status != "ready") {
                error_code = "UPLOAD_NOT_READY";
                error = "upload_id is not ready: " + id;
                return false;
            }
            paths.push_back(it->second.local_path);
        }
        return true;
    };
    return resolve(added_ids, added_paths) &&
           resolve(removed_ids, removed_paths);
}

BackendApplication::UpdateWindowEntry& BackendApplication::ensureWindowLocked(
    const std::string& map_id,
    const std::string& version_id,
    double now_timestamp)
{
    for (auto& item : update_windows_) {
        auto& active = item.second;
        if (active.map_id == map_id && active.version_id == version_id &&
            active.status == "collecting" &&
            (config_.update_window.accelerated_single_vehicle_demo_mode ||
             (now_timestamp >= active.start_time && now_timestamp < active.end_time))) {
            return active;
        }
    }
    const double duration = static_cast<double>(window_duration_seconds_.load());
    double start_time = std::floor(now_timestamp / duration) * duration;
    double latest_end = 0.0;
    for (const auto& item : update_windows_) {
        const auto& previous = item.second;
        if (previous.map_id == map_id && previous.version_id == version_id &&
            (config_.update_window.accelerated_single_vehicle_demo_mode ||
             previous.end_time <= now_timestamp)) {
            latest_end = std::max(latest_end, previous.end_time);
        }
    }
    if (config_.update_window.accelerated_single_vehicle_demo_mode &&
        latest_end > start_time) {
        start_time = latest_end;
    } else if (latest_end > 0.0 && now_timestamp - latest_end < duration) {
        start_time = latest_end;
    }
    const auto start_seconds = static_cast<long long>(start_time);
    const std::string scope = map_id + "/" + version_id + "/" +
                              std::to_string(start_seconds);
    const auto found = window_scopes_.find(scope);
    if (found != window_scopes_.end()) return update_windows_.at(found->second);

    UpdateWindowEntry window;
    window.window_id = "window_" + map_id + "_" + version_id + "_" +
                       std::to_string(start_seconds);
    window.map_id = map_id;
    window.version_id = version_id;
    window.start_time = start_time;
    window.end_time = start_time + duration;
    Json::Value metadata;
    std::string ignored;
    const auto metadata_path = std::filesystem::path(config_.database.vdb_root_dir) /
                               map_id / "versions" / version_id / "metadata.json";
    if (readJson(metadata_path, metadata, ignored)) {
        window.base_update_count =
            metadata.get("update_count", Json::UInt64(0)).asUInt64();
    }
    window_scopes_[scope] = window.window_id;
    auto inserted = update_windows_.emplace(window.window_id, std::move(window));
    persistWindowLocked(inserted.first->second);
    Json::Value event;
    event["map_id"] = map_id;
    event["version_id"] = version_id;
    event["window_id"] = inserted.first->second.window_id;
    event["start_time"] = inserted.first->second.start_time;
    event["end_time"] = inserted.first->second.end_time;
    appendDailyUpdateLog("window_opened", event);
    return inserted.first->second;
}

Json::Value BackendApplication::batchJsonLocked(const ChangeBatchEntry& batch) const
{
    Json::Value root(Json::objectValue);
    root["ok"] = true;
    root["receipt_id"] = batch.receipt_id;
    root["window_id"] = batch.window_id;
    root["map_id"] = batch.request.map_id;
    root["version_id"] = batch.request.version_id;
    root["vehicle_id"] = batch.request.vehicle_id;
    root["batch_id"] = batch.request.batch_id;
    root["status"] = batch.status;
    root["accepted_time"] = batch.accepted_time;
    root["observation_start_time"] = batch.request.observation_start_time;
    root["observation_end_time"] = batch.request.observation_end_time;
    root["added_file_count"] = Json::UInt64(batch.added_paths.size());
    root["removed_file_count"] = Json::UInt64(batch.removed_paths.size());
    root["error_message"] = batch.error_message;
    const auto window = update_windows_.find(batch.window_id);
    root["task_id"] = window == update_windows_.end() ? "" : window->second.task_id;
    return root;
}

Json::Value BackendApplication::windowJsonLocked(
    const UpdateWindowEntry& window) const
{
    Json::Value root(Json::objectValue);
    root["ok"] = true;
    root["window_id"] = window.window_id;
    root["map_id"] = window.map_id;
    root["version_id"] = window.version_id;
    root["start_time"] = window.start_time;
    root["end_time"] = window.end_time;
    root["close_time"] = window.end_time;
    root["base_update_count"] = Json::UInt64(window.base_update_count);
    root["duration_minutes"] =
        static_cast<int>(std::llround((window.end_time - window.start_time) / 60.0));
    root["status"] = window.status;
    root["task_id"] = window.task_id;
    root["error_message"] = window.error_message;
    Json::Value receipts(Json::arrayValue);
    Json::Value vehicles(Json::arrayValue);
    for (const auto& receipt_id : window.receipt_ids) {
        receipts.append(receipt_id);
        const auto batch = change_batches_.find(receipt_id);
        if (batch != change_batches_.end()) vehicles.append(batch->second.request.vehicle_id);
    }
    root["receipt_ids"] = receipts;
    root["vehicle_ids"] = vehicles;
    root["batch_count"] = Json::UInt64(window.receipt_ids.size());
    return root;
}

void BackendApplication::persistWindowLocked(
    const UpdateWindowEntry& window) const
{
    const auto root = std::filesystem::path(config_.database.task_root_dir) /
                      "update_windows" / window.map_id / window.version_id /
                      window.window_id;
    writeJsonAtomic(root / "window.json", windowJsonLocked(window));
    for (const auto& receipt_id : window.receipt_ids) {
        const auto batch = change_batches_.find(receipt_id);
        if (batch != change_batches_.end()) {
            Json::Value value = batchJsonLocked(batch->second);
            Json::Value added(Json::arrayValue);
            Json::Value removed(Json::arrayValue);
            for (const auto& path : batch->second.added_paths) added.append(path);
            for (const auto& path : batch->second.removed_paths) removed.append(path);
            value["added_points_paths"] = added;
            value["removed_points_paths"] = removed;
            value["request_signature"] = batch->second.request_signature;
            value["input_format"] = batch->second.request.input_format;
            if (batch->second.request.base_update_count) {
                value["base_update_count"] =
                    Json::UInt64(*batch->second.request.base_update_count);
            }
            writeJsonAtomic(root / "batches" / (receipt_id + ".json"), value);
        }
    }
    persistBackendStatusLocked(service_running_.load() ? "running" : "stopped");
}

void BackendApplication::persistBackendStatusLocked(
    const std::string& service_status) const
{
    Json::Value root(Json::objectValue);
    root["schema_version"] = "backend_runtime_status_v1";
    root["generated_time"] = unixNow();
    root["service_status"] = service_status;
    root["window_duration_minutes"] = window_duration_seconds_.load() / 60;
    root["accelerated_single_vehicle_demo_mode"] =
        config_.update_window.accelerated_single_vehicle_demo_mode;
    root["window_count_total"] = Json::UInt64(update_windows_.size());
    {
        std::lock_guard<std::mutex> upload_lock(uploads_mutex_);
        std::uint64_t uploading = 0;
        std::uint64_t ready = 0;
        for (const auto& item : uploads_) {
            if (item.second.status == "uploading") ++uploading;
            else if (item.second.status == "ready") ++ready;
        }
        root["uploading_file_count"] = Json::UInt64(uploading);
        root["ready_file_count"] = Json::UInt64(ready);
    }

    std::vector<const UpdateWindowEntry*> ordered;
    ordered.reserve(update_windows_.size());
    for (const auto& item : update_windows_) ordered.push_back(&item.second);
    std::sort(ordered.begin(), ordered.end(), [](const auto* left, const auto* right) {
        return left->end_time > right->end_time;
    });
    if (ordered.size() > 50) ordered.resize(50);

    Json::Value windows(Json::arrayValue);
    for (const auto* window : ordered) {
        Json::Value value = windowJsonLocked(*window);
        Json::Value batches(Json::arrayValue);
        std::uint64_t added_count = 0;
        std::uint64_t removed_count = 0;
        for (const auto& receipt_id : window->receipt_ids) {
            const auto found = change_batches_.find(receipt_id);
            if (found == change_batches_.end()) continue;
            batches.append(batchJsonLocked(found->second));
            added_count += found->second.added_paths.size();
            removed_count += found->second.removed_paths.size();
        }
        value["batches"] = batches;
        value["added_file_count"] = Json::UInt64(added_count);
        value["removed_file_count"] = Json::UInt64(removed_count);
        windows.append(value);
    }
    root["windows"] = windows;

    std::lock_guard<std::mutex> io_lock(status_io_mutex_);
    writeJsonAtomic(std::filesystem::path(config_.database.task_root_dir) /
                        "status" / "current.json",
                    root);
}

void BackendApplication::appendDailyUpdateLog(
    const std::string& event, const Json::Value& fields) const
{
    const double now = unixNow();
    Json::Value entry = fields.isObject() ? fields : Json::Value(Json::objectValue);
    entry["schema_version"] = "backend_daily_update_log_v1";
    entry["timestamp"] = now;
    entry["event"] = event;
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    const std::string line = Json::writeString(builder, entry);

    std::lock_guard<std::mutex> io_lock(status_io_mutex_);
    const auto path = std::filesystem::path(config_.database.task_root_dir) /
                      "update_logs" / (localDate(now) + ".jsonl");
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) return;
    std::ofstream output(path, std::ios::app);
    if (output) output << line << '\n';
}

void BackendApplication::persistUpdateWindowSettings() const
{
    Json::Value root(Json::objectValue);
    root["schema_version"] = "backend_update_window_settings_v1";
    root["duration_minutes"] = window_duration_seconds_.load() / 60;
    writeJsonAtomic(std::filesystem::path(config_.database.task_root_dir) /
                        "update_windows" / "settings.json",
                    root);
}

bool BackendApplication::reloadUpdateWindowSettings(std::string& error)
{
    const auto settings_path = std::filesystem::path(config_.database.task_root_dir) /
                               "update_windows" / "settings.json";
    std::error_code ec;
    if (!std::filesystem::is_regular_file(settings_path, ec)) {
        error.clear();
        return true;
    }
    Json::Value settings;
    if (!readJson(settings_path, settings, error)) return false;
    const int minutes = settings.get("duration_minutes", 0).asInt();
    if (minutes < 10 || minutes > 60 || minutes % 5 != 0) {
        error = "persisted update-window duration must be 10..60 minutes in 5-minute steps";
        return false;
    }
    window_duration_seconds_.store(minutes * 60);
    error.clear();
    return true;
}

bool BackendApplication::restoreUpdateWindows(std::string& error)
{
    std::lock_guard<std::mutex> lock(windows_mutex_);
    update_windows_.clear();
    window_scopes_.clear();
    change_batches_.clear();
    vehicle_window_receipts_.clear();

    const auto root = std::filesystem::path(config_.database.task_root_dir) /
                      "update_windows";
    const auto settings_path = root / "settings.json";
    std::error_code ec;
    if (std::filesystem::is_regular_file(settings_path, ec)) {
        Json::Value settings;
        if (!readJson(settings_path, settings, error)) return false;
        const int minutes = settings.get("duration_minutes", 0).asInt();
        if (minutes < 10 || minutes > 60 || minutes % 5 != 0) {
            error = "persisted update-window duration must be 10..60 minutes in 5-minute steps";
            return false;
        }
        window_duration_seconds_.store(minutes * 60);
    }
    if (!std::filesystem::is_directory(root, ec)) {
        error.clear();
        return true;
    }

    for (std::filesystem::recursive_directory_iterator it(
             root, std::filesystem::directory_options::skip_permission_denied, ec), end;
         !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || it->path().filename() != "window.json") continue;
        Json::Value value;
        if (!readJson(it->path(), value, error)) return false;
        UpdateWindowEntry window;
        window.window_id = value.get("window_id", "").asString();
        window.map_id = value.get("map_id", "").asString();
        window.version_id = value.get("version_id", "").asString();
        window.start_time = value.get("start_time", 0.0).asDouble();
        window.end_time = value.get("end_time", 0.0).asDouble();
        window.base_update_count =
            value.get("base_update_count", Json::UInt64(0)).asUInt64();
        window.status = value.get("status", "collecting").asString();
        window.task_id = value.get("task_id", "").asString();
        window.error_message = value.get("error_message", "").asString();
        if (!safeIdentifier(window.window_id) || !safeIdentifier(window.map_id) ||
            !safeIdentifier(window.version_id) || window.end_time <= window.start_time) {
            error = "invalid persisted update window: " + it->path().string();
            return false;
        }
        for (const auto& receipt : value["receipt_ids"]) {
            if (receipt.isString()) window.receipt_ids.push_back(receipt.asString());
        }

        const auto batch_root = it->path().parent_path() / "batches";
        for (const auto& receipt_id : window.receipt_ids) {
            Json::Value batch_value;
            if (!readJson(batch_root / (receipt_id + ".json"), batch_value, error)) {
                return false;
            }
            ChangeBatchEntry batch;
            batch.receipt_id = receipt_id;
            batch.window_id = window.window_id;
            batch.request.map_id = window.map_id;
            batch.request.version_id = window.version_id;
            batch.request.window_id = window.window_id;
            batch.request.vehicle_id = batch_value.get("vehicle_id", "").asString();
            batch.request.batch_id = batch_value.get("batch_id", "").asString();
            batch.request.input_format = batch_value.get("input_format", "auto").asString();
            batch.request.observation_start_time =
                batch_value.get("observation_start_time", 0.0).asDouble();
            batch.request.observation_end_time =
                batch_value.get("observation_end_time", 0.0).asDouble();
            if (batch_value.isMember("base_update_count")) {
                batch.request.base_update_count =
                    batch_value["base_update_count"].asUInt64();
            }
            batch.request_signature = batch_value.get("request_signature", "").asString();
            batch.status = batch_value.get("status", "accepted").asString();
            batch.accepted_time = batch_value.get("accepted_time", 0.0).asDouble();
            batch.error_message = batch_value.get("error_message", "").asString();
            for (const auto& path : batch_value["added_points_paths"])
                if (path.isString()) batch.added_paths.push_back(path.asString());
            for (const auto& path : batch_value["removed_points_paths"])
                if (path.isString()) batch.removed_paths.push_back(path.asString());
            if (!safeIdentifier(batch.receipt_id) ||
                !safeIdentifier(batch.request.vehicle_id) ||
                !safeIdentifier(batch.request.batch_id)) {
                error = "invalid persisted change batch: " + receipt_id;
                return false;
            }
            change_batches_[receipt_id] = std::move(batch);
            vehicle_window_receipts_[window.window_id + "/" +
                                     change_batches_.at(receipt_id).request.vehicle_id] = receipt_id;
        }

        if (window.status == "updating") {
            Json::Value metadata;
            std::string metadata_error;
            const auto metadata_path =
                std::filesystem::path(config_.database.vdb_root_dir) /
                window.map_id / "versions" / window.version_id / "metadata.json";
            bool committed = false;
            if (readJson(metadata_path, metadata, metadata_error)) {
                for (const auto& update : metadata["update_history"]) {
                    if (std::fabs(update.get("update_time", 0.0).asDouble() -
                                  window.end_time) < 1e-6) {
                        committed = true;
                        break;
                    }
                }
            }
            window.status = committed ? "committed" : "collecting";
            window.error_message.clear();
            for (const auto& receipt_id : window.receipt_ids) {
                change_batches_.at(receipt_id).status =
                    committed ? "committed" : "accepted";
                change_batches_.at(receipt_id).error_message.clear();
            }
        }
        const auto start_seconds = static_cast<long long>(window.start_time);
        window_scopes_[window.map_id + "/" + window.version_id + "/" +
                       std::to_string(start_seconds)] = window.window_id;
        update_windows_[window.window_id] = std::move(window);
    }
    if (ec) {
        error = "failed to scan persisted update windows: " + ec.message();
        return false;
    }
    error.clear();
    return true;
}

bool BackendApplication::currentUpdateWindow(
    const std::string& map_id,
    const std::string& version_id,
    double now_timestamp,
    Json::Value& response,
    std::string& error_code,
    std::string& error)
{
    if (!config_.update_window.enabled) {
        error_code = "UPDATE_WINDOW_DISABLED";
        error = "update-window scheduling is disabled";
        return false;
    }
    if (!safeIdentifier(map_id) || !safeIdentifier(version_id)) {
        error_code = "INVALID_MAP_VERSION";
        error = "map_id and version_id contain invalid characters";
        return false;
    }
    if (!reloadUpdateWindowSettings(error)) {
        error_code = "UPDATE_WINDOW_SETTINGS_INVALID";
        return false;
    }
    const auto version = std::filesystem::path(config_.database.vdb_root_dir) /
                         map_id / "versions" / version_id;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(version / "metadata.json", ec) ||
        !std::filesystem::is_regular_file(version / "manifest.json", ec)) {
        error_code = "MAP_VERSION_NOT_FOUND";
        error = "map metadata or manifest is missing";
        return false;
    }
    std::lock_guard<std::mutex> lock(windows_mutex_);
    response = windowJsonLocked(ensureWindowLocked(map_id, version_id, now_timestamp));
    error_code.clear();
    error.clear();
    return true;
}

bool BackendApplication::submitChangeBatch(
    const ChangeBatchApiRequest& request,
    double now_timestamp,
    Json::Value& response,
    std::string& error_code,
    std::string& error)
{
    if (!config_.update_window.enabled) {
        error_code = "UPDATE_WINDOW_DISABLED";
        error = "update-window scheduling is disabled";
        return false;
    }
    if (!safeIdentifier(request.map_id) || !safeIdentifier(request.version_id)) {
        error_code = "INVALID_MAP_VERSION";
        error = "map_id and version_id contain invalid characters";
        return false;
    }
    if (!request.window_id.empty() && !safeIdentifier(request.window_id)) {
        error_code = "INVALID_UPDATE_WINDOW_ID";
        error = "window_id contains invalid characters";
        return false;
    }
    if (!safeIdentifier(request.vehicle_id) || !safeIdentifier(request.batch_id)) {
        error_code = "INVALID_BATCH_IDENTITY";
        error = "vehicle_id and batch_id are required safe identifiers";
        return false;
    }
    if (request.added_upload_ids.empty() && request.removed_upload_ids.empty()) {
        error_code = "UPLOAD_FILE_MISSING";
        error = "at least one added_upload_id or removed_upload_id is required";
        return false;
    }
    if (!std::isfinite(request.observation_start_time) ||
        !std::isfinite(request.observation_end_time) ||
        request.observation_start_time < 0.0 ||
        request.observation_end_time < request.observation_start_time) {
        error_code = "INVALID_OBSERVATION_TIME";
        error = "observation time range is invalid";
        return false;
    }
    auto signatureFor = [&](const std::string& window_id) {
        std::ostringstream signature;
        signature << std::setprecision(17) << "v2|W|" << window_id
                  << "|B|" << request.batch_id << "|F|" << request.input_format
                  << "|C|";
        if (request.base_update_count) signature << *request.base_update_count;
        else signature << '-';
        signature << "|T|" << request.observation_start_time << '|'
                  << request.observation_end_time << "|A";
        for (const auto& id : request.added_upload_ids) signature << '|' << id;
        signature << "|R";
        for (const auto& id : request.removed_upload_ids) signature << '|' << id;
        return signature.str();
    };
    auto validateWindow = [&](const UpdateWindowEntry& window) {
        if (window.map_id != request.map_id ||
            window.version_id != request.version_id) {
            error_code = "UPDATE_WINDOW_MISMATCH";
            error = "window_id does not belong to the requested map version";
            return false;
        }
        if (window.status != "collecting" ||
            (!config_.update_window.accelerated_single_vehicle_demo_mode &&
             now_timestamp >= window.end_time)) {
            error_code = "UPDATE_WINDOW_CLOSED";
            error = "the assigned update window is already closed";
            return false;
        }
        if (request.observation_start_time < window.start_time ||
            request.observation_end_time > window.end_time) {
            error_code = "OBSERVATION_OUTSIDE_WINDOW";
            error = "observation_start_time and observation_end_time must be inside the assigned window";
            return false;
        }
        if (request.base_update_count &&
            *request.base_update_count != window.base_update_count) {
            error_code = "STALE_BASE_MAP";
            error = "base_update_count does not match the update window base";
            return false;
        }
        return true;
    };

    std::string window_id;
    std::string request_signature;
    std::uint64_t window_base_update_count = 0;
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        UpdateWindowEntry* window = nullptr;
        if (request.window_id.empty()) {
            window = &ensureWindowLocked(request.map_id, request.version_id,
                                         now_timestamp);
        } else {
            const auto found = update_windows_.find(request.window_id);
            if (found == update_windows_.end()) {
                error_code = "UPDATE_WINDOW_NOT_FOUND";
                error = "window_id was not found";
                return false;
            }
            window = &found->second;
        }
        window_id = window->window_id;
        request_signature = signatureFor(window_id);
        const std::string vehicle_scope = window_id + "/" + request.vehicle_id;
        const auto existing = vehicle_window_receipts_.find(vehicle_scope);
        if (existing != vehicle_window_receipts_.end()) {
            const auto& batch = change_batches_.at(existing->second);
            if (batch.request_signature != request_signature) {
                error_code = "VEHICLE_WINDOW_BATCH_CONFLICT";
                error = "this vehicle already submitted a different batch in the window";
                return false;
            }
            response = batchJsonLocked(batch);
            response["message"] = "existing change batch receipt returned";
            error_code.clear();
            error.clear();
            return true;
        }
        if (!validateWindow(*window)) return false;
        window_base_update_count = window->base_update_count;
    }

    Json::Value metadata;
    const auto metadata_path = std::filesystem::path(config_.database.vdb_root_dir) /
                               request.map_id / "versions" / request.version_id /
                               "metadata.json";
    if (!readJson(metadata_path, metadata, error)) {
        error_code = "MAP_VERSION_NOT_FOUND";
        return false;
    }
    if (metadata.get("update_count", Json::UInt64(0)).asUInt64() !=
        window_base_update_count) {
        error_code = "STALE_BASE_MAP";
        error = "the current map version no longer matches the update window base";
        return false;
    }

    std::vector<std::string> added_paths;
    std::vector<std::string> removed_paths;
    if (!resolveUploads(request.added_upload_ids, request.removed_upload_ids,
                        added_paths, removed_paths, error_code, error)) return false;

    std::lock_guard<std::mutex> lock(windows_mutex_);
    const auto found_window = update_windows_.find(window_id);
    if (found_window == update_windows_.end()) {
        error_code = "UPDATE_WINDOW_NOT_FOUND";
        error = "window_id was not found";
        return false;
    }
    auto& window = found_window->second;
    const std::string vehicle_scope = window_id + "/" + request.vehicle_id;
    const auto existing = vehicle_window_receipts_.find(vehicle_scope);
    if (existing != vehicle_window_receipts_.end()) {
        const auto& batch = change_batches_.at(existing->second);
        if (batch.request_signature != request_signature) {
            error_code = "VEHICLE_WINDOW_BATCH_CONFLICT";
            error = "this vehicle already submitted a different batch in the window";
            return false;
        }
        response = batchJsonLocked(batch);
        response["message"] = "existing change batch receipt returned";
        error_code.clear();
        error.clear();
        return true;
    }
    if (!validateWindow(window)) return false;

    ChangeBatchEntry batch;
    batch.request = request;
    batch.request.window_id = window_id;
    batch.receipt_id = "receipt_" + timestampId(
        now_timestamp, next_receipt_id_.fetch_add(1));
    batch.window_id = window_id;
    batch.request_signature = request_signature;
    batch.added_paths = std::move(added_paths);
    batch.removed_paths = std::move(removed_paths);
    batch.accepted_time = now_timestamp;
    const std::string receipt_id = batch.receipt_id;
    change_batches_[receipt_id] = std::move(batch);
    vehicle_window_receipts_[vehicle_scope] = receipt_id;
    window.receipt_ids.push_back(receipt_id);
    persistWindowLocked(window);
    Json::Value event;
    event["map_id"] = request.map_id;
    event["version_id"] = request.version_id;
    event["window_id"] = window_id;
    event["vehicle_id"] = request.vehicle_id;
    event["batch_id"] = request.batch_id;
    event["receipt_id"] = receipt_id;
    event["added_file_count"] = Json::UInt64(change_batches_.at(receipt_id).added_paths.size());
    event["removed_file_count"] = Json::UInt64(change_batches_.at(receipt_id).removed_paths.size());
    appendDailyUpdateLog("batch_received", event);
    response = batchJsonLocked(change_batches_.at(receipt_id));
    response["message"] = "change batch accepted for windowed update";
    error_code.clear();
    error.clear();
    return true;
}

bool BackendApplication::readChangeBatch(const std::string& receipt_id,
                                         Json::Value& response) const
{
    std::lock_guard<std::mutex> lock(windows_mutex_);
    const auto found = change_batches_.find(receipt_id);
    if (found == change_batches_.end()) return false;
    response = batchJsonLocked(found->second);
    return true;
}

bool BackendApplication::readUpdateWindow(const std::string& window_id,
                                          Json::Value& response) const
{
    std::lock_guard<std::mutex> lock(windows_mutex_);
    const auto found = update_windows_.find(window_id);
    if (found == update_windows_.end()) return false;
    response = windowJsonLocked(found->second);
    return true;
}

Json::Value BackendApplication::readUpdateWindowSettings() const
{
    Json::Value response(Json::objectValue);
    response["ok"] = true;
    response["duration_minutes"] = window_duration_seconds_.load() / 60;
    Json::Value allowed(Json::arrayValue);
    for (int minutes = 10; minutes <= 60; minutes += 5) allowed.append(minutes);
    response["allowed_duration_minutes"] = allowed;
    response["step_minutes"] = 5;
    response["minimum_minutes"] = 10;
    response["maximum_minutes"] = 60;
    std::lock_guard<std::mutex> lock(windows_mutex_);
    std::uint64_t active = 0;
    for (const auto& item : update_windows_) {
        if (item.second.status == "collecting" || item.second.status == "updating") ++active;
    }
    response["active_window_count"] = Json::UInt64(active);
    response["message"] =
        "active windows retain their boundaries; the setting applies to newly created windows";
    return response;
}

bool BackendApplication::setUpdateWindowDurationMinutes(
    int duration_minutes,
    Json::Value& response,
    std::string& error_code,
    std::string& error)
{
    if (duration_minutes < 10 || duration_minutes > 60 ||
        duration_minutes % 5 != 0) {
        error_code = "INVALID_WINDOW_DURATION";
        error = "duration_minutes must be one of 10, 15, 20, ..., 60";
        return false;
    }
    window_duration_seconds_.store(duration_minutes * 60);
    persistUpdateWindowSettings();
    response = readUpdateWindowSettings();
    response["message"] =
        "update-window duration saved; active windows are unchanged";
    error_code.clear();
    error.clear();
    return true;
}

void BackendApplication::processDueUpdateWindows(double now_timestamp)
{
    struct DueWork {
        TaskRecord task;
        NormalizedMapUpdateRequest request;
        std::string window_id;
    };
    std::vector<DueWork> due;
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        for (auto& item : update_windows_) {
            auto& window = item.second;
            if (window.status != "collecting") continue;
            if (config_.update_window.accelerated_single_vehicle_demo_mode) {
                if (window.receipt_ids.empty()) continue;
            } else if (now_timestamp < window.end_time) {
                continue;
            }
            if (window.receipt_ids.empty()) {
                window.status = "skipped";
                persistWindowLocked(window);
                Json::Value event;
                event["map_id"] = window.map_id;
                event["version_id"] = window.version_id;
                event["window_id"] = window.window_id;
                appendDailyUpdateLog("window_skipped_empty", event);
                continue;
            }
            Json::Value metadata;
            std::string read_error;
            const auto metadata_path =
                std::filesystem::path(config_.database.vdb_root_dir) /
                window.map_id / "versions" / window.version_id / "metadata.json";
            if (!readJson(metadata_path, metadata, read_error) ||
                metadata.get("update_count", Json::UInt64(0)).asUInt64() !=
                    window.base_update_count) {
                window.status = "failed";
                window.error_message = read_error.empty()
                    ? "map update_count changed while the window was collecting"
                    : read_error;
                for (const auto& receipt_id : window.receipt_ids) {
                    auto& batch = change_batches_.at(receipt_id);
                    batch.status = "failed";
                    batch.error_message = window.error_message;
                }
                persistWindowLocked(window);
                Json::Value event;
                event["map_id"] = window.map_id;
                event["version_id"] = window.version_id;
                event["window_id"] = window.window_id;
                event["error_message"] = window.error_message;
                appendDailyUpdateLog("window_update_failed", event);
                continue;
            }
            NormalizedMapUpdateRequest request;
            request.map_id = window.map_id;
            request.version_id = window.version_id;
            request.update_time_mode = UpdateTimeMode::Manual;
            request.update_time = window.end_time;
            request.input_format = "auto";
            for (const auto& receipt_id : window.receipt_ids) {
                auto& batch = change_batches_.at(receipt_id);
                request.added_points_paths.insert(request.added_points_paths.end(),
                                                  batch.added_paths.begin(), batch.added_paths.end());
                request.removed_points_paths.insert(request.removed_points_paths.end(),
                                                    batch.removed_paths.begin(), batch.removed_paths.end());
                batch.status = "updating";
            }
            TaskRecord task = createTask(TaskType::VehicleMapUpdate, ClientType::System,
                                         window.window_id, window.map_id,
                                         window.version_id, now_timestamp);
            window.status = "updating";
            window.task_id = task.task_id;
            persistWindowLocked(window);
            Json::Value event;
            event["map_id"] = window.map_id;
            event["version_id"] = window.version_id;
            event["window_id"] = window.window_id;
            event["task_id"] = window.task_id;
            event["batch_count"] = Json::UInt64(window.receipt_ids.size());
            event["added_file_count"] = Json::UInt64(request.added_points_paths.size());
            event["removed_file_count"] = Json::UInt64(request.removed_points_paths.size());
            event["logical_window_duration_seconds"] = window.end_time - window.start_time;
            event["accelerated_single_vehicle_demo_mode"] =
                config_.update_window.accelerated_single_vehicle_demo_mode;
            appendDailyUpdateLog("window_update_queued", event);
            due.push_back({std::move(task), std::move(request), window.window_id});
        }
    }
    for (auto& work : due) {
        enqueue([this, work = std::move(work)]() mutable {
            runWindowMapUpdate(std::move(work.task), std::move(work.request),
                               std::move(work.window_id));
        });
    }
}

void BackendApplication::windowSchedulerLoop()
{
    double last_status_time = 0.0;
    while (true) {
        {
            std::unique_lock<std::mutex> lock(windows_mutex_);
            if (window_cv_.wait_for(
                    lock,
                    std::chrono::milliseconds(
                        config_.update_window.scheduler_interval_milliseconds),
                    [this]() { return window_stopping_; })) return;
        }
        const double now = unixNow();
        processDueUpdateWindows(now);
        if (now - last_status_time >= 2.0) {
            std::lock_guard<std::mutex> lock(windows_mutex_);
            persistBackendStatusLocked("running");
            last_status_time = now;
        }
    }
}

void BackendApplication::enqueue(Work work)
{
    {
        std::lock_guard<std::mutex> lock(work_mutex_);
        work_.push_back(std::move(work));
    }
    work_cv_.notify_one();
}

void BackendApplication::workerLoop()
{
    while (true) {
        Work work;
        {
            std::unique_lock<std::mutex> lock(work_mutex_);
            work_cv_.wait(lock, [this]() { return stopping_ || !work_.empty(); });
            if (stopping_ && work_.empty()) return;
            work = std::move(work_.front());
            work_.pop_front();
        }
        work();
    }
}

void BackendApplication::runInitialBuild(TaskRecord task,
                                         InitialMapBuildRequest request,
                                         std::filesystem::path uploaded_file)
{
    task.status = TaskStatus::Running;
    task.start_time = unixNow();
    task.progress = 0.1;
    task.message = "building initial VDB map";
    tasks_.update(task);
    persistTask(task);
    auto map_lock = locks_.acquireWrite(task.map_id, task.version_id);
    if (!map_lock.ownsLock()) {
        finishTask(task, {false, "MAP_LOCK_FAILED",
                          "failed to acquire the map-version write lock"}, {});
        return;
    }
    const TaskPaths paths = ResultPathBuilder().buildTaskPaths(config_, task.task_id);
    const AdapterResult result = InitialVDBBuildAdapter(config_).runBuild(
        request, uploaded_file, paths);
    finishTask(task, result, {"metadata", "manifest", "build_report", "log"});
}

void BackendApplication::runHistoryQuery(TaskRecord task,
                                         NormalizedQueryRequest request)
{
    task.status = TaskStatus::Running;
    task.start_time = unixNow();
    task.progress = 0.1;
    task.message = "querying VDB history";
    tasks_.update(task);
    persistTask(task);
    auto map_lock = locks_.acquireRead(task.map_id, task.version_id);
    if (!map_lock.ownsLock()) {
        finishTask(task, {false, "MAP_LOCK_FAILED",
                          "failed to acquire the map-version read lock"}, {});
        return;
    }
    const TaskPaths paths = ResultPathBuilder().buildTaskPaths(config_, task.task_id);
    const AdapterResult result = VDBQueryAdapter(config_).runQuery(request, paths);
    finishTask(task, result, {"point_cloud", "query_report", "metadata", "log"});
}

void BackendApplication::runMapUpdate(TaskRecord task,
                                      NormalizedMapUpdateRequest request)
{
    task.status = TaskStatus::Running;
    task.start_time = unixNow();
    task.progress = 0.1;
    task.message = "updating VDB map";
    tasks_.update(task);
    persistTask(task);
    auto map_lock = locks_.acquireWrite(task.map_id, task.version_id);
    if (!map_lock.ownsLock()) {
        finishTask(task, {false, "MAP_LOCK_FAILED",
                          "failed to acquire the map-version write lock"}, {});
        return;
    }
    const TaskPaths paths = ResultPathBuilder().buildTaskPaths(config_, task.task_id);
    const AdapterResult result = MapUpdateAdapter(config_).runUpdate(request, paths);
    finishTask(task, result, {"update_report", "metadata", "manifest", "log"});
}

void BackendApplication::runWindowMapUpdate(
    TaskRecord task,
    NormalizedMapUpdateRequest request,
    std::string window_id)
{
    task.status = TaskStatus::Running;
    task.start_time = unixNow();
    task.progress = 0.1;
    task.message = "updating VDB map from one change window";
    tasks_.update(task);
    persistTask(task);
    {
        Json::Value event;
        event["map_id"] = task.map_id;
        event["version_id"] = task.version_id;
        event["window_id"] = window_id;
        event["task_id"] = task.task_id;
        event["queue_wait_seconds"] = task.start_time - task.create_time;
        event["accelerated_single_vehicle_demo_mode"] =
            config_.update_window.accelerated_single_vehicle_demo_mode;
        appendDailyUpdateLog("window_update_started", event);
    }
    auto map_lock = locks_.acquireWrite(task.map_id, task.version_id);
    if (!map_lock.ownsLock()) {
        finishTask(task, {false, "MAP_LOCK_FAILED",
                          "failed to acquire the map-version write lock"}, {});
        std::lock_guard<std::mutex> lock(windows_mutex_);
        const auto found = update_windows_.find(window_id);
        if (found != update_windows_.end()) {
            found->second.status = "failed";
            found->second.error_message = "failed to acquire the map-version write lock";
            for (const auto& receipt_id : found->second.receipt_ids) {
                auto& batch = change_batches_.at(receipt_id);
                batch.status = "failed";
                batch.error_message = found->second.error_message;
            }
            persistWindowLocked(found->second);
            Json::Value event;
            event["map_id"] = found->second.map_id;
            event["version_id"] = found->second.version_id;
            event["window_id"] = found->second.window_id;
            event["task_id"] = found->second.task_id;
            event["error_message"] = found->second.error_message;
            appendDailyUpdateLog("window_update_failed", event);
        }
        return;
    }
    const TaskPaths paths = ResultPathBuilder().buildTaskPaths(config_, task.task_id);
    const AdapterResult result = MapUpdateAdapter(config_).runUpdate(request, paths);
    finishTask(task, result, {"update_report", "metadata", "manifest", "log"});

    std::lock_guard<std::mutex> lock(windows_mutex_);
    const auto found = update_windows_.find(window_id);
    if (found == update_windows_.end()) return;
    auto& window = found->second;
    window.status = result.ok ? "committed" : "failed";
    window.error_message = result.ok ? "" : result.message;
    for (const auto& receipt_id : window.receipt_ids) {
        auto& batch = change_batches_.at(receipt_id);
        batch.status = result.ok ? "committed" : "failed";
        batch.error_message = result.ok ? "" : result.message;
    }
    persistWindowLocked(window);
    Json::Value event;
    event["map_id"] = window.map_id;
    event["version_id"] = window.version_id;
    event["window_id"] = window.window_id;
    event["task_id"] = window.task_id;
    event["batch_count"] = Json::UInt64(window.receipt_ids.size());
    event["update_elapsed_seconds"] = task.finish_time - task.start_time;
    event["task_total_elapsed_seconds"] = task.finish_time - task.create_time;
    double first_batch_accepted_time = task.finish_time;
    for (const auto& receipt_id : window.receipt_ids) {
        const auto batch = change_batches_.find(receipt_id);
        if (batch != change_batches_.end()) {
            first_batch_accepted_time = std::min(
                first_batch_accepted_time, batch->second.accepted_time);
        }
    }
    event["elapsed_since_first_batch_seconds"] =
        task.finish_time - first_batch_accepted_time;
    event["logical_window_duration_seconds"] = window.end_time - window.start_time;
    event["accelerated_single_vehicle_demo_mode"] =
        config_.update_window.accelerated_single_vehicle_demo_mode;
    if (!result.ok) event["error_message"] = result.message;
    appendDailyUpdateLog(result.ok ? "window_update_committed" : "window_update_failed",
                         event);
}

void BackendApplication::finishTask(
    TaskRecord& task,
    const AdapterResult& result,
    const std::vector<std::string>& artifact_types)
{
    std::vector<ResultArtifact> registered;
    if (result.ok) {
        for (std::size_t i = 0; i < result.artifact_paths.size(); ++i) {
            const std::string type = i < artifact_types.size()
                                         ? artifact_types[i]
                                         : "artifact";
            registered.push_back(artifacts_.registerArtifact(
                task.task_id, type, result.artifact_paths[i]));
        }
        task.status = TaskStatus::Success;
        task.progress = 1.0;
        task.message = result.message;
        if (!registered.empty()) task.result_id = registered.front().result_id;
    } else {
        task.status = TaskStatus::Failed;
        task.message = result.message;
        task.error_code = result.error_code;
        task.error_message = result.message;
    }
    task.finish_time = unixNow();
    tasks_.update(task);
    persistTask(task);
    persistResult(task, registered);
}

void BackendApplication::persistTask(const TaskRecord& task) const
{
    const auto paths = ResultPathBuilder().buildTaskPaths(config_, task.task_id);
    writeJsonAtomic(paths.task_json, taskJson(task));
}

void BackendApplication::persistResult(
    const TaskRecord& task,
    const std::vector<ResultArtifact>& artifacts) const
{
    Json::Value root;
    root["task"] = taskJson(task);
    Json::Value array(Json::arrayValue);
    for (const auto& artifact : artifacts) {
        Json::Value item;
        item["result_id"] = artifact.result_id;
        item["artifact_type"] = artifact.artifact_type;
        item["file_name"] = artifact.file_name;
        item["download_url"] = artifact.download_url;
        item["file_size_bytes"] = Json::UInt64(artifact.file_size_bytes);
        array.append(item);
    }
    root["artifacts"] = array;
    writeJsonAtomic(ResultPathBuilder().buildTaskPaths(config_, task.task_id).result_json,
                    root);
}

bool BackendApplication::readMapHistory(const std::string& map_id,
                                        const std::string& version_id,
                                        Json::Value& history,
                                        std::string& error) const
{
    if (!safeIdentifier(map_id) || !safeIdentifier(version_id)) {
        error = "invalid map_id or version_id";
        return false;
    }
    const auto version = std::filesystem::path(config_.database.vdb_root_dir) /
                         map_id / "versions" / version_id;
    Json::Value metadata;
    Json::Value report;
    if (!readJson(version / "metadata.json", metadata, error)) return false;
    if (!readJson(version / "build_report.json", report, error)) return false;
    if (metadata.get("map_id", "").asString() != map_id ||
        metadata.get("version_id", "").asString() != version_id) {
        error = "metadata map/version does not match request";
        return false;
    }
    history = Json::Value(Json::objectValue);
    history["schema_version"] = "backend_map_history_v1";
    history["map_id"] = map_id;
    history["version_id"] = version_id;
    history["initial_time"] = report["initial_state"].get("time_begin", 0.0);
    history["last_update_time"] = metadata.get("last_update_time", 0.0);
    history["update_count"] = metadata.get("update_count", Json::UInt64(0));
    history["updates"] = metadata.isMember("update_history")
                             ? metadata["update_history"]
                             : Json::Value(Json::arrayValue);
    return true;
}

bool BackendApplication::listMaps(Json::Value& catalog, std::string& error) const
{
    catalog = Json::Value(Json::objectValue);
    catalog["schema_version"] = "backend_map_catalog_v1";
    Json::Value maps(Json::arrayValue);
    const auto database_root = std::filesystem::path(config_.database.vdb_root_dir);
    std::error_code ec;
    if (!std::filesystem::is_directory(database_root, ec)) {
        error = "VDB database root is not a directory";
        return false;
    }

    std::vector<std::filesystem::path> map_roots;
    for (std::filesystem::directory_iterator it(
             database_root, std::filesystem::directory_options::skip_permission_denied, ec), end;
         !ec && it != end; it.increment(ec)) {
        if (it->is_directory(ec)) map_roots.push_back(it->path());
    }
    if (ec) {
        error = "failed to scan VDB database root: " + ec.message();
        return false;
    }
    std::sort(map_roots.begin(), map_roots.end());

    for (const auto& map_root : map_roots) {
        const std::string map_id = map_root.filename().string();
        const auto versions_root = map_root / "versions";
        if (!safeIdentifier(map_id) || !std::filesystem::is_directory(versions_root, ec)) {
            ec.clear();
            continue;
        }

        std::vector<std::filesystem::path> version_roots;
        for (std::filesystem::directory_iterator it(
                 versions_root, std::filesystem::directory_options::skip_permission_denied, ec), end;
             !ec && it != end; it.increment(ec)) {
            if (it->is_directory(ec)) version_roots.push_back(it->path());
        }
        if (ec) {
            ec.clear();
            continue;
        }
        std::sort(version_roots.begin(), version_roots.end());

        for (const auto& version_root : version_roots) {
            const std::string version_id = version_root.filename().string();
            if (!safeIdentifier(version_id)) continue;

            Json::Value metadata;
            Json::Value manifest;
            Json::Value report;
            std::string read_error;
            if (!readJson(version_root / "metadata.json", metadata, read_error) ||
                !readJson(version_root / "manifest.json", manifest, read_error) ||
                !readJson(version_root / "build_report.json", report, read_error)) {
                continue;
            }
            if (metadata.get("map_id", "").asString() != map_id ||
                metadata.get("version_id", "").asString() != version_id ||
                manifest.get("map_id", "").asString() != map_id) {
                continue;
            }

            Json::Value item(Json::objectValue);
            item["map_id"] = map_id;
            item["version_id"] = version_id;
            item["storage_mode"] = metadata.get("storage_mode", "single");
            item["voxel_size"] = metadata.get("voxel_size", 0.0);
            const Json::Value& tiling = metadata["tiling"];
            item["tile_size_x_meter"] = tiling.get("tile_size_x_meter", 100.0);
            item["tile_size_y_meter"] = tiling.get("tile_size_y_meter", 100.0);
            const double initial_time = report["initial_state"].get("time_begin", 0.0).asDouble();
            double latest_time = std::max(initial_time, metadata.get("last_update_time", 0.0).asDouble());
            for (const auto& update : metadata["update_history"]) {
                latest_time = std::max(latest_time, update.get("update_time", 0.0).asDouble());
            }
            item["initial_time"] = initial_time;
            item["latest_time"] = latest_time;
            item["update_count"] = metadata.get("update_count", Json::UInt64(0));

            const Json::Value* manifest_version = nullptr;
            for (const auto& version : manifest["versions"]) {
                if (version.get("version_id", "").asString() == version_id) {
                    manifest_version = &version;
                    break;
                }
            }
            Json::Value tiles(Json::arrayValue);
            if (manifest_version) {
                for (const auto& tile : (*manifest_version)["tiles"]) {
                    const Json::Value& key = tile["tile_key"];
                    if (!key.isArray() || key.size() != 2) continue;
                    Json::Value tile_item(Json::objectValue);
                    tile_item["x"] = key[0];
                    tile_item["y"] = key[1];
                    tile_item["path"] = tile.get("path", "");
                    tile_item["file_exists"] = std::filesystem::is_regular_file(
                        version_root / tile.get("path", "").asString(), ec);
                    ec.clear();
                    tiles.append(tile_item);
                }
            }
            item["tiles"] = tiles;

            const Json::Value& voxel_bounds = metadata["voxel_bounds"];
            if (voxel_bounds.isObject()) {
                const double voxel_size = metadata.get("voxel_size", 0.0).asDouble();
                const Json::Value& coordinate = metadata["coordinate"];
                Json::Value bounds(Json::objectValue);
                bounds["min_x"] = coordinate.get("origin_x", 0.0).asDouble() +
                    voxel_bounds.get("min_x", 0).asDouble() * voxel_size;
                bounds["max_x"] = coordinate.get("origin_x", 0.0).asDouble() +
                    voxel_bounds.get("max_x", 0).asDouble() * voxel_size;
                bounds["min_y"] = coordinate.get("origin_y", 0.0).asDouble() +
                    voxel_bounds.get("min_y", 0).asDouble() * voxel_size;
                bounds["max_y"] = coordinate.get("origin_y", 0.0).asDouble() +
                    voxel_bounds.get("max_y", 0).asDouble() * voxel_size;
                item["bounds"] = bounds;
            }
            maps.append(item);
        }
    }
    catalog["maps"] = maps;
    error.clear();
    return true;
}

std::optional<TaskRecord> BackendApplication::task(const std::string& task_id) const
{
    return tasks_.get(task_id);
}

std::vector<ResultArtifact> BackendApplication::taskArtifacts(
    const std::string& task_id) const
{
    return artifacts_.artifactsForTask(task_id);
}

bool BackendApplication::resolveArtifact(const std::string& result_id,
                                         const std::string& file_name,
                                         std::filesystem::path& path) const
{
    return DownloadFileManager().resolveRegisteredFile(
        artifacts_, result_id, file_name, path);
}

} // namespace backend_comm_exec
