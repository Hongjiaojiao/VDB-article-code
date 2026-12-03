#include "car_detection/BackendMapClient.h"

#include "mqtt_transport/Codec.h"
#include "mqtt_transport/MqttRpcClient.h"

#include <json/json.h>

#include <chrono>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

namespace car_detection {

struct BackendMapClient::Impl {
    explicit Impl(const BackendMapClientConfig& config)
        : client({config.mqtt_host, config.mqtt_port, config.mqtt_client_id,
                  config.mqtt_topic_prefix, 30, config.request_timeout_seconds}) {}

    bool request(const Json::Value& payload, Json::Value& response, std::string& error)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (!started) {
            if (!client.start(error)) return false;
            started = true;
        }
        return client.request(payload, response, error);
    }

    mqtt_transport::MqttRpcClient client;
    std::mutex mutex;
    bool started{false};
};

BackendMapClient::BackendMapClient(BackendMapClientConfig config)
    : config_(std::move(config)), impl_(std::make_shared<Impl>(config_))
{
}

bool BackendMapClient::requestLocalPrior(
    const std::string& map_id, const std::string& version_id,
    double center_x, double center_y, double center_z, double radius_meter,
    std::string& task_id, std::string& error) const
{
    Json::Value request(Json::objectValue);
    request["op"] = "query_prior";
    request["map_id"] = map_id;
    request["version_id"] = version_id;
    request["center_x"] = center_x;
    request["center_y"] = center_y;
    request["center_z"] = center_z;
    request["radius_meter"] = radius_meter;
    Json::Value response;
    if (!impl_->request(request, response, error)) return false;
    task_id = response.get("task_id", "").asString();
    if (task_id.empty()) {
        error = "backend query response is missing task_id";
        return false;
    }
    return true;
}

bool BackendMapClient::waitForTask(const std::string& task_id,
                                   BackendTaskState& state,
                                   std::string& error,
                                   int timeout_seconds) const
{
    const int effective_timeout = timeout_seconds > 0
        ? timeout_seconds : config_.task_timeout_seconds;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(effective_timeout);
    while (std::chrono::steady_clock::now() < deadline) {
        Json::Value request(Json::objectValue);
        request["op"] = "task_status";
        request["task_id"] = task_id;
        Json::Value response;
        if (!impl_->request(request, response, error)) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(config_.poll_interval_milliseconds));
            continue;
        }
        state.task_id = task_id;
        state.status = response.get("status", "").asString();
        state.error_code = response.get("error_code", "").asString();
        state.error_message = response.get("error_message", "").asString();
        if (state.status == "success") return true;
        if (state.status == "failed" || state.status == "cancelled") {
            error = state.error_code + ": " + state.error_message;
            return false;
        }
        std::this_thread::sleep_for(
            std::chrono::milliseconds(config_.poll_interval_milliseconds));
    }
    error = "backend task timed out: " + task_id;
    return false;
}

bool BackendMapClient::downloadTaskArtifact(
    const std::string& task_id, const std::string& artifact_type,
    const std::filesystem::path& destination, std::string& error) const
{
    Json::Value request(Json::objectValue);
    request["op"] = "artifact_info";
    request["task_id"] = task_id;
    request["artifact_type"] = artifact_type;
    Json::Value info;
    if (!impl_->request(request, info, error)) return false;
    const auto size = info.get("file_size", Json::UInt64(0)).asUInt64();
    const auto chunk_size = info.get("chunk_size_bytes", Json::UInt64(0)).asUInt64();
    if (chunk_size == 0) {
        error = "backend returned zero artifact chunk size";
        return false;
    }
    std::error_code ec;
    if (!destination.parent_path().empty())
        std::filesystem::create_directories(destination.parent_path(), ec);
    const auto partial = destination.string() + ".part";
    std::ofstream output(partial, std::ios::binary | std::ios::trunc);
    if (ec || !output) {
        error = ec ? ec.message() : "cannot create artifact file";
        return false;
    }
    const std::uint64_t count = (size + chunk_size - 1) / chunk_size;
    for (std::uint64_t index = 0; index < count; ++index) {
        request = Json::Value(Json::objectValue);
        request["op"] = "artifact_chunk";
        request["result_id"] = info.get("result_id", "").asString();
        request["file_name"] = info.get("file_name", "").asString();
        request["index"] = Json::UInt64(index);
        Json::Value chunk;
        if (!impl_->request(request, chunk, error)) {
            output.close();
            std::filesystem::remove(partial, ec);
            return false;
        }
        std::vector<std::uint8_t> data;
        if (!mqtt_transport::base64Decode(chunk.get("data", "").asString(), data, error)) {
            output.close();
            std::filesystem::remove(partial, ec);
            return false;
        }
        output.write(reinterpret_cast<const char*>(data.data()),
                     static_cast<std::streamsize>(data.size()));
    }
    output.close();
    std::string digest;
    if (!output || !mqtt_transport::sha256File(partial, digest, error) ||
        digest != info.get("sha256", "").asString()) {
        std::filesystem::remove(partial, ec);
        if (error.empty()) error = "downloaded artifact SHA-256 mismatch";
        return false;
    }
    std::filesystem::rename(partial, destination, ec);
    if (ec) {
        std::filesystem::remove(partial, ec);
        error = "failed to publish artifact: " + ec.message();
        return false;
    }
    return true;
}

bool BackendMapClient::uploadPointCloud(const std::filesystem::path& path,
                                        std::string& upload_id,
                                        std::string& error) const
{
    std::error_code ec;
    const auto size = std::filesystem::file_size(path, ec);
    if (ec || size == 0) {
        error = ec ? ec.message() : "point-cloud file is empty";
        return false;
    }
    std::string digest;
    if (!mqtt_transport::sha256File(path, digest, error)) return false;
    Json::Value request(Json::objectValue);
    request["op"] = "upload_begin";
    request["file_name"] = path.filename().string();
    request["file_size"] = Json::UInt64(size);
    request["sha256"] = digest;
    Json::Value response;
    if (!impl_->request(request, response, error)) return false;
    upload_id = response.get("upload_id", "").asString();
    const auto chunk_size = response.get("chunk_size_bytes", Json::UInt64(0)).asUInt64();
    if (upload_id.empty() || chunk_size == 0) {
        error = "backend returned invalid MQTT upload session";
        return false;
    }
    std::ifstream input(path, std::ios::binary);
    std::vector<std::uint8_t> buffer(static_cast<std::size_t>(chunk_size));
    std::uint64_t index = 0;
    while (input) {
        input.read(reinterpret_cast<char*>(buffer.data()),
                   static_cast<std::streamsize>(buffer.size()));
        const auto bytes = input.gcount();
        if (bytes <= 0) break;
        request = Json::Value(Json::objectValue);
        request["op"] = "upload_chunk";
        request["upload_id"] = upload_id;
        request["index"] = Json::UInt64(index++);
        request["data"] = mqtt_transport::base64Encode(
            buffer.data(), static_cast<std::size_t>(bytes));
        if (!impl_->request(request, response, error)) return false;
    }
    request = Json::Value(Json::objectValue);
    request["op"] = "upload_finish";
    request["upload_id"] = upload_id;
    return impl_->request(request, response, error);
}

bool BackendMapClient::requestCurrentUpdateWindow(
    const std::string& map_id, const std::string& version_id,
    BackendUpdateWindow& window, std::string& error) const
{
    Json::Value request(Json::objectValue);
    request["op"] = "current_window";
    request["map_id"] = map_id;
    request["version_id"] = version_id;
    Json::Value response;
    if (!impl_->request(request, response, error)) return false;
    window.window_id = response.get("window_id", "").asString();
    window.status = response.get("status", "").asString();
    window.start_time = response.get("start_time", 0.0).asDouble();
    window.end_time = response.get("end_time", 0.0).asDouble();
    window.duration_minutes = response.get("duration_minutes", 10).asInt();
    window.base_update_count = response.get("base_update_count", Json::UInt64(0)).asUInt64();
    if (window.window_id.empty() || window.status != "collecting" ||
        window.end_time <= window.start_time) {
        error = "backend returned an invalid current update window";
        return false;
    }
    return true;
}

bool BackendMapClient::submitChangeBatch(
    const std::string& map_id, const std::string& version_id,
    const BackendUpdateWindow& window, const std::string& vehicle_id,
    const std::string& batch_id, double observation_start_time,
    double observation_end_time, const std::vector<std::string>& added_upload_ids,
    const std::vector<std::string>& removed_upload_ids,
    std::string& receipt_id, std::string& error) const
{
    Json::Value request(Json::objectValue);
    request["op"] = "change_batch";
    request["map_id"] = map_id;
    request["version_id"] = version_id;
    request["window_id"] = window.window_id;
    request["vehicle_id"] = vehicle_id;
    request["batch_id"] = batch_id;
    request["base_update_count"] = Json::UInt64(window.base_update_count);
    request["observation_start_time"] = observation_start_time;
    request["observation_end_time"] = observation_end_time;
    request["added_upload_ids"] = Json::Value(Json::arrayValue);
    request["removed_upload_ids"] = Json::Value(Json::arrayValue);
    for (const auto& value : added_upload_ids) request["added_upload_ids"].append(value);
    for (const auto& value : removed_upload_ids) request["removed_upload_ids"].append(value);
    Json::Value response;
    if (!impl_->request(request, response, error)) return false;
    receipt_id = response.get("receipt_id", "").asString();
    if (receipt_id.empty() || response.get("window_id", "").asString() != window.window_id) {
        error = "backend change-batch response is missing the expected receipt/window";
        return false;
    }
    return true;
}

bool BackendMapClient::waitForChangeBatch(
    const std::string& receipt_id, BackendChangeBatchState& state,
    std::string& error, int timeout_seconds) const
{
    const int effective_timeout = timeout_seconds > 0
        ? timeout_seconds : config_.task_timeout_seconds;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::seconds(effective_timeout);
    while (std::chrono::steady_clock::now() < deadline) {
        Json::Value request(Json::objectValue);
        request["op"] = "receipt_status";
        request["receipt_id"] = receipt_id;
        Json::Value response;
        if (!impl_->request(request, response, error)) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(config_.poll_interval_milliseconds));
            continue;
        }
        state.receipt_id = receipt_id;
        state.window_id = response.get("window_id", "").asString();
        state.task_id = response.get("task_id", "").asString();
        state.status = response.get("status", "").asString();
        state.error_message = response.get("error_message", "").asString();
        if (state.status == "committed") return true;
        if (state.status == "failed") {
            error = state.error_message.empty() ? "windowed map update failed" : state.error_message;
            return false;
        }
        std::this_thread::sleep_for(
            std::chrono::milliseconds(config_.poll_interval_milliseconds));
    }
    error = "change batch timed out: " + receipt_id;
    return false;
}

} // namespace car_detection
