#include "backend_comm_exec/mqtt/MqttGateway.h"

#include "backend_comm_exec/service/BackendApplication.h"
#include "mqtt_transport/Codec.h"

#include <mosquitto.h>

#include <chrono>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <vector>

namespace backend_comm_exec {
namespace {

double unixNow()
{
    return std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string jsonText(const Json::Value& value)
{
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    return Json::writeString(builder, value);
}

bool parseJson(const void* data, int size, Json::Value& value)
{
    Json::CharReaderBuilder builder;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    std::string error;
    const char* begin = static_cast<const char*>(data);
    return reader->parse(begin, begin + size, &value, &error) && value.isObject();
}

Json::Value failure(const std::string& code, const std::string& message)
{
    Json::Value response(Json::objectValue);
    response["ok"] = false;
    response["error_code"] = code;
    response["message"] = message;
    return response;
}

Json::Value apiResponse(const ApiResponse& value)
{
    Json::Value response(Json::objectValue);
    response["ok"] = value.ok;
    response["error_code"] = value.error_code;
    response["message"] = value.message;
    response["task_id"] = value.task_id;
    response["result_id"] = value.result_id;
    return response;
}

} // namespace

struct MqttGateway::Impl {
    struct UploadSession {
        UploadRecord record;
        std::ofstream output;
        std::uint64_t bytes{0};
        std::uint64_t next_chunk{0};
        std::string expected_sha256;
    };

    explicit Impl(BackendApplication& value) : application(value) {}
    BackendApplication& application;
    mosquitto* client{nullptr};
    std::mutex uploads_mutex;
    std::map<std::string, std::unique_ptr<UploadSession>> uploads;
    std::mutex response_mutex;
    std::map<std::string, std::string> response_cache;
    std::deque<std::string> response_order;

    Json::Value handle(const Json::Value& request)
    {
        const std::string operation = request.get("op", "").asString();
        if (operation == "upload_begin") return uploadBegin(request);
        if (operation == "upload_chunk") return uploadChunk(request);
        if (operation == "upload_finish") return uploadFinish(request);
        if (operation == "query_prior") return queryPrior(request);
        if (operation == "task_status") return taskStatus(request);
        if (operation == "artifact_info") return artifactInfo(request);
        if (operation == "artifact_chunk") return artifactChunk(request);
        if (operation == "current_window") return currentWindow(request);
        if (operation == "change_batch") return changeBatch(request);
        if (operation == "receipt_status") return receiptStatus(request);
        return failure("UNKNOWN_OPERATION", "unsupported MQTT operation");
    }

    Json::Value uploadBegin(const Json::Value& request)
    {
        UploadRecord record;
        std::string error;
        const auto size = request.get("file_size", Json::UInt64(0)).asUInt64();
        if (!application.beginUpload(request.get("file_name", "").asString(),
                                     size, record, error))
            return failure("UPLOAD_BEGIN_FAILED", error);
        auto session = std::make_unique<UploadSession>();
        session->record = record;
        session->expected_sha256 = request.get("sha256", "").asString();
        session->output.open(record.local_path, std::ios::binary | std::ios::trunc);
        if (!session->output) {
            application.failUpload(record.upload_id);
            return failure("UPLOAD_FILE_CREATE_FAILED", "cannot create upload file");
        }
        {
            std::lock_guard<std::mutex> lock(uploads_mutex);
            uploads[record.upload_id] = std::move(session);
        }
        Json::Value response(Json::objectValue);
        response["ok"] = true;
        response["upload_id"] = record.upload_id;
        response["chunk_size_bytes"] = Json::UInt64(
            application.config().mqtt.chunk_size_bytes);
        return response;
    }

    Json::Value uploadChunk(const Json::Value& request)
    {
        const std::string upload_id = request.get("upload_id", "").asString();
        const auto index = request.get("index", Json::UInt64(0)).asUInt64();
        std::vector<std::uint8_t> data;
        std::string error;
        if (!mqtt_transport::base64Decode(request.get("data", "").asString(), data, error))
            return failure("INVALID_CHUNK", error);
        std::lock_guard<std::mutex> lock(uploads_mutex);
        const auto found = uploads.find(upload_id);
        if (found == uploads.end()) return failure("UPLOAD_NOT_FOUND", "upload session not found");
        auto& session = *found->second;
        if (index != session.next_chunk)
            return failure("CHUNK_OUT_OF_ORDER", "upload chunks must be sequential");
        if (data.size() > application.config().mqtt.chunk_size_bytes ||
            session.bytes + data.size() > session.record.file_size_bytes)
            return failure("INVALID_CHUNK_SIZE", "chunk exceeds declared upload size");
        session.output.write(reinterpret_cast<const char*>(data.data()),
                             static_cast<std::streamsize>(data.size()));
        if (!session.output) return failure("UPLOAD_WRITE_FAILED", "failed while writing chunk");
        session.bytes += data.size();
        ++session.next_chunk;
        Json::Value response(Json::objectValue);
        response["ok"] = true;
        response["next_index"] = Json::UInt64(session.next_chunk);
        return response;
    }

    Json::Value uploadFinish(const Json::Value& request)
    {
        const std::string upload_id = request.get("upload_id", "").asString();
        std::unique_ptr<UploadSession> session;
        {
            std::lock_guard<std::mutex> lock(uploads_mutex);
            const auto found = uploads.find(upload_id);
            if (found == uploads.end()) return failure("UPLOAD_NOT_FOUND", "upload session not found");
            session = std::move(found->second);
            uploads.erase(found);
        }
        session->output.close();
        if (session->bytes != session->record.file_size_bytes) {
            application.failUpload(upload_id);
            return failure("UPLOAD_SIZE_MISMATCH", "received bytes do not match declared size");
        }
        std::string actual_sha256;
        std::string error;
        if (!mqtt_transport::sha256File(session->record.local_path, actual_sha256, error) ||
            actual_sha256 != session->expected_sha256) {
            application.failUpload(upload_id);
            return failure("UPLOAD_SHA256_MISMATCH", error.empty() ? "SHA-256 mismatch" : error);
        }
        if (!application.finishUpload(upload_id, error))
            return failure("UPLOAD_FINISH_FAILED", error);
        Json::Value response(Json::objectValue);
        response["ok"] = true;
        response["upload_id"] = upload_id;
        return response;
    }

    Json::Value queryPrior(const Json::Value& request)
    {
        DesktopQueryRequest query;
        query.map_id = request.get("map_id", "").asString();
        query.version_id = request.get("version_id", "").asString();
        query.query_type = QueryType::LocalPriorMap;
        query.time.mode = QueryTimeMode::CurrentActive;
        query.output.streaming = true;
        query.local_prior_pose.x = request.get("center_x", 0.0).asDouble();
        query.local_prior_pose.y = request.get("center_y", 0.0).asDouble();
        query.local_prior_pose.z = request.get("center_z", 0.0).asDouble();
        query.local_prior_pose.frame_id = "map";
        query.radius_meter = request.get("radius_meter", 0.0).asDouble();
        return apiResponse(application.submitHistoryQuery(query, unixNow()));
    }

    Json::Value taskStatus(const Json::Value& request)
    {
        const auto task = application.task(request.get("task_id", "").asString());
        if (!task) return failure("TASK_NOT_FOUND", "task not found");
        Json::Value response(Json::objectValue);
        response["ok"] = true;
        response["task_id"] = task->task_id;
        response["status"] = toString(task->status);
        response["error_code"] = task->error_code;
        response["error_message"] = task->error_message;
        response["message"] = task->message;
        return response;
    }

    Json::Value artifactInfo(const Json::Value& request)
    {
        const std::string type = request.get("artifact_type", "").asString();
        for (const auto& artifact : application.taskArtifacts(
                 request.get("task_id", "").asString())) {
            if (artifact.artifact_type != type) continue;
            std::filesystem::path path;
            if (!application.resolveArtifact(artifact.result_id, artifact.file_name, path))
                return failure("ARTIFACT_NOT_FOUND", "artifact file is unavailable");
            std::error_code ec;
            const auto size = std::filesystem::file_size(path, ec);
            std::string digest;
            std::string error;
            if (ec || !mqtt_transport::sha256File(path, digest, error))
                return failure("ARTIFACT_READ_FAILED", ec ? ec.message() : error);
            Json::Value response(Json::objectValue);
            response["ok"] = true;
            response["result_id"] = artifact.result_id;
            response["file_name"] = artifact.file_name;
            response["file_size"] = Json::UInt64(size);
            response["chunk_size_bytes"] = Json::UInt64(application.config().mqtt.chunk_size_bytes);
            response["sha256"] = digest;
            return response;
        }
        return failure("ARTIFACT_TYPE_NOT_FOUND", "task does not contain requested artifact type");
    }

    Json::Value artifactChunk(const Json::Value& request)
    {
        std::filesystem::path path;
        if (!application.resolveArtifact(request.get("result_id", "").asString(),
                                         request.get("file_name", "").asString(), path))
            return failure("ARTIFACT_NOT_FOUND", "artifact file is unavailable");
        const auto index = request.get("index", Json::UInt64(0)).asUInt64();
        const auto chunk_size = application.config().mqtt.chunk_size_bytes;
        std::ifstream input(path, std::ios::binary);
        input.seekg(static_cast<std::streamoff>(index * chunk_size));
        std::vector<std::uint8_t> data(static_cast<std::size_t>(chunk_size));
        input.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(data.size()));
        data.resize(static_cast<std::size_t>(input.gcount()));
        if (data.empty() && !input.eof())
            return failure("ARTIFACT_READ_FAILED", "failed while reading artifact chunk");
        Json::Value response(Json::objectValue);
        response["ok"] = true;
        response["index"] = Json::UInt64(index);
        response["data"] = mqtt_transport::base64Encode(data);
        return response;
    }

    Json::Value currentWindow(const Json::Value& request)
    {
        Json::Value response;
        std::string code;
        std::string error;
        if (!application.currentUpdateWindow(
                request.get("map_id", "").asString(),
                request.get("version_id", "").asString(), unixNow(),
                response, code, error)) return failure(code, error);
        response["ok"] = true;
        return response;
    }

    Json::Value changeBatch(const Json::Value& request)
    {
        ChangeBatchApiRequest batch;
        batch.map_id = request.get("map_id", "").asString();
        batch.version_id = request.get("version_id", "").asString();
        batch.window_id = request.get("window_id", "").asString();
        batch.vehicle_id = request.get("vehicle_id", "").asString();
        batch.batch_id = request.get("batch_id", "").asString();
        batch.base_update_count = request.get("base_update_count", Json::UInt64(0)).asUInt64();
        batch.observation_start_time = request.get("observation_start_time", 0.0).asDouble();
        batch.observation_end_time = request.get("observation_end_time", 0.0).asDouble();
        batch.input_format = "auto";
        for (const auto& item : request["added_upload_ids"])
            batch.added_upload_ids.push_back(item.asString());
        for (const auto& item : request["removed_upload_ids"])
            batch.removed_upload_ids.push_back(item.asString());
        Json::Value response;
        std::string code;
        std::string error;
        if (!application.submitChangeBatch(batch, unixNow(), response, code, error))
            return failure(code, error);
        response["ok"] = true;
        return response;
    }

    Json::Value receiptStatus(const Json::Value& request)
    {
        Json::Value response;
        if (!application.readChangeBatch(request.get("receipt_id", "").asString(), response))
            return failure("RECEIPT_NOT_FOUND", "change-batch receipt not found");
        response["ok"] = true;
        return response;
    }

    static void onMessage(mosquitto* client, void* context,
                          const mosquitto_message* message)
    {
        auto& self = *static_cast<Impl*>(context);
        const std::string topic(message->topic ? message->topic : "");
        const auto request_pos = topic.find("/requests/");
        const auto last_slash = topic.rfind('/');
        if (request_pos == std::string::npos || last_slash == std::string::npos) return;
        const std::size_t client_begin = request_pos + 10;
        if (client_begin >= last_slash) return;
        const std::string caller = topic.substr(client_begin, last_slash - client_begin);
        const std::string request_id = topic.substr(last_slash + 1);
        const std::string response_topic = self.application.config().mqtt.topic_prefix +
            "/responses/" + caller + "/" + request_id;
        {
            std::lock_guard<std::mutex> lock(self.response_mutex);
            const auto cached = self.response_cache.find(topic);
            if (cached != self.response_cache.end()) {
                mosquitto_publish(client, nullptr, response_topic.c_str(),
                                  static_cast<int>(cached->second.size()),
                                  cached->second.data(), 1, false);
                return;
            }
        }
        Json::Value request;
        Json::Value response = parseJson(message->payload, message->payloadlen, request)
            ? self.handle(request)
            : failure("INVALID_JSON", "MQTT request is not valid JSON");
        const std::string body = jsonText(response);
        {
            std::lock_guard<std::mutex> lock(self.response_mutex);
            self.response_cache[topic] = body;
            self.response_order.push_back(topic);
            if (self.response_order.size() > 4096) {
                self.response_cache.erase(self.response_order.front());
                self.response_order.pop_front();
            }
        }
        mosquitto_publish(client, nullptr, response_topic.c_str(),
                          static_cast<int>(body.size()), body.data(), 1, false);
    }
};

MqttGateway::MqttGateway(BackendApplication& application)
    : impl_(new Impl(application))
{
    mosquitto_lib_init();
}

MqttGateway::~MqttGateway() { stop(); }

bool MqttGateway::start(std::string& error)
{
    const auto& config = impl_->application.config().mqtt;
    impl_->client = mosquitto_new(config.client_id.c_str(), true, impl_.get());
    if (!impl_->client) {
        error = "mosquitto_new failed";
        return false;
    }
    mosquitto_message_callback_set(impl_->client, &Impl::onMessage);
    int rc = mosquitto_connect(impl_->client, config.host.c_str(), config.port,
                               config.keepalive_seconds);
    if (rc != MOSQ_ERR_SUCCESS) {
        error = mosquitto_strerror(rc);
        stop();
        return false;
    }
    const std::string topic = config.topic_prefix + "/requests/+/+";
    rc = mosquitto_subscribe(impl_->client, nullptr, topic.c_str(), 1);
    if (rc == MOSQ_ERR_SUCCESS) rc = mosquitto_loop_start(impl_->client);
    if (rc != MOSQ_ERR_SUCCESS) {
        error = mosquitto_strerror(rc);
        stop();
        return false;
    }
    error.clear();
    return true;
}

void MqttGateway::stop()
{
    if (!impl_->client) return;
    mosquitto_disconnect(impl_->client);
    mosquitto_loop_stop(impl_->client, true);
    mosquitto_destroy(impl_->client);
    impl_->client = nullptr;
}

} // namespace backend_comm_exec
