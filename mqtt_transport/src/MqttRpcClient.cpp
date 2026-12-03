#include "mqtt_transport/MqttRpcClient.h"

#include <mosquitto.h>

#include <atomic>
#include <condition_variable>
#include <map>
#include <mutex>

namespace mqtt_transport {
namespace {

std::once_flag library_once;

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
    return reader->parse(begin, begin + size, &value, &error);
}

} // namespace

struct MqttRpcClient::Impl {
    struct Pending {
        bool complete{false};
        Json::Value response;
    };

    explicit Impl(MqttConnectionConfig value) : config(std::move(value)) {}
    MqttConnectionConfig config;
    mosquitto* client{nullptr};
    std::atomic<std::uint64_t> next_id{1};
    std::mutex mutex;
    std::condition_variable condition;
    std::map<std::string, Pending> pending;
    bool connected{false};
    bool subscribed{false};

    static void onConnect(mosquitto* client, void* context, int result)
    {
        auto& self = *static_cast<Impl*>(context);
        {
            std::lock_guard<std::mutex> lock(self.mutex);
            self.connected = result == 0;
        }
        if (result == 0) {
            const std::string topic = self.config.topic_prefix + "/responses/" +
                                      self.config.client_id + "/+";
            mosquitto_subscribe(client, nullptr, topic.c_str(), 1);
        }
        self.condition.notify_all();
    }

    static void onSubscribe(mosquitto*, void* context, int, int, const int*)
    {
        auto& self = *static_cast<Impl*>(context);
        {
            std::lock_guard<std::mutex> lock(self.mutex);
            self.subscribed = true;
        }
        self.condition.notify_all();
    }

    static void onDisconnect(mosquitto*, void* context, int)
    {
        auto& self = *static_cast<Impl*>(context);
        std::lock_guard<std::mutex> lock(self.mutex);
        self.connected = false;
        self.subscribed = false;
        self.condition.notify_all();
    }

    static void onMessage(mosquitto*, void* context, const mosquitto_message* message)
    {
        auto& self = *static_cast<Impl*>(context);
        const std::string topic(message->topic ? message->topic : "");
        const auto slash = topic.rfind('/');
        if (slash == std::string::npos) return;
        const std::string request_id = topic.substr(slash + 1);
        Json::Value response;
        if (!parseJson(message->payload, message->payloadlen, response)) return;
        {
            std::lock_guard<std::mutex> lock(self.mutex);
            const auto found = self.pending.find(request_id);
            if (found == self.pending.end()) return;
            found->second.response = std::move(response);
            found->second.complete = true;
        }
        self.condition.notify_all();
    }
};

MqttRpcClient::MqttRpcClient(MqttConnectionConfig config)
    : impl_(new Impl(std::move(config)))
{
    std::call_once(library_once, []() { mosquitto_lib_init(); });
}

MqttRpcClient::~MqttRpcClient() { stop(); }

bool MqttRpcClient::start(std::string& error)
{
    if (impl_->client) return true;
    impl_->client = mosquitto_new(impl_->config.client_id.c_str(), true, impl_.get());
    if (!impl_->client) {
        error = "mosquitto_new failed";
        return false;
    }
    mosquitto_connect_callback_set(impl_->client, &Impl::onConnect);
    mosquitto_disconnect_callback_set(impl_->client, &Impl::onDisconnect);
    mosquitto_message_callback_set(impl_->client, &Impl::onMessage);
    mosquitto_subscribe_callback_set(impl_->client, &Impl::onSubscribe);
    int rc = mosquitto_connect(impl_->client, impl_->config.host.c_str(),
                               impl_->config.port, impl_->config.keepalive_seconds);
    if (rc != MOSQ_ERR_SUCCESS) {
        error = mosquitto_strerror(rc);
        stop();
        return false;
    }
    rc = mosquitto_loop_start(impl_->client);
    if (rc != MOSQ_ERR_SUCCESS) {
        error = mosquitto_strerror(rc);
        stop();
        return false;
    }
    std::unique_lock<std::mutex> lock(impl_->mutex);
    if (!impl_->condition.wait_for(lock, std::chrono::seconds(5),
                                   [this]() { return impl_->subscribed; })) {
        error = "MQTT connection/subscription timed out";
        lock.unlock();
        stop();
        return false;
    }
    error.clear();
    return true;
}

void MqttRpcClient::stop()
{
    if (!impl_->client) return;
    mosquitto_disconnect(impl_->client);
    mosquitto_loop_stop(impl_->client, true);
    mosquitto_destroy(impl_->client);
    impl_->client = nullptr;
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->connected = false;
    impl_->subscribed = false;
    impl_->pending.clear();
}

bool MqttRpcClient::request(const Json::Value& payload,
                            Json::Value& response,
                            std::string& error)
{
    if (!impl_->client) {
        error = "MQTT client is not started";
        return false;
    }
    const std::string request_id = std::to_string(impl_->next_id.fetch_add(1));
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->pending.emplace(request_id, Impl::Pending{});
    }
    const std::string topic = impl_->config.topic_prefix + "/requests/" +
                              impl_->config.client_id + "/" + request_id;
    const std::string body = jsonText(payload);
    const int rc = mosquitto_publish(impl_->client, nullptr, topic.c_str(),
        static_cast<int>(body.size()), body.data(), 1, false);
    if (rc != MOSQ_ERR_SUCCESS) {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->pending.erase(request_id);
        error = mosquitto_strerror(rc);
        return false;
    }
    std::unique_lock<std::mutex> lock(impl_->mutex);
    const bool received = impl_->condition.wait_for(
        lock, std::chrono::seconds(impl_->config.request_timeout_seconds), [&]() {
            const auto found = impl_->pending.find(request_id);
            return found != impl_->pending.end() && found->second.complete;
        });
    if (!received) {
        impl_->pending.erase(request_id);
        error = "MQTT request timed out";
        return false;
    }
    response = std::move(impl_->pending.at(request_id).response);
    impl_->pending.erase(request_id);
    if (!response.get("ok", false).asBool()) {
        error = response.get("error_code", "MQTT_REQUEST_FAILED").asString() + ": " +
                response.get("message", "backend MQTT request failed").asString();
        return false;
    }
    error.clear();
    return true;
}

const MqttConnectionConfig& MqttRpcClient::config() const { return impl_->config; }

} // namespace mqtt_transport
