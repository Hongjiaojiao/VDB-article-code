#pragma once

#include <chrono>
#include <memory>
#include <string>

#include <json/json.h>

namespace mqtt_transport {

struct MqttConnectionConfig {
    std::string host{"127.0.0.1"};
    int port{1883};
    std::string client_id{"openpit-client"};
    std::string topic_prefix{"openpit/v1"};
    int keepalive_seconds{30};
    int request_timeout_seconds{60};
};

class MqttRpcClient {
public:
    explicit MqttRpcClient(MqttConnectionConfig config);
    ~MqttRpcClient();
    MqttRpcClient(const MqttRpcClient&) = delete;
    MqttRpcClient& operator=(const MqttRpcClient&) = delete;

    bool start(std::string& error);
    void stop();
    bool request(const Json::Value& payload, Json::Value& response, std::string& error);
    const MqttConnectionConfig& config() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace mqtt_transport
