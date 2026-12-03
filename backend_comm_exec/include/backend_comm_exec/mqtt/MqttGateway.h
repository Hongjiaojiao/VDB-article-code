#pragma once

#include <memory>
#include <string>

namespace backend_comm_exec {

class BackendApplication;

class MqttGateway {
public:
    explicit MqttGateway(BackendApplication& application);
    ~MqttGateway();
    MqttGateway(const MqttGateway&) = delete;
    MqttGateway& operator=(const MqttGateway&) = delete;

    bool start(std::string& error);
    void stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace backend_comm_exec
