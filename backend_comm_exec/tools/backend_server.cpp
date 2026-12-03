#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

#include "backend_comm_exec/config/BackendCommExecConfigLoader.h"
#include "backend_comm_exec/mqtt/MqttGateway.h"
#include "backend_comm_exec/service/BackendApplication.h"

namespace {
std::atomic<bool> stopping{false};
void stopSignal(int) { stopping.store(true); }
}

int main(int argc, char** argv)
{
    std::string config_path = "backend_comm_exec/config/backend_comm_exec_config.yaml";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (arg == "-h" || arg == "--help") {
            std::cout << "usage: backend_server [--config path.yaml]\n";
            return 0;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << "\n";
            return 2;
        }
    }

    backend_comm_exec::BackendCommExecConfig config;
    std::string error;
    if (!backend_comm_exec::BackendCommExecConfigLoader::load(
            config_path, config, error)) {
        std::cerr << "[ERROR] " << error << "\n";
        return 1;
    }
    backend_comm_exec::BackendApplication application(config);
    if (!application.start(error)) {
        std::cerr << "[ERROR] " << error << "\n";
        return 1;
    }
    backend_comm_exec::MqttGateway gateway(application);
    if (!gateway.start(error)) {
        std::cerr << "[ERROR] failed to start MQTT gateway: " << error << "\n";
        return 1;
    }
    std::signal(SIGINT, stopSignal);
    std::signal(SIGTERM, stopSignal);
    std::cout << "backend_comm_exec MQTT gateway connected to "
              << config.mqtt.host << ":" << config.mqtt.port << "\n"
              << "VDB database root: " << config.database.vdb_root_dir << "\n"
              << "Task root: " << config.database.task_root_dir << std::endl;
    while (!stopping.load())
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    gateway.stop();
    application.stop();
    return 0;
}
