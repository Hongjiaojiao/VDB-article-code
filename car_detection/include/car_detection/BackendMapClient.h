#pragma once

#include <filesystem>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace car_detection {

struct BackendMapClientConfig {
    std::string mqtt_host{"127.0.0.1"};
    int mqtt_port{1883};
    std::string mqtt_client_id{"openpit-car"};
    std::string mqtt_topic_prefix{"openpit/v1"};
    int request_timeout_seconds{60};
    int poll_interval_milliseconds{200};
    int task_timeout_seconds{7200};
};

struct BackendTaskState {
    std::string task_id;
    std::string status;
    std::string error_code;
    std::string error_message;
};

struct BackendUpdateWindow {
    std::string window_id;
    std::string status;
    double start_time = 0.0;
    double end_time = 0.0;
    int duration_minutes = 10;
    std::uint64_t base_update_count = 0;
};

struct BackendChangeBatchState {
    std::string receipt_id;
    std::string window_id;
    std::string task_id;
    std::string status;
    std::string error_message;
};

class BackendMapClient {
public:
    explicit BackendMapClient(BackendMapClientConfig config = {});

    bool requestLocalPrior(const std::string& map_id,
                           const std::string& version_id,
                           double center_x,
                           double center_y,
                           double center_z,
                           double radius_meter,
                           std::string& task_id,
                           std::string& error) const;

    bool waitForTask(const std::string& task_id,
                     BackendTaskState& state,
                     std::string& error,
                     int timeout_seconds = -1) const;

    bool downloadTaskArtifact(const std::string& task_id,
                              const std::string& artifact_type,
                              const std::filesystem::path& destination,
                              std::string& error) const;

    bool uploadPointCloud(const std::filesystem::path& path,
                          std::string& upload_id,
                          std::string& error) const;

    bool requestCurrentUpdateWindow(const std::string& map_id,
                                    const std::string& version_id,
                                    BackendUpdateWindow& window,
                                    std::string& error) const;

    bool submitChangeBatch(const std::string& map_id,
                           const std::string& version_id,
                           const BackendUpdateWindow& window,
                           const std::string& vehicle_id,
                           const std::string& batch_id,
                           double observation_start_time,
                           double observation_end_time,
                           const std::vector<std::string>& added_upload_ids,
                           const std::vector<std::string>& removed_upload_ids,
                           std::string& receipt_id,
                           std::string& error) const;

    bool waitForChangeBatch(const std::string& receipt_id,
                            BackendChangeBatchState& state,
                            std::string& error,
                            int timeout_seconds = -1) const;

private:
    struct Impl;
    BackendMapClientConfig config_;
    std::shared_ptr<Impl> impl_;
};

} // namespace car_detection
