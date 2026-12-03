#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace backend_comm_exec {

enum class ClientType {
    Vehicle,
    Desktop,
    System
};

enum class TaskType {
    InitialMapBuild,
    VehicleMapUpdate,
    DesktopQuery
};

enum class TaskStatus {
    Pending,
    Running,
    Success,
    Failed,
    Cancelled
};

enum class QueryType {
    Global,
    LocalXY,
    TileList,
    LocalPriorMap
};

enum class QueryTimeMode {
    CurrentActive,
    ExactTimestamp
};

enum class UpdateTimeMode {
    Now,
    Manual
};

struct ApiResponse {
    bool ok = false;
    std::string error_code;
    std::string message;
    std::string task_id;
    std::string result_id;
};

struct AdapterResult {
    bool ok = false;
    std::string error_code;
    std::string message;
    std::vector<std::string> artifact_ids;
    std::vector<std::string> artifact_paths;
};

struct UploadRecord {
    std::string upload_id;
    std::string original_file_name;
    std::string local_path;
    std::uint64_t file_size_bytes = 0;
    std::string status;
};

const char* toString(ClientType value);
const char* toString(TaskType value);
const char* toString(TaskStatus value);
const char* toString(QueryType value);
const char* toString(QueryTimeMode value);

} // namespace backend_comm_exec
