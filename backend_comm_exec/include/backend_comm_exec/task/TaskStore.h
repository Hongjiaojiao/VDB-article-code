#pragma once

#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

#include "backend_comm_exec/model/TaskRecord.h"

namespace backend_comm_exec {

class TaskStore {
public:
    void save(const TaskRecord& task);
    std::optional<TaskRecord> get(const std::string& task_id) const;
    bool updateStatus(const std::string& task_id,
                      TaskStatus status,
                      const std::string& message = "");
    bool update(const TaskRecord& task);

private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, TaskRecord> tasks_;
};

} // namespace backend_comm_exec
