#include "backend_comm_exec/task/TaskStore.h"

namespace backend_comm_exec {

void TaskStore::save(const TaskRecord& task)
{
    std::lock_guard<std::mutex> lock(mutex_);
    tasks_[task.task_id] = task;
}

std::optional<TaskRecord> TaskStore::get(const std::string& task_id) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(task_id);
    if (it == tasks_.end()) {
        return std::nullopt;
    }
    return it->second;
}

bool TaskStore::updateStatus(const std::string& task_id,
                             TaskStatus status,
                             const std::string& message)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = tasks_.find(task_id);
    if (it == tasks_.end()) {
        return false;
    }
    it->second.status = status;
    it->second.message = message;
    return true;
}

bool TaskStore::update(const TaskRecord& task)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = tasks_.find(task.task_id);
    if (it == tasks_.end()) {
        return false;
    }
    it->second = task;
    return true;
}

} // namespace backend_comm_exec
