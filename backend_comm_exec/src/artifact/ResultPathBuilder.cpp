#include "backend_comm_exec/artifact/ResultPathBuilder.h"

#include <algorithm>
#include <cctype>

namespace backend_comm_exec {

namespace {

std::string dateFromTaskId(const std::string& task_id)
{
    constexpr const char* prefix = "task_";
    constexpr std::size_t prefix_size = 5;
    constexpr std::size_t date_size = 8;
    if (task_id.size() >= prefix_size + date_size &&
        task_id.rfind(prefix, 0) == 0) {
        const std::string date = task_id.substr(prefix_size, date_size);
        if (std::all_of(date.begin(), date.end(),
                        [](unsigned char c) { return std::isdigit(c) != 0; })) {
            return date;
        }
    }
    return "undated";
}

} // namespace

TaskPaths ResultPathBuilder::buildTaskPaths(const BackendCommExecConfig& config,
                                            const std::string& task_id) const
{
    TaskPaths paths;
    paths.root = std::filesystem::path(config.database.task_root_dir) /
                 "tasks" /
                 dateFromTaskId(task_id) /
                 task_id;
    paths.input = paths.root / "input";
    paths.generated_config = paths.root / "generated_config";
    paths.output = paths.root / "output";
    paths.reports = paths.root / "reports";
    paths.logs = paths.root / "logs";
    paths.task_json = paths.root / "task.json";
    paths.result_json = paths.root / "result.json";
    return paths;
}

} // namespace backend_comm_exec
