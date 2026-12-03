#include "backend_comm_exec/process/ProcessRunner.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace backend_comm_exec {

ProcessResult ProcessRunner::run(const std::vector<std::string>& arguments,
                                 const std::filesystem::path& log_path) const
{
    if (arguments.empty()) {
        return {false, -1, "process arguments are empty"};
    }
    std::error_code ec;
    std::filesystem::create_directories(log_path.parent_path(), ec);
    if (ec) {
        return {false, -1, "failed to create log directory: " + ec.message()};
    }

    const pid_t pid = fork();
    if (pid < 0) {
        return {false, -1, std::string("fork failed: ") + std::strerror(errno)};
    }
    if (pid == 0) {
        const int fd = open(log_path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0640);
        if (fd >= 0) {
            dup2(fd, STDOUT_FILENO);
            dup2(fd, STDERR_FILENO);
            close(fd);
        }
        std::vector<char*> argv;
        argv.reserve(arguments.size() + 1);
        for (const auto& value : arguments) {
            argv.push_back(const_cast<char*>(value.c_str()));
        }
        argv.push_back(nullptr);
        execv(arguments.front().c_str(), argv.data());
        dprintf(STDERR_FILENO, "execv failed: %s\n", std::strerror(errno));
        _exit(127);
    }

    int status = 0;
    while (waitpid(pid, &status, 0) < 0) {
        if (errno == EINTR) continue;
        return {true, -1, std::string("waitpid failed: ") + std::strerror(errno)};
    }
    if (WIFEXITED(status)) {
        return {true, WEXITSTATUS(status), ""};
    }
    if (WIFSIGNALED(status)) {
        return {true, 128 + WTERMSIG(status), "process terminated by signal"};
    }
    return {true, -1, "process ended in an unknown state"};
}

} // namespace backend_comm_exec
