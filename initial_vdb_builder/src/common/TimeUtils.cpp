// 时间工具实现：
// 提供 Unix 浮点时间戳和本地可读时间字符串。
// VDB 点属性 time_begin 使用 Unix 时间戳，日志或人工查看场景可使用格式化时间。

#include "initial_vdb_builder/common/TimeUtils.h"

#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace initial_vdb_builder::TimeUtils {

double getCurrentUnixTimeAsDouble() {
    using clock = std::chrono::system_clock;
    const auto now = clock::now();
    const auto seconds = std::chrono::duration<double>(now.time_since_epoch());
    return seconds.count();
}

std::string getCurrentTimeString() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S");
    return oss.str();
}

} // namespace initial_vdb_builder::TimeUtils
