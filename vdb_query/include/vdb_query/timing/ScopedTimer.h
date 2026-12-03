#pragma once

#include <chrono>

namespace vdb_query {

class ScopedTimer {
public:
    explicit ScopedTimer(double& target_seconds)
        : target_(target_seconds), start_(Clock::now()) {}
    ~ScopedTimer() {
        target_ += std::chrono::duration<double>(Clock::now() - start_).count();
    }

private:
    using Clock = std::chrono::steady_clock;
    double& target_;
    Clock::time_point start_;
};

} // namespace vdb_query
