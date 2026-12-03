#pragma once

#include <functional>
#include <filesystem>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>

namespace backend_comm_exec {

class MapVersionLock {
public:
    MapVersionLock() = default;
    explicit MapVersionLock(std::function<void()> release);
    MapVersionLock(const MapVersionLock&) = delete;
    MapVersionLock& operator=(const MapVersionLock&) = delete;
    MapVersionLock(MapVersionLock&& other) noexcept;
    MapVersionLock& operator=(MapVersionLock&& other) noexcept;
    ~MapVersionLock();

    bool ownsLock() const;
    void release();

private:
    std::function<void()> release_;
};

class MapVersionLockManager {
public:
    explicit MapVersionLockManager(std::filesystem::path lock_root = {});
    MapVersionLock acquireRead(const std::string& map_id, const std::string& version_id);
    MapVersionLock acquireWrite(const std::string& map_id, const std::string& version_id);

private:
    struct LockEntry {
        std::shared_mutex mutex;
    };

    std::shared_ptr<LockEntry> entryFor(const std::string& map_id,
                                        const std::string& version_id);

    std::mutex mutex_;
    std::unordered_map<std::string, std::shared_ptr<LockEntry>> locks_;
    std::filesystem::path lock_root_;
};

} // namespace backend_comm_exec
