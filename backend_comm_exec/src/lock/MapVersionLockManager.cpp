#include "backend_comm_exec/lock/MapVersionLockManager.h"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <utility>

namespace backend_comm_exec {

MapVersionLockManager::MapVersionLockManager(std::filesystem::path lock_root)
    : lock_root_(std::move(lock_root))
{
}

MapVersionLock::MapVersionLock(std::function<void()> release)
    : release_(std::move(release))
{
}

MapVersionLock::MapVersionLock(MapVersionLock&& other) noexcept
    : release_(std::move(other.release_))
{
    other.release_ = nullptr;
}

MapVersionLock& MapVersionLock::operator=(MapVersionLock&& other) noexcept
{
    if (this != &other) {
        release();
        release_ = std::move(other.release_);
        other.release_ = nullptr;
    }
    return *this;
}

MapVersionLock::~MapVersionLock()
{
    release();
}

bool MapVersionLock::ownsLock() const
{
    return static_cast<bool>(release_);
}

void MapVersionLock::release()
{
    if (release_) {
        release_();
        release_ = nullptr;
    }
}

MapVersionLock MapVersionLockManager::acquireRead(const std::string& map_id,
                                                  const std::string& version_id)
{
    auto entry = entryFor(map_id, version_id);
    entry->mutex.lock_shared();
    int fd = -1;
    if (!lock_root_.empty()) {
        std::error_code ec;
        const auto directory = lock_root_ / map_id;
        std::filesystem::create_directories(directory, ec);
        if (ec) {
            entry->mutex.unlock_shared();
            return {};
        }
        const auto path = directory / (version_id + ".lock");
        fd = ::open(path.c_str(), O_CREAT | O_RDWR, 0644);
        if (fd < 0 || ::flock(fd, LOCK_SH) != 0) {
            if (fd >= 0) ::close(fd);
            entry->mutex.unlock_shared();
            return {};
        }
    }
    return MapVersionLock([entry, fd]() {
        if (fd >= 0) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
        }
        entry->mutex.unlock_shared();
    });
}

MapVersionLock MapVersionLockManager::acquireWrite(const std::string& map_id,
                                                   const std::string& version_id)
{
    auto entry = entryFor(map_id, version_id);
    entry->mutex.lock();
    int fd = -1;
    if (!lock_root_.empty()) {
        std::error_code ec;
        const auto directory = lock_root_ / map_id;
        std::filesystem::create_directories(directory, ec);
        if (ec) {
            entry->mutex.unlock();
            return {};
        }
        const auto path = directory / (version_id + ".lock");
        fd = ::open(path.c_str(), O_CREAT | O_RDWR, 0644);
        if (fd < 0 || ::flock(fd, LOCK_EX) != 0) {
            if (fd >= 0) ::close(fd);
            entry->mutex.unlock();
            return {};
        }
    }
    return MapVersionLock([entry, fd]() {
        if (fd >= 0) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
        }
        entry->mutex.unlock();
    });
}

std::shared_ptr<MapVersionLockManager::LockEntry>
MapVersionLockManager::entryFor(const std::string& map_id, const std::string& version_id)
{
    const std::string key = map_id + "/" + version_id;
    std::lock_guard<std::mutex> lock(mutex_);
    auto& entry = locks_[key];
    if (!entry) {
        entry = std::make_shared<LockEntry>();
    }
    return entry;
}

} // namespace backend_comm_exec
