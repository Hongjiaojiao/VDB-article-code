// VDB 安全覆盖实现：
// 先写 target.tmp 并重新打开验证，再可选地将原文件移动为 target.bak，
// 最后通过 rename 用 tmp 替换目标；替换失败时尽力恢复备份。
// 这样可避免直接写坏正在使用的版本 VDB。

#include "map_update/storage/SafeVDBOverwrite.h"

#include "initial_vdb_builder/vdb/VDBWriter.h"

#include <openvdb/io/File.h>

#include <filesystem>

namespace map_update {

bool SafeVDBOverwrite::writeAndReplace(
    const std::string& target_path,
    const std::vector<openvdb::GridBase::Ptr>& grids,
    bool backup_before_overwrite) {
    last_error_.clear();
    const std::filesystem::path target(target_path);
    const std::filesystem::path tmp = target.string() + ".tmp";
    const std::filesystem::path backup = target.string() + ".bak";
    std::error_code ec;
    std::filesystem::remove(tmp, ec);

    // 第一步只写临时文件，原 VDB 在验证通过前保持不动。
    if (!initial_vdb_builder::VDBWriter().write(tmp.string(), grids)) {
        last_error_ = "failed to write temporary VDB: " + tmp.string();
        return false;
    }
    try {
        openvdb::io::File check(tmp.string());
        check.open();
        if (check.getGrids()->empty()) {
            check.close();
            last_error_ = "temporary VDB contains no grids";
            std::filesystem::remove(tmp, ec);
            return false;
        }
        check.close();
    } catch (const std::exception& e) {
        last_error_ = std::string("temporary VDB verification failed: ") + e.what();
        std::filesystem::remove(tmp, ec);
        return false;
    }

    // 备份使用 rename，保留本轮更新前的完整 VDB。
    bool backup_created = false;
    if (backup_before_overwrite && std::filesystem::exists(target)) {
        std::filesystem::remove(backup, ec);
        ec.clear();
        std::filesystem::rename(target, backup, ec);
        if (ec) {
            last_error_ = "failed to backup original VDB: " + ec.message();
            std::filesystem::remove(tmp, ec);
            return false;
        }
        backup_created = true;
    }

    if (!backup_created && std::filesystem::exists(target)) {
        std::filesystem::remove(target, ec);
        if (ec) {
            last_error_ = "failed to remove original VDB: " + ec.message();
            std::filesystem::remove(tmp, ec);
            return false;
        }
    }
    ec.clear();
    // tmp 与 target 位于同一目录，rename 可提供文件级原子切换。
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        last_error_ = "failed to replace original VDB: " + ec.message();
        // 新文件切换失败时，把备份恢复为原目标路径。
        if (backup_created) {
            std::error_code restore_ec;
            std::filesystem::rename(backup, target, restore_ec);
            if (restore_ec) last_error_ += "; restore failed: " + restore_ec.message();
        }
        std::filesystem::remove(tmp, ec);
        return false;
    }
    return true;
}

} // namespace map_update
