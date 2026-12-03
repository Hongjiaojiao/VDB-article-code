// tiled 模式 VDB 更新器：
// 按规划后的 TileUpdateTask 顺序逐个处理已有 tile，每次只在内存中展开一个 VDB。
// 各 tile 的统计汇总到整次更新结果，未出现在任务列表中的 tile 保持原样。

#include "map_update/vdb_update/TiledVDBUpdater.h"

#include "VDBUpdatePipeline.h"

#include <filesystem>
#include <vector>

namespace map_update {
namespace {

bool restoreBackup(const std::string& target_path) {
    const std::filesystem::path target(target_path);
    const std::filesystem::path backup = target.string() + ".bak";
    if (!std::filesystem::exists(backup)) return false;

    std::error_code ec;
    std::filesystem::remove(target, ec);
    ec.clear();
    std::filesystem::rename(backup, target, ec);
    return !ec;
}

} // namespace

UpdateStatistics TiledVDBUpdater::update(
    const std::vector<TileUpdateTask>& tasks,
    const MapMetadata& metadata,
    double update_time,
    bool backup_before_overwrite) const {
    UpdateStatistics total;
    std::vector<std::string> rewritten_paths;
    const bool effective_backup = backup_before_overwrite || tasks.size() > 1;
    for (const auto& task : tasks) {
        const auto one = updateOneVDBFile(
            task.vdb_path, task.removed_voxels, task.added_voxels,
            metadata, update_time, effective_backup);
        total.merge(one);
        if (one.failed_tiles > 0) {
            // 多 tile 更新没有数据库事务；一旦某个 tile 失败，立即回滚此前已写回的 tile，
            // 防止 metadata/manifest 未推进但部分 VDB 内容已变化。
            for (auto it = rewritten_paths.rbegin();
                 it != rewritten_paths.rend(); ++it) {
                if (!restoreBackup(*it)) ++total.failed_tiles;
            }
            total.rewritten_vdb_files = 0;
            total.rewritten_vdb_paths.clear();
            break;
        }
        for (const auto& path : one.rewritten_vdb_paths) {
            rewritten_paths.push_back(path);
        }
    }
    return total;
}

} // namespace map_update
