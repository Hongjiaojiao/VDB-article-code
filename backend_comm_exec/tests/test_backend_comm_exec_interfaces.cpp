#include <cassert>
#include <filesystem>

#include "backend_comm_exec/artifact/ArtifactManager.h"
#include "backend_comm_exec/artifact/DownloadFileManager.h"
#include "backend_comm_exec/artifact/ResultPathBuilder.h"
#include "backend_comm_exec/artifact/UploadFileManager.h"
#include "backend_comm_exec/config/BackendCommExecConfig.h"
#include "backend_comm_exec/lock/MapVersionLockManager.h"
#include "backend_comm_exec/normalize/MapUpdateRequestNormalizer.h"
#include "backend_comm_exec/normalize/QueryRequestNormalizer.h"
#include "backend_comm_exec/task/TaskStore.h"

using namespace backend_comm_exec;

int main()
{
    BackendCommExecConfig config;
    config.database.task_root_dir = "/tmp/backend_comm_exec_test";

    TaskStore store;
    TaskRecord stored_task;
    stored_task.task_id = "task_test_store";
    stored_task.task_type = TaskType::DesktopQuery;
    store.save(stored_task);
    assert(store.get(stored_task.task_id).has_value());

    DesktopQueryRequest desktop_request;
    desktop_request.map_id = "global_scan_map";
    desktop_request.version_id = "v000001_initial";
    desktop_request.query_type = QueryType::TileList;
    desktop_request.tile_list = {{-41, 38}, {-40, 38}};
    NormalizedQueryRequest normalized_query;
    ApiResponse desktop_response = QueryRequestNormalizer().normalizeDesktopQuery(
        config, desktop_request, normalized_query);
    assert(desktop_response.ok);
    assert(normalized_query.tile_keys == desktop_request.tile_list);

    MapUpdateRequestNormalizer update_normalizer;
    MapUpdateUploadRequest update_request;
    update_request.map_id = "global_scan_map";
    update_request.version_id = "v000001_initial";
    update_request.added_points_paths = {"/tmp/added_points.pcd"};
    NormalizedMapUpdateRequest normalized_update;
    assert(update_normalizer.normalize(update_request, normalized_update).ok);

    ResultPathBuilder path_builder;
    TaskPaths paths = path_builder.buildTaskPaths(config, "task_20260630_000001");
    assert(paths.output.filename() == "output");
    assert(paths.root.parent_path().filename() == "20260630");

    ArtifactManager artifact_manager;
    ResultArtifact artifact =
        artifact_manager.registerArtifact("task_test",
                                          "point_cloud",
                                          "/tmp/nonexistent.ply",
                                          "binary_ply",
                                          "query output");
    DownloadFileManager download_manager;
    std::filesystem::path resolved;
    assert(download_manager.resolveRegisteredFile(artifact_manager,
                                                  artifact.result_id,
                                                  artifact.file_name,
                                                  resolved));
    assert(!download_manager.resolveRegisteredFile(artifact_manager,
                                                   artifact.result_id,
                                                   "../bad",
                                                   resolved));

    UploadFileManager upload_manager;
    assert(upload_manager.isAllowedExtension(config, "cloud.PCD"));
    assert(!upload_manager.isAllowedExtension(config, "cloud.txt"));

    MapVersionLockManager lock_manager(
        std::filesystem::path(config.database.task_root_dir) / ".locks");
    auto read_lock = lock_manager.acquireRead("map", "version");
    assert(read_lock.ownsLock());
    read_lock.release();
    auto write_lock = lock_manager.acquireWrite("map", "version");
    assert(write_lock.ownsLock());

    return 0;
}
