// VDB 文件写入器：
// 确保目标父目录存在，并通过 OpenVDB 文件 API 将一个或多个 Grid 写入指定文件。
// 对外只返回成功或失败，由上层构建服务负责日志和整体流程控制。

#include "initial_vdb_builder/vdb/VDBWriter.h"

#include "initial_vdb_builder/common/FileUtils.h"

#include <filesystem>
#include <openvdb/io/File.h>

namespace initial_vdb_builder {

bool VDBWriter::write(const std::string& path, const std::vector<openvdb::GridBase::Ptr>& grids) {
    FileUtils::createDirectories(std::filesystem::path(path).parent_path().string());
    try {
        openvdb::io::File file(path);
        openvdb::GridPtrVec vec(grids.begin(), grids.end());
        file.write(vec);
        file.close();
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

} // namespace initial_vdb_builder
