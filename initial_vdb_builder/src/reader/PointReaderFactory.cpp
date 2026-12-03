// 点云读取器工厂：
// 根据配置指定的格式或输入文件扩展名创建 LAS、LAZ、PLY、PCD 对应读取器。
// 所有具体读取器最终复用 PdalPointReader，从而向构建服务暴露统一的 IPointReader 接口。

#include "initial_vdb_builder/reader/PointReaderFactory.h"

#include "initial_vdb_builder/common/FileUtils.h"
#include "initial_vdb_builder/reader/LasReader.h"
#include "initial_vdb_builder/reader/LazReader.h"
#include "initial_vdb_builder/reader/PcdReader.h"
#include "initial_vdb_builder/reader/PlyReader.h"

#include <algorithm>

namespace initial_vdb_builder {

std::unique_ptr<IPointReader> createPointReader(const InitVDBConfig& config) {
    // auto 模式按文件后缀判断；显式配置格式时优先采用配置值。
    std::string format = config.input_format == "auto" ? FileUtils::extensionLower(config.input_path) : config.input_format;
    std::transform(format.begin(), format.end(), format.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (format == "las") return std::make_unique<LasReader>();
    if (format == "laz") return std::make_unique<LazReader>();
    if (format == "ply") return std::make_unique<PlyReader>();
    if (format == "pcd") return std::make_unique<PcdReader>();
    return nullptr;
}

} // namespace initial_vdb_builder
