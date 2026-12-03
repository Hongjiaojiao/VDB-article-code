#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/spatial/TileKey2D.h"

#include <string>

namespace initial_vdb_builder {

class OutputPathManager {
public:
    explicit OutputPathManager(const InitVDBConfig& config);
    std::string versionDir() const;
    std::string tilesDir() const;
    std::string singleVdbPath() const;
    std::string tileVdbPath(const TileKey2D& key) const;
    static std::string tileRelativePath(const TileKey2D& key);

private:
    InitVDBConfig config_;
};

} // namespace initial_vdb_builder

