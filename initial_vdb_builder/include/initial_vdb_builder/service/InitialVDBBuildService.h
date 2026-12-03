#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/storage/BuildArtifacts.h"

namespace initial_vdb_builder {

class InitialVDBBuildService {
public:
    explicit InitialVDBBuildService(const InitVDBConfig& config);
    bool run();
    const BuildArtifacts& artifacts() const;

private:
    bool runSingleMode();
    bool runTiledMode();
    bool writeSidecarFiles();
    bool writeBuildReportFile();
    void cleanupStaleVersionOutputs();

    InitVDBConfig config_;
    BuildArtifacts artifacts_;
};

} // namespace initial_vdb_builder
