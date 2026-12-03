#include "initial_vdb_builder/common/Logger.h"
#include "initial_vdb_builder/config/ConfigLoader.h"
#include "initial_vdb_builder/service/InitialVDBBuildService.h"
#include "initial_vdb_builder/storage/OutputPathManager.h"

#include <iostream>
#include <string>

using namespace initial_vdb_builder;

int main(int argc, char** argv) {
    std::string config_path = "config/init_vdb_config.yaml";
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
        else {
            std::cerr << "usage: build_initial_vdb [--config config/init_vdb_config.yaml]\n";
            return 2;
        }
    }

    InitVDBConfig config;
    const auto loaded = ConfigLoader::load(config_path, config);
    if (!loaded.ok) {
        Logger::error(loaded.message);
        return 1;
    }
    OutputPathManager paths(config);
    std::cout << "map_id: " << config.map_id << '\n'
              << "version_id: " << config.version_id << '\n'
              << "input_file: " << config.input_path << '\n'
              << "storage_mode: " << config.storage_mode << '\n'
              << "voxel_size: " << config.voxel_size << '\n'
              << "origin: [" << config.origin_x << ", " << config.origin_y << ", " << config.origin_z << "]\n"
              << "tile_size: [" << config.tile_size_x_meter << ", " << config.tile_size_y_meter << "]\n"
              << "output_dir: " << paths.versionDir() << '\n';

    InitialVDBBuildService service(config);
    if (!service.run()) return 1;
    const auto& report = service.artifacts().report;
    std::cout << "input_points: " << report.input_points << '\n'
              << "written_points: " << report.written_points << '\n'
              << "duplicate_voxel_points: " << report.duplicate_voxel_points << '\n'
              << "invalid_points: " << report.invalid_points << '\n'
              << "tile_count: " << report.tile_count << '\n'
              << "output_dir: " << report.output_dir << '\n';
    return 0;
}

