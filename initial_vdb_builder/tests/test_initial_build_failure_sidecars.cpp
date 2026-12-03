#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/service/InitialVDBBuildService.h"

#include <cassert>
#include <filesystem>
#include <fstream>

int main() {
    const auto root =
        std::filesystem::temp_directory_path() / "initial_build_failure_sidecars";
    std::error_code ec;
    std::filesystem::remove_all(root, ec);

    initial_vdb_builder::InitVDBConfig config;
    config.map_id = "test_map";
    config.version_id = "v1";
    config.input_path = (root / "missing.unsupported").string();
    config.input_format = "unsupported";
    config.output_root = root.string();
    config.storage_mode = "single";
    config.voxel_size = 0.1;
    config.tile_size_x_meter = 1.0;
    config.tile_size_y_meter = 1.0;

    const auto version_dir = root / "test_map" / "versions" / "v1";
    std::filesystem::create_directories(version_dir);
    {
        std::ofstream(version_dir / "metadata.json") << "{}\n";
        std::ofstream(version_dir / "manifest.json") << "{}\n";
        std::ofstream(version_dir / "map_init.vdb") << "stale\n";
    }

    initial_vdb_builder::InitialVDBBuildService service(config);
    assert(!service.run());

    assert(std::filesystem::exists(version_dir / "build_report.json"));
    assert(!std::filesystem::exists(version_dir / "metadata.json"));
    assert(!std::filesystem::exists(version_dir / "manifest.json"));
    assert(!std::filesystem::exists(version_dir / "map_init.vdb"));
}
