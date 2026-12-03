#include "map_update/config/MapUpdateConfigLoader.h"
#include "map_update/service/MapUpdateService.h"

#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string config_path;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--config") config_path = argv[++i];
    }
    if (config_path.empty()) {
        std::cerr << "usage: update_vdb_map --config <map_update_config.yaml>\n";
        return 2;
    }
    map_update::MapUpdateConfig config;
    const auto loaded =
        map_update::MapUpdateConfigLoader::load(config_path, config);
    if (!loaded.ok) {
        std::cerr << "[ERROR] " << loaded.message << '\n';
        return 1;
    }
    map_update::MapUpdateService service(config);
    if (!service.run()) {
        std::cerr << "[ERROR] " << service.lastError() << '\n';
        return 1;
    }
    const auto& report = service.report();
    std::cout << "status: " << report.status << '\n'
              << "update_time: " << report.update_time << '\n'
              << "closed_records: " << report.result.closed_records << '\n'
              << "added_records: " << report.result.added_records << '\n'
              << "rewritten_vdb_files: "
              << report.result.rewritten_vdb_files << '\n'
              << "affected_tiles: " << report.affected_tile_count << '\n';
    return 0;
}
