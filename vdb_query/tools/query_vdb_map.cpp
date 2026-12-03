#include "vdb_query/config/VDBQueryConfigLoader.h"
#include "vdb_query/service/VDBQueryService.h"

#include <iostream>
#include <string>

namespace {

void printUsage() {
    std::cout << "usage: query_vdb_map --config <vdb_query_config.yaml>\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string config_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            config_path = argv[++i];
        } else if (arg == "-h" || arg == "--help") {
            printUsage();
            return 0;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << '\n';
            printUsage();
            return 2;
        }
    }
    if (config_path.empty()) {
        printUsage();
        return 2;
    }

    vdb_query::VDBQueryConfig config;
    const auto loaded = vdb_query::VDBQueryConfigLoader().load(config_path, config);
    if (!loaded.ok) {
        std::cerr << "[ERROR] " << loaded.message << '\n';
        return 1;
    }

    vdb_query::VDBQueryService service(config);
    const auto result = service.run();
    if (!result.ok) {
        std::cerr << "[ERROR] " << result.message << '\n';
        return 1;
    }
    std::cout << "output: " << config.output_path << '\n'
              << "report: " << config.report_path << '\n'
              << "output_points: " << result.statistics.output_points << '\n'
              << "spatial_candidate_records: "
              << result.statistics.spatial_candidate_records << '\n'
              << "overall_query_seconds: "
              << result.statistics.timing.overall_query_seconds << '\n';
    return 0;
}
