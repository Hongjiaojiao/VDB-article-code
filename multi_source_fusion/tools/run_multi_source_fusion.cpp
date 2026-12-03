#include "multi_source_fusion/MultiSourceFusion.h"

#include <chrono>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 3 || std::string(argv[1]) != "--config") {
        std::cerr << "Usage: run_multi_source_fusion --config <fusion.yaml>\n";
        return 2;
    }
    try {
        const auto config_load_start = std::chrono::steady_clock::now();
        auto config = multi_source_fusion::loadFusionConfig(argv[2]);
        config.config_load_seconds =
            std::chrono::duration<double>(
                std::chrono::steady_clock::now() - config_load_start).count();
        const auto result = multi_source_fusion::runFusion(config);
        multi_source_fusion::publishFusionOutputs(config, result);
        std::cout << "multi_source_fusion ok: added="
                  << result.fused_added.size()
                  << ", removed=" << result.fused_removed.size()
                  << ", conflict=" << result.conflicts.size() << "\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "run_multi_source_fusion failed: " << ex.what() << "\n";
        return 1;
    }
}
