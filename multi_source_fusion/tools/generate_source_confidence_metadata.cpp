#include "multi_source_fusion/MultiSourceFusion.h"

#include <iostream>

int main(int argc, char** argv) {
    if (argc != 3 || std::string(argv[1]) != "--config") {
        std::cerr << "Usage: generate_source_confidence_metadata --config <metadata.yaml>\n";
        return 2;
    }
    try {
        const auto config = multi_source_fusion::loadSourceMetadataBuildConfig(argv[2]);
        multi_source_fusion::buildSourceConfidenceMetadata(config);
        std::cout << "source confidence metadata generated\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "generate_source_confidence_metadata failed: " << ex.what() << "\n";
        return 1;
    }
}
