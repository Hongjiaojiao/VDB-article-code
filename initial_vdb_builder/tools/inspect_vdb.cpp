#include "initial_vdb_builder/config/ConfigLoader.h"
#include "initial_vdb_builder/vdb/VDBInspector.h"

#include <openvdb/openvdb.h>

#include <filesystem>
#include <iostream>
#include <string>

using namespace initial_vdb_builder;

namespace {
void printResult(const std::string& path, const VDBInspectionResult& r) {
    std::cout << "file: " << path << '\n'
              << "grid exists: " << (r.grid_exists ? "yes" : "no") << '\n'
              << "grid type: " << (r.grid_is_point_data ? "PointDataGrid" : "other") << '\n'
              << "voxel size: " << (r.voxel_size_pass ? "pass" : "fail") << '\n'
              << "transform origin: " << (r.transform_origin_pass ? "pass" : "fail") << '\n'
              << "transform roundtrip: " << (r.transform_roundtrip_pass ? "pass" : "fail") << '\n'
              << "attributes: " << (r.attributes_pass ? "pass" : "fail") << '\n'
              << "P zero offset: " << (r.p_zero_offset_pass ? "pass" : "fail") << '\n'
              << "time_end infinity: " << (r.time_end_infinity_pass ? "pass" : "fail") << '\n'
              << "rgb attributes: " << (r.rgb_attributes_pass ? "pass" : "fail") << '\n'
              << "max one point per voxel: " << (r.max_one_point_per_voxel_pass ? "pass" : "fail") << '\n'
              << "point count: " << r.point_count << '\n';
    if (!r.message.empty()) {
        std::cout << "message: " << r.message << '\n';
    }
    std::cout << '\n';
}
}

int main(int argc, char** argv) {
    std::string config_path = "config/init_vdb_config.yaml";
    std::string vdb_path;
    std::string dir_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (arg == "--vdb" && i + 1 < argc) vdb_path = argv[++i];
        else if (arg == "--dir" && i + 1 < argc) dir_path = argv[++i];
        else {
            std::cerr << "usage: inspect_vdb (--vdb file.vdb | --dir tiles_dir) [--config config/init_vdb_config.yaml]\n";
            return 2;
        }
    }
    if (vdb_path.empty() && dir_path.empty()) {
        std::cerr << "either --vdb or --dir is required\n";
        return 2;
    }
    InitVDBConfig config;
    const auto loaded = ConfigLoader::load(config_path, config);
    if (!loaded.ok) {
        std::cerr << loaded.message << '\n';
        return 1;
    }
    openvdb::initialize();
    VDBInspector inspector;
    bool all_ok = true;
    if (!vdb_path.empty()) {
        const auto r = inspector.inspectFile(vdb_path, config);
        printResult(vdb_path, r);
        all_ok = r.grid_exists && r.grid_is_point_data && r.voxel_size_pass &&
                 r.transform_origin_pass && r.transform_roundtrip_pass && r.attributes_pass &&
                 r.p_zero_offset_pass && r.time_end_infinity_pass && r.rgb_attributes_pass && r.max_one_point_per_voxel_pass;
    } else {
        for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
            if (entry.path().extension() != ".vdb") continue;
            const auto r = inspector.inspectFile(entry.path().string(), config);
            printResult(entry.path().string(), r);
            all_ok &= r.grid_exists && r.grid_is_point_data && r.voxel_size_pass &&
                      r.transform_origin_pass && r.transform_roundtrip_pass && r.attributes_pass &&
                      r.p_zero_offset_pass && r.time_end_infinity_pass && r.rgb_attributes_pass && r.max_one_point_per_voxel_pass;
        }
    }
    return all_ok ? 0 : 1;
}
