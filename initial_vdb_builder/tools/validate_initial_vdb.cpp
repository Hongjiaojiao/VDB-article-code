#include "initial_vdb_builder/config/ConfigLoader.h"
#include "initial_vdb_builder/vdb/VDBInspector.h"

#include <openvdb/openvdb.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace initial_vdb_builder;

namespace {

bool inspectionPassed(const VDBInspectionResult& result) {
    return result.file_open && result.grid_exists && result.grid_is_point_data &&
        result.voxel_size_pass && result.transform_origin_pass &&
        result.transform_roundtrip_pass && result.attributes_pass &&
        result.p_zero_offset_pass && result.time_end_infinity_pass &&
        result.max_one_point_per_voxel_pass && result.invalid_time_records == 0 &&
        result.roundtrip_failure_voxels == 0;
}

} // namespace

int main(int argc, char** argv) {
    std::string config_path;
    std::string vdb_path;
    std::string dir_path;
    std::string output_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) config_path = argv[++i];
        else if (arg == "--vdb" && i + 1 < argc) vdb_path = argv[++i];
        else if (arg == "--dir" && i + 1 < argc) dir_path = argv[++i];
        else if (arg == "--output" && i + 1 < argc) output_path = argv[++i];
        else {
            std::cerr << "usage: validate_initial_vdb --config FILE "
                         "(--vdb FILE | --dir DIR) --output REPORT.json\n";
            return 2;
        }
    }
    if (config_path.empty() || output_path.empty() ||
        (vdb_path.empty() == dir_path.empty())) {
        std::cerr << "config, output and exactly one of vdb/dir are required\n";
        return 2;
    }
    InitVDBConfig config;
    const auto loaded = ConfigLoader::load(config_path, config);
    if (!loaded.ok) {
        std::cerr << loaded.message << '\n';
        return 1;
    }
    std::vector<std::filesystem::path> files;
    if (!vdb_path.empty()) {
        files.emplace_back(vdb_path);
    } else {
        for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
            if (entry.is_regular_file() && entry.path().extension() == ".vdb") {
                files.push_back(entry.path());
            }
        }
        std::sort(files.begin(), files.end());
    }
    openvdb::initialize();
    VDBInspector inspector;
    std::size_t leaves = 0, voxels = 0, records = 0;
    std::size_t p_zero = 0, p_nonzero = 0, active = 0, invalid_time = 0;
    std::size_t roundtrip_failures = 0, failed_files = 0;
    for (const auto& file : files) {
        const auto result = inspector.inspectFile(file.string(), config);
        leaves += result.leaf_node_count;
        voxels += result.checked_voxels;
        records += result.point_count;
        p_zero += result.p_zero_records;
        p_nonzero += result.p_nonzero_records;
        active += result.initial_active_records;
        invalid_time += result.invalid_time_records;
        roundtrip_failures += result.roundtrip_failure_voxels;
        if (!inspectionPassed(result)) ++failed_files;
    }
    const auto output_parent = std::filesystem::path(output_path).parent_path();
    if (!output_parent.empty()) std::filesystem::create_directories(output_parent);
    std::ofstream out(output_path);
    if (!out) return 1;
    const bool passed = failed_files == 0 && !files.empty();
    out << "{\n"
        << "  \"schema_version\": \"initial_vdb_validation_report_v1\",\n"
        << "  \"validation_scope\": \"full_map\",\n"
        << "  \"status\": \"" << (passed ? "passed" : "failed") << "\",\n"
        << "  \"checked_vdb_files\": " << files.size() << ",\n"
        << "  \"failed_vdb_files\": " << failed_files << ",\n"
        << "  \"checked_leaf_nodes\": " << leaves << ",\n"
        << "  \"checked_voxels\": " << voxels << ",\n"
        << "  \"checked_records\": " << records << ",\n"
        << "  \"total_records\": " << records << ",\n"
        << "  \"p_zero_records\": " << p_zero << ",\n"
        << "  \"p_nonzero_records\": " << p_nonzero << ",\n"
        << "  \"initial_active_records\": " << active << ",\n"
        << "  \"invalid_time_records\": " << invalid_time << ",\n"
        << "  \"roundtrip_checked_voxels\": " << voxels << ",\n"
        << "  \"roundtrip_failure_voxels\": " << roundtrip_failures << "\n"
        << "}\n";
    return passed ? 0 : 1;
}
