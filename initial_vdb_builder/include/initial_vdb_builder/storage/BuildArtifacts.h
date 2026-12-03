#pragma once

#include "initial_vdb_builder/spatial/TileKey2D.h"

#include <cstddef>
#include <string>
#include <vector>

namespace initial_vdb_builder {

struct TileArtifact {
    TileKey2D key;
    std::string relative_path;
};

struct BuildReport {
    std::string status{"success"};
    std::string input_file;
    std::string input_format;
    std::string storage_mode;
    double voxel_size{0.05};
    std::size_t input_points{0};
    std::size_t invalid_points{0};
    std::size_t written_points{0};
    std::size_t duplicate_voxel_points{0};
    std::size_t tile_count{0};
    std::size_t leaf_node_count{0};
    double time_begin{0.0};
    double build_time_seconds{0.0};
    double input_and_bucket_stage_seconds{0.0};
    double tile_load_sort_deduplicate_seconds{0.0};
    double pointdatagrid_build_seconds{0.0};
    double vdb_write_seconds{0.0};
    double metadata_manifest_write_seconds{0.0};
    double peak_rss_mb{0.0};
    std::string peak_rss_source{"getrusage_ru_maxrss"};
    std::string output_dir;
};

struct BuildArtifacts {
    BuildReport report;
    std::vector<TileArtifact> tiles;
};

} // namespace initial_vdb_builder
