#include "TestHelpers.h"

#include "initial_vdb_builder/spatial/CoordinateTransform.h"
#include "initial_vdb_builder/spatial/TilePartitioner2D.h"
#include "map_update/collect/UpdatePointCloudCollector.h"
#include "map_update/validate/MapExtentValidator.h"

#include <cassert>
#include <limits>

int main() {
    const auto dir = test_helpers::tempDir("collector");
    const auto added = dir / "added.ply";
    const auto removed = dir / "removed.ply";
    test_helpers::writeBinaryPlyRgb(
        added, {{{0.11f, 0.11f, 0.11f}},
                 {{0.12f, 0.12f, 0.12f}},
                 {{0.31f, 0.31f, 0.11f}},
                 {{1.10f, 0.10f, 0.10f}},
                 {{std::numeric_limits<float>::quiet_NaN(), 0.10f, 0.10f}},
                 {{0.10f, std::numeric_limits<float>::infinity(), 0.10f}}},
               {{{10, 20, 30}}, {{30, 40, 50}}, {{70, 80, 90}},
                {{100, 110, 120}}, {{130, 140, 150}}, {{160, 170, 180}}});
    test_helpers::writeAsciiPly(
        removed, {{{"0.11", "0.11", "0.11"}},
                  {{"0.21", "0.21", "0.11"}}});
    auto metadata = test_helpers::metadata();
    map_update::MapManifest manifest;
    manifest.storage_mode = "tiled";
    manifest.tiles.push_back({{0, 0}, "tiles/tile_0_0.vdb", "points"});
    initial_vdb_builder::CoordinateTransform transform(0, 0, 0, 0.1);
    initial_vdb_builder::TilePartitioner2D partitioner(0.1, 1.0, 1.0);
    map_update::MapExtentValidator extent(metadata, manifest, partitioner);
    map_update::MapUpdateConfig config;
    config.added_points_path = added.string();
    config.removed_points_path = removed.string();
    config.input_format = "auto";
    map_update::UpdatePointCloudCollector collector;
    const auto result =
        collector.collect(config, metadata, manifest, transform, extent);
    assert(collector.lastError().empty());
    assert(result.added_input_points == 6);
    assert(result.added_invalid_points == 2);
    assert(result.added_duplicate_voxels == 1);
    assert(result.added_out_of_range_points == 1);
    assert(result.added_valid_voxels == 1);
    assert(result.removed_valid_voxels == 1);
    assert(result.overlap_added_removed_voxels == 1);
    assert(result.added_voxels.size() == 1);
    assert(result.added_voxels[0].rgb_r == 70);
    assert(result.added_voxels[0].rgb_g == 80);
    assert(result.added_voxels[0].rgb_b == 90);
    assert(result.removed_voxels.size() == 1);

    const auto no_rgb = dir / "added_no_rgb.ply";
    test_helpers::writeBinaryPly(no_rgb, {{{0.41f, 0.41f, 0.11f}}});
    map_update::MapUpdateConfig no_rgb_config;
    no_rgb_config.added_points_path = no_rgb.string();
    no_rgb_config.input_format = "auto";
    const auto no_rgb_result =
        collector.collect(no_rgb_config, metadata, manifest, transform, extent);
    assert(collector.lastError().empty());
    assert(no_rgb_result.added_voxels.size() == 1);
    assert(no_rgb_result.added_voxels[0].rgb_r == 255);
    assert(no_rgb_result.added_voxels[0].rgb_g == 255);
    assert(no_rgb_result.added_voxels[0].rgb_b == 255);
}
