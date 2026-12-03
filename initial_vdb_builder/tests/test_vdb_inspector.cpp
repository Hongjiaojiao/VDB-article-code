#include "initial_vdb_builder/vdb/PointDataGridBuilder.h"
#include "initial_vdb_builder/vdb/VDBInspector.h"
#include "initial_vdb_builder/vdb/VDBWriter.h"
#include "initial_vdb_builder/vdb/VDBSchema.h"

#include <openvdb/points/AttributeArray.h>

#include <cassert>
#include <filesystem>
#include <limits>
#include <set>
#include <tuple>

int main() {
    openvdb::initialize();
    initial_vdb_builder::InitVDBConfig c;
    c.map_id = "test";
    c.version_id = "v";
    c.output_root = "/tmp";
    c.input_path = "dummy.las";
    c.grid_name = "points";
    c.voxel_size = 0.05;
    c.origin_x = 0.025;
    c.origin_y = -0.075;
    c.origin_z = 1.025;
    std::vector<openvdb::Coord> coords{openvdb::Coord(0, 0, 0), openvdb::Coord(1, 0, 0), openvdb::Coord(1, 1, 0)};
    initial_vdb_builder::PointDataGridBuilder builder(c);
    const std::vector<initial_vdb_builder::Rgb8> colors{
        {10, 20, 30}, {40, 50, 60}, {70, 80, 90}};
    auto colored_grid = builder.buildFromVoxelCoords(
        coords, 123.0, std::numeric_limits<double>::infinity(), colors);
    std::set<std::tuple<int, int, int>> actual_colors;
    for (auto leaf = colored_grid->tree().cbeginLeaf(); leaf; ++leaf) {
        const auto ri = leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_R);
        const auto gi = leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_G);
        const auto bi = leaf->attributeSet().find(initial_vdb_builder::VDBSchema::ATTR_RGB_B);
        const auto r = openvdb::points::AttributeHandle<uint8_t>::create(leaf->constAttributeArray(ri));
        const auto g = openvdb::points::AttributeHandle<uint8_t>::create(leaf->constAttributeArray(gi));
        const auto b = openvdb::points::AttributeHandle<uint8_t>::create(leaf->constAttributeArray(bi));
        for (auto point = leaf->beginIndexOn(); point; ++point) {
            actual_colors.emplace(r->get(*point), g->get(*point), b->get(*point));
        }
    }
    const std::set<std::tuple<int, int, int>> expected_colors{
        {10, 20, 30}, {40, 50, 60}, {70, 80, 90}};
    assert(actual_colors == expected_colors);

    auto grid = colored_grid;
    const std::string path = "/tmp/initial_vdb_builder_test.vdb";
    assert(initial_vdb_builder::VDBWriter().write(path, {grid}));
    const auto r = initial_vdb_builder::VDBInspector().inspectFile(path, c);
    assert(r.grid_exists);
    assert(r.grid_is_point_data);
    assert(r.voxel_size_pass);
    assert(r.transform_origin_pass);
    assert(r.transform_roundtrip_pass);
    assert(r.attributes_pass);
    assert(r.p_zero_offset_pass);
    assert(r.time_end_infinity_pass);
    assert(r.rgb_attributes_pass);
    assert(r.colored_records == 3);
    assert(r.max_one_point_per_voxel_pass);
    assert(r.point_count == 3);
    assert(r.p_zero_records == 3);
    assert(r.p_nonzero_records == 0);
    assert(r.initial_active_records == 3);
    assert(r.invalid_time_records == 0);
    assert(r.roundtrip_failure_voxels == 0);
    std::filesystem::remove(path);
    return 0;
}
