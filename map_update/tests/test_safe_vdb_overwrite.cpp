#include "TestHelpers.h"

#include "map_update/storage/SafeVDBOverwrite.h"
#include "map_update/vdb_update/VDBPointExtractor.h"

#include <cassert>

int main() {
    openvdb::initialize();
    const auto dir = test_helpers::tempDir("safe_overwrite");
    const auto path = dir / "map.vdb";
    const auto metadata = test_helpers::metadata();
    map_update::VDBPointRecord first;
    first.voxel_coord = {1, 1, 1};
    first.time_begin = 100;
    assert(test_helpers::writeVDB(path, {first}, metadata));

    map_update::VDBPointRecord second = first;
    second.time_begin = 200;
    auto grid =
        map_update::VDBPointRecordBuilder().buildFromRecords({second}, metadata);
    assert(map_update::SafeVDBOverwrite().writeAndReplace(
        path.string(), {grid}, true));
    assert(std::filesystem::exists(path.string() + ".bak"));
    map_update::VDBPointExtractor extractor;
    const auto records = extractor.extractRecords(path.string(), "points");
    assert(records.size() == 1 && records[0].time_begin == 200);
}
