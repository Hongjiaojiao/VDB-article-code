#include "map_update/history/VoxelHistorySorter.h"

#include <cassert>

int main() {
    std::vector<map_update::VDBPointRecord> records(3);
    for (auto& r : records) r.voxel_coord = {1, 2, 3};
    records[0].time_begin = 300;
    records[1].time_begin = 100;
    records[2].time_begin = 200;
    const auto sorted =
        map_update::VoxelHistorySorter().sortRecordsByVoxelHistoryTime(records);
    assert(sorted[0].time_begin == 100);
    assert(sorted[1].time_begin == 200);
    assert(sorted[2].time_begin == 300);
}
