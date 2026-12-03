#include "map_update/planner/TileUpdateQueueBuilder.h"

#include <cassert>

int main() {
    initial_vdb_builder::TilePartitioner2D partitioner(1.0, 10.0, 10.0);
    map_update::UpdateVoxelSet set;
    set.added_voxels = {{{1, 1, 0}, 1, 2, 3}, {{11, 1, 0}, 4, 5, 6}};
    set.removed_voxels = {{2, 2, 0}};
    const auto queues =
        map_update::TileUpdateQueueBuilder(partitioner).buildQueues(set);
    assert(queues.added_tile_queues.size() == 2);
    assert(queues.removed_tile_queues.size() == 1);
    assert(queues.added_tile_queues.at({0, 0}).size() == 1);
    assert(queues.added_tile_queues.at({0, 0})[0].rgb_r == 1);
    assert(queues.removed_tile_queues.at({0, 0}).size() == 1);
}
