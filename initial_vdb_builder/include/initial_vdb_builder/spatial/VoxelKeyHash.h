#pragma once

#include "initial_vdb_builder/spatial/VoxelKey.h"

#include <cstddef>
#include <functional>

namespace initial_vdb_builder {

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& key) const {
        std::size_t h = std::hash<int64_t>{}(key.x);
        h ^= std::hash<int64_t>{}(key.y) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<int64_t>{}(key.z) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

} // namespace initial_vdb_builder

