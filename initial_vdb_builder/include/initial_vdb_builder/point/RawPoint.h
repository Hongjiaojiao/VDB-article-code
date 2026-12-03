#pragma once

#include <cstdint>

namespace initial_vdb_builder {

struct Rgb8 {
    std::uint8_t r{255};
    std::uint8_t g{255};
    std::uint8_t b{255};
};

struct RawPoint {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    Rgb8 rgb;
    bool has_rgb{false};
};

} // namespace initial_vdb_builder

