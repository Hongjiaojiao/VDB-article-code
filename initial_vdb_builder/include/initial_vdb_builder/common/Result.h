#pragma once

#include <string>

namespace initial_vdb_builder {

struct Result {
    bool ok{false};
    std::string message;

    static Result success(std::string message = {}) { return {true, std::move(message)}; }
    static Result failure(std::string message) { return {false, std::move(message)}; }
};

} // namespace initial_vdb_builder

