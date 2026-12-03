#pragma once

#include <iostream>
#include <string>

namespace initial_vdb_builder {

class Logger {
public:
    static void info(const std::string& message) { std::cout << "[INFO] " << message << '\n' << std::flush; }
    static void warn(const std::string& message) { std::cerr << "[WARN] " << message << '\n' << std::flush; }
    static void error(const std::string& message) { std::cerr << "[ERROR] " << message << '\n' << std::flush; }
};

} // namespace initial_vdb_builder
