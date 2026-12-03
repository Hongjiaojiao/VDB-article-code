#include "map_update/service/UpdateResultInspector.h"

#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string version_dir;
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--version-dir") version_dir = argv[++i];
    }
    if (version_dir.empty()) {
        std::cerr << "usage: inspect_update_result --version-dir <version_dir>\n";
        return 2;
    }
    const auto result =
        map_update::UpdateResultInspector().inspect(version_dir);
    std::cout << "passed: " << (result.passed ? "yes" : "no") << '\n'
              << "checked_vdb_files: " << result.checked_vdb_files << '\n'
              << "point_records: " << result.point_records << '\n'
              << "active_records: " << result.active_records << '\n'
              << "message: " << result.message << '\n';
    return result.passed ? 0 : 1;
}
