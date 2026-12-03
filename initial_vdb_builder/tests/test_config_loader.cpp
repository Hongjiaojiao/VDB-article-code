#include "initial_vdb_builder/config/ConfigLoader.h"
#include <cassert>

int main() {
    initial_vdb_builder::InitVDBConfig c;
    c.map_id = "m";
    c.version_id = "v";
    c.input_path = "a.las";
    c.output_root = "/tmp/out";
    auto r = initial_vdb_builder::ConfigLoader::validate(c);
    assert(r.ok);
    c.storage_mode = "bad";
    r = initial_vdb_builder::ConfigLoader::validate(c);
    assert(!r.ok);
    return 0;
}

