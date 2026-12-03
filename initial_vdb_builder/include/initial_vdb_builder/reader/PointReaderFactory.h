#pragma once

#include "initial_vdb_builder/config/InitVDBConfig.h"
#include "initial_vdb_builder/point/IPointReader.h"

#include <memory>

namespace initial_vdb_builder {

std::unique_ptr<IPointReader> createPointReader(const InitVDBConfig& config);

} // namespace initial_vdb_builder

