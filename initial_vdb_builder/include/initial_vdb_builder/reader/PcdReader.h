#pragma once
#include "initial_vdb_builder/reader/PdalPointReader.h"
namespace initial_vdb_builder { class PcdReader final : public PdalPointReader { public: PcdReader() : PdalPointReader("pcd") {} }; }

