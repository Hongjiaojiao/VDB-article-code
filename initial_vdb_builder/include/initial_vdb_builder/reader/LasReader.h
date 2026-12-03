#pragma once
#include "initial_vdb_builder/reader/PdalPointReader.h"
namespace initial_vdb_builder { class LasReader final : public PdalPointReader { public: LasReader() : PdalPointReader("las") {} }; }

