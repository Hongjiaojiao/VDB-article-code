#pragma once
#include "initial_vdb_builder/reader/PdalPointReader.h"
namespace initial_vdb_builder { class LazReader final : public PdalPointReader { public: LazReader() : PdalPointReader("laz") {} }; }

