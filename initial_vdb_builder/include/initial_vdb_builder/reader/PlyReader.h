#pragma once
#include "initial_vdb_builder/reader/PdalPointReader.h"
namespace initial_vdb_builder { class PlyReader final : public PdalPointReader { public: PlyReader() : PdalPointReader("ply") {} }; }

