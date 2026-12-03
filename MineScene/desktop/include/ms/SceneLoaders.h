#pragma once

#include "ms/SceneTypes.h"

#include <filesystem>
#include <functional>
#include <string>

namespace ms
{

using LoadProgressCallback = std::function<bool( float )>;

bool LoadObjFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress = {} );
bool LoadLasFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress = {} );
bool LoadPlyPointCloudFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress = {} );
bool LoadPcdPointCloudFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress = {} );
bool IsTerraPlyDirectory( const std::filesystem::path& path );
bool LoadTerraPlyDirectory( const std::filesystem::path& path, std::vector<SceneObject>& objects, std::string& error, const LoadProgressCallback& progress = {} );

} // namespace ms
