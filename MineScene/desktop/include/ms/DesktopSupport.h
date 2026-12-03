#pragma once

#include "ms/SceneTypes.h"

#include <limits>
#include <filesystem>
#include <string>

namespace ms
{

std::string ToLowerCopy( std::string s );
bool EndsWith( const std::filesystem::path& path, const std::string& suffix );
std::string FormatVec3( const glm::vec3& v );
std::string HumanCount( std::size_t value );
bool AllFinite( const glm::vec3& v );

bool LoadPngRgba( const std::filesystem::path& path, PngImage& image, std::string& error );
bool LoadImageRgba( const std::filesystem::path& path, PngImage& image, std::string& error );
GLuint UploadTexture( const PngImage& image );
GLuint CompileShader( GLenum type, const char* source, std::string& error );
GLuint LinkProgram( const char* vs, const char* fs, std::string& error );

bool IntersectRayAabb( const Ray& ray, const Bounds& bounds, float& tNear );
bool IntersectRayTriangle( const Ray& ray, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c, float& t );
void BuildMeshAcceleration( SceneObject& object );
void BuildTexturedMeshAcceleration( SceneObject& object );
bool PickMeshTriangle( const SceneObject& object, const Ray& ray, float& t, uint32_t* triangleIndex = nullptr, glm::vec3* hitPoint = nullptr );
bool PickTexturedMeshTriangle( const SceneObject& object, const Ray& ray, float& t, glm::vec3* hitPoint = nullptr );
bool MeshIntersectsScreenRect( const SceneObject& object, const glm::mat4& viewProj, const ViewRect& viewport, const ImVec2& rectMin, const ImVec2& rectMax );
bool TexturedMeshIntersectsScreenRect( const SceneObject& object, const glm::mat4& viewProj, const ViewRect& viewport, const ImVec2& rectMin, const ImVec2& rectMax );

bool UploadColoredMesh( const ColoredMeshData& mesh, GpuMesh& gpu );
bool UploadTexturedMesh( const TexturedMeshData& mesh, GpuTexturedMesh& gpu );
bool EnsurePointChunkGpu( SceneObject& object, std::size_t chunkIndex, std::size_t stride );
bool UploadSceneObject( SceneObject& object, std::size_t maxTexturedSubmeshes = std::numeric_limits<std::size_t>::max() );
void DeleteGpuMesh( GpuMesh& gpu );
void DeleteGpuTexturedMesh( GpuTexturedMesh& gpu );
void DeleteSceneObjectGpu( SceneObject& object );

} // namespace ms
