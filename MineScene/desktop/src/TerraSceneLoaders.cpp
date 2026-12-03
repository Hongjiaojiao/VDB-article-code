#include "ms/SceneLoaders.h"

#include "ms/DesktopSupport.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace ms
{

namespace
{

struct TerraFaceRecord
{
    std::array<uint32_t, 3> indices{};
    std::array<glm::vec2, 3> uvs{};
    int textureIndex{ 0 };
};

struct TerraFaceScratch
{
    std::vector<uint32_t> indices;
    std::vector<glm::vec2> uvs;
    std::vector<double> uvScalars;
    int textureIndex{ 0 };
};

enum class PlyScalarType
{
    Int8,
    UInt8,
    Int16,
    UInt16,
    Int32,
    UInt32,
    Float32,
    Float64,
    Unknown
};

enum class TerraFastParseResult
{
    Parsed,
    Unsupported,
    Failed
};

struct PlyPropertyDef
{
    std::string name;
    bool isList{ false };
    PlyScalarType countType{ PlyScalarType::Unknown };
    PlyScalarType valueType{ PlyScalarType::Unknown };
};

PlyScalarType ParsePlyScalarType_( std::string_view typeName )
{
    if ( typeName == "char" || typeName == "int8" )
        return PlyScalarType::Int8;
    if ( typeName == "uchar" || typeName == "uint8" )
        return PlyScalarType::UInt8;
    if ( typeName == "short" || typeName == "int16" )
        return PlyScalarType::Int16;
    if ( typeName == "ushort" || typeName == "uint16" )
        return PlyScalarType::UInt16;
    if ( typeName == "int" || typeName == "int32" )
        return PlyScalarType::Int32;
    if ( typeName == "uint" || typeName == "uint32" )
        return PlyScalarType::UInt32;
    if ( typeName == "float" || typeName == "float32" )
        return PlyScalarType::Float32;
    if ( typeName == "double" || typeName == "float64" )
        return PlyScalarType::Float64;
    return PlyScalarType::Unknown;
}

bool ReadPlyScalarAsDouble_( std::ifstream& in, PlyScalarType type, double& value )
{
    switch ( type )
    {
    case PlyScalarType::Int8:
    {
        std::int8_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt8:
    {
        std::uint8_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Int16:
    {
        std::int16_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt16:
    {
        std::uint16_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Int32:
    {
        std::int32_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt32:
    {
        std::uint32_t raw = 0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Float32:
    {
        float raw = 0.0f;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Float64:
    {
        double raw = 0.0;
        in.read( reinterpret_cast<char*>( &raw ), sizeof( raw ) );
        if ( !in )
            return false;
        value = raw;
        return true;
    }
    case PlyScalarType::Unknown:
        return false;
    }
    return false;
}

bool ReadPlyScalarAsInt64_( std::ifstream& in, PlyScalarType type, std::int64_t& value )
{
    double scalar = 0.0;
    if ( !ReadPlyScalarAsDouble_( in, type, scalar ) )
        return false;
    value = std::int64_t( scalar );
    return true;
}

std::size_t PlyScalarBinarySize_( PlyScalarType type )
{
    switch ( type )
    {
    case PlyScalarType::Int8:
    case PlyScalarType::UInt8:
        return 1u;
    case PlyScalarType::Int16:
    case PlyScalarType::UInt16:
        return 2u;
    case PlyScalarType::Int32:
    case PlyScalarType::UInt32:
    case PlyScalarType::Float32:
        return 4u;
    case PlyScalarType::Float64:
        return 8u;
    case PlyScalarType::Unknown:
        return 0u;
    }
    return 0u;
}

template<typename T>
bool ReadTrivialFromMemory_( const unsigned char*& ptr, const unsigned char* end, T& value )
{
    if ( std::size_t( end - ptr ) < sizeof( T ) )
        return false;
    std::memcpy( &value, ptr, sizeof( T ) );
    ptr += sizeof( T );
    return true;
}

bool ReadPlyScalarFromMemoryAsDouble_( const unsigned char*& ptr, const unsigned char* end, PlyScalarType type, double& value )
{
    switch ( type )
    {
    case PlyScalarType::Int8:
    {
        std::int8_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt8:
    {
        std::uint8_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Int16:
    {
        std::int16_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt16:
    {
        std::uint16_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Int32:
    {
        std::int32_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::UInt32:
    {
        std::uint32_t raw = 0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Float32:
    {
        float raw = 0.0f;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = double( raw );
        return true;
    }
    case PlyScalarType::Float64:
    {
        double raw = 0.0;
        if ( !ReadTrivialFromMemory_( ptr, end, raw ) )
            return false;
        value = raw;
        return true;
    }
    case PlyScalarType::Unknown:
        return false;
    }
    return false;
}

bool ReadPlyScalarFromMemoryAsInt64_( const unsigned char*& ptr, const unsigned char* end, PlyScalarType type, std::int64_t& value )
{
    double scalar = 0.0;
    if ( !ReadPlyScalarFromMemoryAsDouble_( ptr, end, type, scalar ) )
        return false;
    value = std::int64_t( scalar );
    return true;
}

bool IsColorProperty_( const std::string& name )
{
    return name == "red" || name == "green" || name == "blue" || name == "alpha" ||
        name == "r" || name == "g" || name == "b" || name == "a" ||
        name == "diffuse_red" || name == "diffuse_green" || name == "diffuse_blue";
}

float NormalizePlyColor_( double value )
{
    if ( value <= 1.0 )
        return std::clamp( float( value ), 0.0f, 1.0f );
    return std::clamp( float( value / 255.0 ), 0.0f, 1.0f );
}

std::optional<std::size_t> ParseTrailingUnsigned_( std::string_view text )
{
    if ( text.empty() )
        return std::nullopt;

    std::size_t end = text.size();
    while ( end > 0u && std::isdigit( static_cast<unsigned char>( text[end - 1u] ) ) )
        --end;
    if ( end == text.size() )
        return std::nullopt;

    std::size_t value = 0u;
    for ( std::size_t i = end; i < text.size(); ++i )
        value = value * 10u + std::size_t( text[i] - '0' );
    return value;
}

bool FinalizeTexturedTerraObject_( SceneObject& object )
{
    object.bounds = object.localBounds;
    object.texturedSubmeshes.erase(
        std::remove_if( object.texturedSubmeshes.begin(), object.texturedSubmeshes.end(), []( const TexturedSubmesh& submesh )
        {
            return submesh.mesh.vertices.empty() || submesh.mesh.indices.empty();
        } ),
        object.texturedSubmeshes.end() );
    if ( object.texturedSubmeshes.empty() )
        return false;
    BuildTexturedMeshAcceleration( object );
    return true;
}

bool ReadTerraFace_( std::ifstream& in,
                     const std::filesystem::path& plyPath,
                     const std::vector<PlyPropertyDef>& faceProperties,
                     std::size_t vertexCount,
                     TerraFaceScratch& scratch,
                     std::string& error )
{
    scratch.indices.clear();
    scratch.uvs.clear();
    scratch.uvScalars.clear();
    scratch.textureIndex = 0;

    for ( const auto& property : faceProperties )
    {
        if ( property.isList )
        {
            std::int64_t itemCount = 0;
            if ( !ReadPlyScalarAsInt64_( in, property.countType, itemCount ) )
            {
                error = "Terra PLY 面列表属性读取失败: " + plyPath.string();
                return false;
            }
            itemCount = std::max<std::int64_t>( itemCount, 0 );

            if ( property.name == "vertex_indices" || property.name == "vertex_index" )
            {
                scratch.indices.resize( std::size_t( itemCount ) );
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    std::int64_t indexValue = 0;
                    if ( !ReadPlyScalarAsInt64_( in, property.valueType, indexValue ) || indexValue < 0 || std::size_t( indexValue ) >= vertexCount )
                    {
                        error = "Terra PLY 面索引越界: " + plyPath.string();
                        return false;
                    }
                    scratch.indices[std::size_t( item )] = uint32_t( indexValue );
                }
            }
            else if ( property.name == "texcoord" )
            {
                const std::size_t uvCount = std::size_t( itemCount );
                scratch.uvScalars.resize( uvCount );
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    if ( !ReadPlyScalarAsDouble_( in, property.valueType, scratch.uvScalars[std::size_t( item )] ) )
                    {
                        error = "Terra PLY 纹理坐标读取失败: " + plyPath.string();
                        return false;
                    }
                }
                scratch.uvs.clear();
                scratch.uvs.reserve( scratch.uvScalars.size() / 2u );
                for ( std::size_t item = 0; item + 1u < scratch.uvScalars.size(); item += 2u )
                    scratch.uvs.emplace_back( float( scratch.uvScalars[item] ), float( scratch.uvScalars[item + 1u] ) );
            }
            else
            {
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    double ignoredValue = 0.0;
                    if ( !ReadPlyScalarAsDouble_( in, property.valueType, ignoredValue ) )
                    {
                        error = "Terra PLY 面列表数据读取失败: " + plyPath.string();
                        return false;
                    }
                }
            }
        }
        else
        {
            std::int64_t scalarValue = 0;
            if ( !ReadPlyScalarAsInt64_( in, property.valueType, scalarValue ) )
            {
                error = "Terra PLY 面属性读取失败: " + plyPath.string();
                return false;
            }
            if ( property.name == "texnumber" )
                scratch.textureIndex = int( scalarValue );
        }
    }

    return true;
}

template<typename Callback>
bool ForEachTerraTriangle_( std::ifstream& in,
                            const std::filesystem::path& plyPath,
                            const std::vector<PlyPropertyDef>& faceProperties,
                            std::size_t vertexCount,
                            std::size_t faceCount,
                            bool texturedMode,
                            std::size_t textureCount,
                            TerraFaceScratch& scratch,
                            Callback&& callback,
                            std::string& error )
{
    for ( std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex )
    {
        if ( !ReadTerraFace_( in, plyPath, faceProperties, vertexCount, scratch, error ) )
            return false;

        if ( scratch.indices.size() < 3u )
            continue;

        if ( texturedMode )
        {
            if ( scratch.textureIndex < 0 || std::size_t( scratch.textureIndex ) >= textureCount )
            {
                error = "Terra PLY 纹理编号无效: " + plyPath.string();
                return false;
            }
            if ( scratch.uvs.size() < scratch.indices.size() )
            {
                error = "Terra PLY 纹理坐标数量不足: " + plyPath.string();
                return false;
            }
        }

        for ( std::size_t tri = 1; tri + 1u < scratch.indices.size(); ++tri )
        {
            TerraFaceRecord face;
            face.indices = { scratch.indices[0], scratch.indices[tri], scratch.indices[tri + 1u] };
            face.textureIndex = scratch.textureIndex;
            if ( texturedMode )
                face.uvs = { scratch.uvs[0], scratch.uvs[tri], scratch.uvs[tri + 1u] };
            callback( face );
        }
    }
    return true;
}

bool ReadTerraFaceFromMemory_( const unsigned char*& ptr,
                               const unsigned char* end,
                               const std::filesystem::path& plyPath,
                               const std::vector<PlyPropertyDef>& faceProperties,
                               std::size_t vertexCount,
                               TerraFaceScratch& scratch,
                               std::string& error )
{
    scratch.indices.clear();
    scratch.uvs.clear();
    scratch.uvScalars.clear();
    scratch.textureIndex = 0;

    for ( const auto& property : faceProperties )
    {
        if ( property.isList )
        {
            std::int64_t itemCount = 0;
            if ( !ReadPlyScalarFromMemoryAsInt64_( ptr, end, property.countType, itemCount ) )
            {
                error = "Terra PLY 面列表属性读取失败: " + plyPath.string();
                return false;
            }
            itemCount = std::max<std::int64_t>( itemCount, 0 );

            if ( property.name == "vertex_indices" || property.name == "vertex_index" )
            {
                scratch.indices.resize( std::size_t( itemCount ) );
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    std::int64_t indexValue = 0;
                    if ( !ReadPlyScalarFromMemoryAsInt64_( ptr, end, property.valueType, indexValue ) ||
                         indexValue < 0 || std::size_t( indexValue ) >= vertexCount )
                    {
                        error = "Terra PLY 面索引越界: " + plyPath.string();
                        return false;
                    }
                    scratch.indices[std::size_t( item )] = uint32_t( indexValue );
                }
            }
            else if ( property.name == "texcoord" )
            {
                scratch.uvScalars.resize( std::size_t( itemCount ) );
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    if ( !ReadPlyScalarFromMemoryAsDouble_( ptr, end, property.valueType, scratch.uvScalars[std::size_t( item )] ) )
                    {
                        error = "Terra PLY 纹理坐标读取失败: " + plyPath.string();
                        return false;
                    }
                }
                scratch.uvs.clear();
                scratch.uvs.reserve( scratch.uvScalars.size() / 2u );
                for ( std::size_t item = 0; item + 1u < scratch.uvScalars.size(); item += 2u )
                    scratch.uvs.emplace_back( float( scratch.uvScalars[item] ), float( scratch.uvScalars[item + 1u] ) );
            }
            else
            {
                const std::size_t valueSize = PlyScalarBinarySize_( property.valueType );
                if ( valueSize == 0u || std::size_t( end - ptr ) < std::size_t( itemCount ) * valueSize )
                {
                    error = "Terra PLY 面列表数据读取失败: " + plyPath.string();
                    return false;
                }
                ptr += std::size_t( itemCount ) * valueSize;
            }
        }
        else
        {
            std::int64_t scalarValue = 0;
            if ( !ReadPlyScalarFromMemoryAsInt64_( ptr, end, property.valueType, scalarValue ) )
            {
                error = "Terra PLY 面属性读取失败: " + plyPath.string();
                return false;
            }
            if ( property.name == "texnumber" )
                scratch.textureIndex = int( scalarValue );
        }
    }

    return true;
}

template<typename Callback>
bool ForEachTerraTriangleMemory_( const unsigned char* begin,
                                  const unsigned char* end,
                                  const std::filesystem::path& plyPath,
                                  const std::vector<PlyPropertyDef>& faceProperties,
                                  std::size_t vertexCount,
                                  std::size_t faceCount,
                                  bool texturedMode,
                                  std::size_t textureCount,
                                  TerraFaceScratch& scratch,
                                  Callback&& callback,
                                  std::string& error )
{
    const unsigned char* ptr = begin;
    for ( std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex )
    {
        if ( !ReadTerraFaceFromMemory_( ptr, end, plyPath, faceProperties, vertexCount, scratch, error ) )
            return false;

        if ( scratch.indices.size() < 3u )
            continue;

        if ( texturedMode )
        {
            if ( scratch.textureIndex < 0 || std::size_t( scratch.textureIndex ) >= textureCount )
            {
                error = "Terra PLY 纹理编号无效: " + plyPath.string();
                return false;
            }
            if ( scratch.uvs.size() < scratch.indices.size() )
            {
                error = "Terra PLY 纹理坐标数量不足: " + plyPath.string();
                return false;
            }
        }

        for ( std::size_t tri = 1; tri + 1u < scratch.indices.size(); ++tri )
        {
            TerraFaceRecord face;
            face.indices = { scratch.indices[0], scratch.indices[tri], scratch.indices[tri + 1u] };
            face.textureIndex = scratch.textureIndex;
            if ( texturedMode )
                face.uvs = { scratch.uvs[0], scratch.uvs[tri], scratch.uvs[tri + 1u] };
            callback( face );
        }
    }
    return true;
}

void AccumulateTerraFaceNormal_( const TerraFaceRecord& face,
                                 const std::vector<glm::vec3>& localPositions,
                                 std::vector<glm::vec3>& accumulatedNormals )
{
    const glm::vec3 n = glm::cross(
        localPositions[face.indices[1]] - localPositions[face.indices[0]],
        localPositions[face.indices[2]] - localPositions[face.indices[0]] );
    if ( glm::dot( n, n ) <= 1e-18f )
        return;
    accumulatedNormals[face.indices[0]] += n;
    accumulatedNormals[face.indices[1]] += n;
    accumulatedNormals[face.indices[2]] += n;
}

glm::vec3 ResolveTerraVertexNormal_( uint32_t idx,
                                     const std::vector<glm::vec3>& accumulatedNormals,
                                     const std::vector<glm::vec3>& inputNormals,
                                     const std::vector<bool>& hasInputNormal )
{
    if ( glm::dot( accumulatedNormals[idx], accumulatedNormals[idx] ) > 1e-18f )
        return glm::normalize( accumulatedNormals[idx] );
    if ( hasInputNormal[idx] && glm::dot( inputNormals[idx], inputNormals[idx] ) > 1e-18f )
        return glm::normalize( inputNormals[idx] );
    return glm::vec3( 0.0f, 0.0f, 1.0f );
}

TerraFastParseResult TryParseTerraPlyBlockFast_( std::ifstream& in,
                                                 std::streampos dataOffset,
                                                 const std::filesystem::path& plyPath,
                                                 const std::vector<std::string>& textureFiles,
                                                 const std::vector<PlyPropertyDef>& vertexProperties,
                                                 const std::vector<PlyPropertyDef>& faceProperties,
                                                 std::size_t vertexCount,
                                                 std::size_t faceCount,
                                                 bool texturedMode,
                                                 SceneObject& object,
                                                 std::string& error )
{
    std::size_t vertexStride = 0;
    std::vector<std::size_t> vertexOffsets;
    vertexOffsets.reserve( vertexProperties.size() );
    for ( const auto& property : vertexProperties )
    {
        if ( property.isList )
            return TerraFastParseResult::Unsupported;
        const std::size_t scalarSize = PlyScalarBinarySize_( property.valueType );
        if ( scalarSize == 0u )
            return TerraFastParseResult::Unsupported;
        vertexOffsets.push_back( vertexStride );
        vertexStride += scalarSize;
    }

    in.clear();
    in.seekg( 0, std::ios::end );
    const std::streampos endPos = in.tellg();
    if ( endPos < dataOffset )
    {
        error = "Terra PLY 数据区定位失败: " + plyPath.string();
        return TerraFastParseResult::Failed;
    }
    const std::size_t remainingBytes = std::size_t( endPos - dataOffset );
    in.seekg( dataOffset );
    if ( !in )
    {
        error = "Terra PLY 数据区定位失败: " + plyPath.string();
        return TerraFastParseResult::Failed;
    }

    std::vector<unsigned char> data( remainingBytes );
    if ( remainingBytes > 0u )
    {
        in.read( reinterpret_cast<char*>( data.data() ), std::streamsize( remainingBytes ) );
        if ( !in )
        {
            error = "Terra PLY 数据读取失败: " + plyPath.string();
            return TerraFastParseResult::Failed;
        }
    }

    const unsigned char* dataBegin = data.data();
    const unsigned char* dataEnd = data.data() + data.size();
    const std::size_t vertexBytes = vertexCount * vertexStride;
    if ( vertexBytes > data.size() )
    {
        error = "Terra PLY 顶点区大小异常: " + plyPath.string();
        return TerraFastParseResult::Failed;
    }

    std::vector<glm::vec3> positions( vertexCount );
    std::vector<glm::vec3> inputNormals( vertexCount, glm::vec3( 0.0f ) );
    std::vector<glm::vec4> inputColors( vertexCount, glm::vec4( 0.72f, 0.76f, 0.80f, 1.0f ) );
    std::vector<bool> hasInputNormal( vertexCount, false );
    std::vector<bool> hasInputColor( vertexCount, false );
    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );

    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        glm::dvec3 position( 0.0 );
        glm::vec3 normal( 0.0f, 0.0f, 1.0f );
        glm::vec4 color = inputColors[i];
        const unsigned char* vertexBase = dataBegin + i * vertexStride;
        for ( std::size_t propertyIndex = 0; propertyIndex < vertexProperties.size(); ++propertyIndex )
        {
            const auto& property = vertexProperties[propertyIndex];
            const unsigned char* propertyPtr = vertexBase + vertexOffsets[propertyIndex];
            const unsigned char* propertyEnd = propertyPtr + PlyScalarBinarySize_( property.valueType );
            double value = 0.0;
            if ( !ReadPlyScalarFromMemoryAsDouble_( propertyPtr, propertyEnd, property.valueType, value ) )
            {
                error = "Terra PLY 顶点属性读取失败: " + plyPath.string();
                return TerraFastParseResult::Failed;
            }

            if ( property.name == "x" )
                position.x = value;
            else if ( property.name == "y" )
                position.y = value;
            else if ( property.name == "z" )
                position.z = value;
            else if ( property.name == "nx" )
            {
                normal.x = float( value );
                hasInputNormal[i] = true;
            }
            else if ( property.name == "ny" )
            {
                normal.y = float( value );
                hasInputNormal[i] = true;
            }
            else if ( property.name == "nz" )
            {
                normal.z = float( value );
                hasInputNormal[i] = true;
            }
            else if ( IsColorProperty_( property.name ) )
            {
                const float normalized = NormalizePlyColor_( value );
                if ( property.name == "red" || property.name == "r" || property.name == "diffuse_red" )
                    color.r = normalized;
                else if ( property.name == "green" || property.name == "g" || property.name == "diffuse_green" )
                    color.g = normalized;
                else if ( property.name == "blue" || property.name == "b" || property.name == "diffuse_blue" )
                    color.b = normalized;
                else if ( property.name == "alpha" || property.name == "a" )
                    color.a = normalized;
                hasInputColor[i] = true;
            }
        }

        positions[i] = glm::vec3( position );
        inputNormals[i] = normal;
        inputColors[i] = color;
        minD = glm::min( minD, glm::dvec3( positions[i] ) );
        maxD = glm::max( maxD, glm::dvec3( positions[i] ) );
    }

    object = {};
    object.kind = texturedMode ? DataKind::TexturedMesh : DataKind::Mesh;
    object.name = plyPath.parent_path().filename().string();
    object.sourcePath = plyPath.parent_path();
    object.sourceCenterD = ( minD + maxD ) * 0.5;
    object.rawVertexCount = vertexCount;
    object.rawFaceCount = faceCount;
    if ( texturedMode )
    {
        object.texturedSubmeshes.resize( textureFiles.size() );
        for ( std::size_t i = 0; i < textureFiles.size(); ++i )
            object.texturedSubmeshes[i].texturePath = plyPath.parent_path() / textureFiles[i];
    }

    std::vector<glm::vec3> localPositions( vertexCount );
    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        localPositions[i] = glm::vec3( glm::dvec3( positions[i] ) - object.sourceCenterD );
        object.localBounds.include( localPositions[i] );
    }

    TerraFaceScratch faceScratch;
    faceScratch.indices.reserve( 8u );
    faceScratch.uvs.reserve( 8u );
    faceScratch.uvScalars.reserve( 16u );
    std::vector<glm::vec3> accumulatedNormals( vertexCount, glm::vec3( 0.0f ) );
    const auto accumulateFaceNormal = [&]( const TerraFaceRecord& face )
    {
        AccumulateTerraFaceNormal_( face, localPositions, accumulatedNormals );
    };
    const auto resolvedNormalFor = [&]( uint32_t idx ) -> glm::vec3
    {
        return ResolveTerraVertexNormal_( idx, accumulatedNormals, inputNormals, hasInputNormal );
    };

    const unsigned char* faceBegin = dataBegin + vertexBytes;

    if ( texturedMode )
    {
        std::vector<std::size_t> trianglesPerTexture( object.texturedSubmeshes.size(), 0u );
        const auto accumulateTexturedFace = [&]( const TerraFaceRecord& face )
        {
            accumulateFaceNormal( face );
            ++trianglesPerTexture[std::size_t( face.textureIndex )];
        };
        if ( !ForEachTerraTriangleMemory_(
                faceBegin,
                dataEnd,
                plyPath,
                faceProperties,
                vertexCount,
                faceCount,
                true,
                object.texturedSubmeshes.size(),
                faceScratch,
                accumulateTexturedFace,
                error ) )
            return TerraFastParseResult::Failed;

        for ( std::size_t i = 0; i < object.texturedSubmeshes.size(); ++i )
        {
            auto& mesh = object.texturedSubmeshes[i].mesh;
            const std::size_t vertexCapacity = trianglesPerTexture[i] * 3u;
            mesh.vertices.reserve( vertexCapacity );
            mesh.indices.reserve( vertexCapacity );
        }

        const auto emitTexturedFace = [&]( const TerraFaceRecord& face )
        {
            TexturedSubmesh& submesh = object.texturedSubmeshes[std::size_t( face.textureIndex )];
            const uint32_t baseIndex = uint32_t( submesh.mesh.vertices.size() );
            for ( int i = 0; i < 3; ++i )
            {
                const uint32_t idx = face.indices[std::size_t( i )];
                submesh.mesh.vertices.push_back( TexturedVertex{
                    .position = localPositions[idx],
                    .normal = resolvedNormalFor( idx ),
                    .uv = face.uvs[std::size_t( i )]
                } );
                submesh.mesh.indices.push_back( baseIndex + uint32_t( i ) );
                submesh.bounds.include( localPositions[idx] );
            }
        };
        if ( !ForEachTerraTriangleMemory_(
                faceBegin,
                dataEnd,
                plyPath,
                faceProperties,
                vertexCount,
                faceCount,
                true,
                object.texturedSubmeshes.size(),
                faceScratch,
                emitTexturedFace,
                error ) )
            return TerraFastParseResult::Failed;

        return FinalizeTexturedTerraObject_( object ) ? TerraFastParseResult::Parsed : TerraFastParseResult::Failed;
    }

    object.indices.reserve( faceCount * 3u );
    const auto emitColoredFace = [&]( const TerraFaceRecord& face )
    {
        accumulateFaceNormal( face );
        object.indices.push_back( face.indices[0] );
        object.indices.push_back( face.indices[1] );
        object.indices.push_back( face.indices[2] );
    };
    if ( !ForEachTerraTriangleMemory_(
            faceBegin,
            dataEnd,
            plyPath,
            faceProperties,
            vertexCount,
            faceCount,
            false,
            0u,
            faceScratch,
            emitColoredFace,
            error ) )
        return TerraFastParseResult::Failed;

    object.vertices.resize( vertexCount );
    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        object.vertices[i] = Vertex{
            .position = localPositions[i],
            .normal = resolvedNormalFor( uint32_t( i ) ),
            .color = hasInputColor[i] ? inputColors[i] : glm::vec4( 0.72f, 0.76f, 0.80f, 1.0f )
        };
    }
    if ( object.vertices.empty() || object.indices.empty() )
    {
        error = "Terra PLY 中未找到可显示三角面: " + plyPath.string();
        return TerraFastParseResult::Failed;
    }

    BuildMeshAcceleration( object );
    object.bounds = object.localBounds;
    return TerraFastParseResult::Parsed;
}

bool ParseTerraPlyBlock_( const std::filesystem::path& plyPath, SceneObject& object, std::string& error )
{
    std::ifstream in( plyPath, std::ios::binary );
    if ( !in )
    {
        error = "无法打开 PLY 文件: " + plyPath.string();
        return false;
    }

    std::vector<std::string> textureFiles;
    std::vector<PlyPropertyDef> vertexProperties;
    std::vector<PlyPropertyDef> faceProperties;
    std::size_t vertexCount = 0;
    std::size_t faceCount = 0;
    bool binaryLittleEndian = false;
    enum class HeaderElement
    {
        None,
        Vertex,
        Face,
        Other
    };
    HeaderElement currentElement = HeaderElement::None;
    std::string line;
    while ( std::getline( in, line ) )
    {
        if ( line.rfind( "comment TextureFile ", 0 ) == 0 )
        {
            textureFiles.push_back( line.substr( std::strlen( "comment TextureFile " ) ) );
        }
        else if ( line.rfind( "format ", 0 ) == 0 )
        {
            binaryLittleEndian = line.find( "binary_little_endian" ) != std::string::npos;
        }
        else if ( line.rfind( "element vertex ", 0 ) == 0 )
        {
            vertexCount = std::stoull( line.substr( std::strlen( "element vertex " ) ) );
            currentElement = HeaderElement::Vertex;
        }
        else if ( line.rfind( "element face ", 0 ) == 0 )
        {
            faceCount = std::stoull( line.substr( std::strlen( "element face " ) ) );
            currentElement = HeaderElement::Face;
        }
        else if ( line.rfind( "element ", 0 ) == 0 )
        {
            currentElement = HeaderElement::Other;
        }
        else if ( line.rfind( "property ", 0 ) == 0 )
        {
            std::istringstream propertyStream( line );
            std::string keyword;
            propertyStream >> keyword;

            PlyPropertyDef property;
            std::string token;
            propertyStream >> token;
            if ( token == "list" )
            {
                std::string countTypeName;
                std::string valueTypeName;
                propertyStream >> countTypeName >> valueTypeName >> property.name;
                property.isList = true;
                property.countType = ParsePlyScalarType_( countTypeName );
                property.valueType = ParsePlyScalarType_( valueTypeName );
            }
            else
            {
                property.valueType = ParsePlyScalarType_( token );
                propertyStream >> property.name;
            }

            if ( property.name.empty() )
                continue;
            if ( currentElement == HeaderElement::Vertex )
                vertexProperties.push_back( property );
            else if ( currentElement == HeaderElement::Face )
                faceProperties.push_back( property );
        }
        else if ( line == "end_header" )
            break;
    }

    if ( !binaryLittleEndian )
    {
        error = "当前仅支持 binary_little_endian 的 Terra PLY: " + plyPath.string();
        return false;
    }

    if ( vertexCount == 0 || faceCount == 0 )
    {
        error = "Terra PLY 缺少顶点或面数据: " + plyPath.string();
        return false;
    }

    const bool hasTexcoordProperty = std::any_of( faceProperties.begin(), faceProperties.end(), []( const PlyPropertyDef& property )
    {
        return property.isList && property.name == "texcoord";
    } );
    const bool hasTextureIndexProperty = std::any_of( faceProperties.begin(), faceProperties.end(), []( const PlyPropertyDef& property )
    {
        return !property.isList && property.name == "texnumber";
    } );
    const bool textureFilesAvailable = !textureFiles.empty() && std::all_of( textureFiles.begin(), textureFiles.end(), [&]( const std::string& textureFile )
    {
        return std::filesystem::exists( plyPath.parent_path() / textureFile );
    } );
    const bool texturedMode = textureFilesAvailable && hasTexcoordProperty && hasTextureIndexProperty;
    const std::streampos dataOffset = in.tellg();

    auto fastResult = TryParseTerraPlyBlockFast_(
        in,
        dataOffset,
        plyPath,
        textureFiles,
        vertexProperties,
        faceProperties,
        vertexCount,
        faceCount,
        texturedMode,
        object,
        error );
    if ( fastResult == TerraFastParseResult::Parsed )
        return true;
    if ( fastResult == TerraFastParseResult::Failed )
        return false;

    in.clear();
    in.seekg( dataOffset );
    if ( !in )
    {
        error = "Terra PLY 数据区定位失败: " + plyPath.string();
        return false;
    }
    std::vector<glm::vec3> positions( vertexCount );
    std::vector<glm::vec3> inputNormals( vertexCount, glm::vec3( 0.0f ) );
    std::vector<glm::vec4> inputColors( vertexCount, glm::vec4( 0.72f, 0.76f, 0.80f, 1.0f ) );
    std::vector<bool> hasInputNormal( vertexCount, false );
    std::vector<bool> hasInputColor( vertexCount, false );
    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );
    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        glm::dvec3 position( 0.0 );
        glm::vec3 normal( 0.0f, 0.0f, 1.0f );
        glm::vec4 color = inputColors[i];
        for ( const auto& property : vertexProperties )
        {
            if ( property.isList )
            {
                std::int64_t itemCount = 0;
                if ( !ReadPlyScalarAsInt64_( in, property.countType, itemCount ) )
                {
                    error = "Terra PLY 顶点列表属性读取失败: " + plyPath.string();
                    return false;
                }
                itemCount = std::max<std::int64_t>( itemCount, 0 );
                for ( std::int64_t item = 0; item < itemCount; ++item )
                {
                    double ignoredValue = 0.0;
                    if ( !ReadPlyScalarAsDouble_( in, property.valueType, ignoredValue ) )
                    {
                        error = "Terra PLY 顶点列表数据读取失败: " + plyPath.string();
                        return false;
                    }
                }
                continue;
            }

            double value = 0.0;
            if ( !ReadPlyScalarAsDouble_( in, property.valueType, value ) )
            {
                error = "Terra PLY 顶点属性读取失败: " + plyPath.string();
                return false;
            }

            if ( property.name == "x" )
                position.x = value;
            else if ( property.name == "y" )
                position.y = value;
            else if ( property.name == "z" )
                position.z = value;
            else if ( property.name == "nx" )
            {
                normal.x = float( value );
                hasInputNormal[i] = true;
            }
            else if ( property.name == "ny" )
            {
                normal.y = float( value );
                hasInputNormal[i] = true;
            }
            else if ( property.name == "nz" )
            {
                normal.z = float( value );
                hasInputNormal[i] = true;
            }
            else if ( IsColorProperty_( property.name ) )
            {
                const float normalized = NormalizePlyColor_( value );
                if ( property.name == "red" || property.name == "r" || property.name == "diffuse_red" )
                    color.r = normalized;
                else if ( property.name == "green" || property.name == "g" || property.name == "diffuse_green" )
                    color.g = normalized;
                else if ( property.name == "blue" || property.name == "b" || property.name == "diffuse_blue" )
                    color.b = normalized;
                else if ( property.name == "alpha" || property.name == "a" )
                    color.a = normalized;
                hasInputColor[i] = true;
            }
        }

        positions[i] = glm::vec3( position );
        inputNormals[i] = normal;
        inputColors[i] = color;
        minD = glm::min( minD, glm::dvec3( positions[i] ) );
        maxD = glm::max( maxD, glm::dvec3( positions[i] ) );
    }

    object = {};
    object.kind = texturedMode ? DataKind::TexturedMesh : DataKind::Mesh;
    object.name = plyPath.parent_path().filename().string();
    object.sourcePath = plyPath.parent_path();
    object.sourceCenterD = ( minD + maxD ) * 0.5;
    object.rawVertexCount = vertexCount;
    object.rawFaceCount = faceCount;
    if ( texturedMode )
    {
        object.texturedSubmeshes.resize( textureFiles.size() );
        for ( std::size_t i = 0; i < textureFiles.size(); ++i )
            object.texturedSubmeshes[i].texturePath = plyPath.parent_path() / textureFiles[i];
    }

    std::vector<glm::vec3> localPositions( vertexCount );
    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        localPositions[i] = glm::vec3( glm::dvec3( positions[i] ) - object.sourceCenterD );
        object.localBounds.include( localPositions[i] );
    }

    const std::streampos faceDataOffset = in.tellg();

    TerraFaceScratch faceScratch;
    faceScratch.indices.reserve( 8u );
    faceScratch.uvs.reserve( 8u );
    faceScratch.uvScalars.reserve( 16u );

    std::vector<glm::vec3> accumulatedNormals( vertexCount, glm::vec3( 0.0f ) );
    const auto accumulateFaceNormal = [&]( const TerraFaceRecord& face )
    {
        AccumulateTerraFaceNormal_( face, localPositions, accumulatedNormals );
    };
    const auto resolvedNormalFor = [&]( uint32_t idx ) -> glm::vec3
    {
        return ResolveTerraVertexNormal_( idx, accumulatedNormals, inputNormals, hasInputNormal );
    };

    if ( texturedMode )
    {
        std::vector<std::size_t> trianglesPerTexture( object.texturedSubmeshes.size(), 0u );
        const auto accumulateTexturedFace = [&]( const TerraFaceRecord& face )
        {
            accumulateFaceNormal( face );
            ++trianglesPerTexture[std::size_t( face.textureIndex )];
        };
        if ( !ForEachTerraTriangle_(
                in,
                plyPath,
                faceProperties,
                vertexCount,
                faceCount,
                true,
                object.texturedSubmeshes.size(),
                faceScratch,
                accumulateTexturedFace,
                error ) )
            return false;

        for ( std::size_t i = 0; i < object.texturedSubmeshes.size(); ++i )
        {
            auto& mesh = object.texturedSubmeshes[i].mesh;
            const std::size_t vertexCapacity = trianglesPerTexture[i] * 3u;
            mesh.vertices.reserve( vertexCapacity );
            mesh.indices.reserve( vertexCapacity );
        }

        in.clear();
        in.seekg( faceDataOffset );
        if ( !in )
        {
            error = "Terra PLY 面数据重定位失败: " + plyPath.string();
            return false;
        }

        const auto emitTexturedFace = [&]( const TerraFaceRecord& face )
        {
            TexturedSubmesh& submesh = object.texturedSubmeshes[std::size_t( face.textureIndex )];
            const uint32_t baseIndex = uint32_t( submesh.mesh.vertices.size() );
            for ( int i = 0; i < 3; ++i )
            {
                const uint32_t idx = face.indices[std::size_t( i )];
                submesh.mesh.vertices.push_back( TexturedVertex{
                    .position = localPositions[idx],
                    .normal = resolvedNormalFor( idx ),
                    .uv = face.uvs[std::size_t( i )]
                } );
                submesh.mesh.indices.push_back( baseIndex + uint32_t( i ) );
                submesh.bounds.include( localPositions[idx] );
            }
        };
        if ( !ForEachTerraTriangle_(
                in,
                plyPath,
                faceProperties,
                vertexCount,
                faceCount,
                true,
                object.texturedSubmeshes.size(),
                faceScratch,
                emitTexturedFace,
                error ) )
            return false;

        return FinalizeTexturedTerraObject_( object );
    }

    object.indices.reserve( faceCount * 3u );
    const auto emitColoredFace = [&]( const TerraFaceRecord& face )
    {
        accumulateFaceNormal( face );
        object.indices.push_back( face.indices[0] );
        object.indices.push_back( face.indices[1] );
        object.indices.push_back( face.indices[2] );
    };
    if ( !ForEachTerraTriangle_(
            in,
            plyPath,
            faceProperties,
            vertexCount,
            faceCount,
            false,
            0u,
            faceScratch,
            emitColoredFace,
            error ) )
        return false;

    object.vertices.resize( vertexCount );
    for ( std::size_t i = 0; i < vertexCount; ++i )
    {
        object.vertices[i] = Vertex{
            .position = localPositions[i],
            .normal = resolvedNormalFor( uint32_t( i ) ),
            .color = hasInputColor[i] ? inputColors[i] : glm::vec4( 0.72f, 0.76f, 0.80f, 1.0f )
        };
    }
    if ( object.vertices.empty() || object.indices.empty() )
    {
        error = "Terra PLY 中未找到可显示三角面: " + plyPath.string();
        return false;
    }

    BuildMeshAcceleration( object );
    object.bounds = object.localBounds;
    return true;
}

} // namespace

bool IsTerraPlyDirectory( const std::filesystem::path& path )
{
    if ( !std::filesystem::is_directory( path ) )
        return false;
    if ( !std::filesystem::exists( path / "metadata.xml" ) )
        return false;
    for ( const auto& entry : std::filesystem::directory_iterator( path ) )
    {
        if ( !entry.is_directory() )
            continue;
        const auto blockName = entry.path().filename().string();
        if ( blockName.rfind( "Block", 0 ) != 0 )
            continue;
        if ( std::filesystem::exists( entry.path() / ( blockName + ".ply" ) ) )
            return true;
    }
    return false;
}

bool LoadTerraPlyDirectory( const std::filesystem::path& path, std::vector<SceneObject>& objects, std::string& error, const LoadProgressCallback& progress )
{
    objects.clear();
    std::vector<std::filesystem::path> blockPaths;
    for ( const auto& entry : std::filesystem::directory_iterator( path ) )
    {
        if ( !entry.is_directory() )
            continue;
        const auto blockName = entry.path().filename().string();
        const auto plyPath = entry.path() / ( blockName + ".ply" );
        if ( std::filesystem::exists( plyPath ) )
            blockPaths.push_back( plyPath );
    }
    std::sort( blockPaths.begin(), blockPaths.end(), []( const std::filesystem::path& a, const std::filesystem::path& b )
    {
        const std::string aName = a.parent_path().filename().string();
        const std::string bName = b.parent_path().filename().string();
        const auto aIndex = ParseTrailingUnsigned_( aName );
        const auto bIndex = ParseTrailingUnsigned_( bName );
        if ( aIndex.has_value() && bIndex.has_value() && *aIndex != *bIndex )
            return *aIndex < *bIndex;
        if ( aIndex.has_value() != bIndex.has_value() )
            return aIndex.has_value();
        return aName < bName;
    } );

    if ( blockPaths.empty() )
    {
        error = "未找到 Terra Block PLY 文件: " + path.string();
        return false;
    }

    const float count = std::max<float>( 1.0f, float( blockPaths.size() ) );
    for ( std::size_t i = 0; i < blockPaths.size(); ++i )
    {
        if ( progress && !progress( float( i ) / count ) )
        {
            error = "Loading canceled";
            return false;
        }

        SceneObject object;
        std::string blockError;
        if ( !ParseTerraPlyBlock_( blockPaths[i], object, blockError ) )
        {
            error = blockError;
            return false;
        }
        objects.push_back( std::move( object ) );
    }

    if ( progress && !progress( 1.0f ) )
    {
        error = "Loading canceled";
        return false;
    }

    return true;
}

} // namespace ms
