#include "ms/SceneLoaders.h"

#include "ms/DesktopSupport.h"

#define TINYOBJLOADER_IMPLEMENTATION
#include <tiny_obj_loader.h>
#include <laszip/laszip_api.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <string_view>
#include <vector>

namespace ms
{

namespace
{

constexpr std::size_t kPointChunkSize = 262144;
constexpr int kPointSpatialGridResolution = 16;

struct LaszipRuntime
{
    LaszipRuntime()
        : loaded( laszip_load_dll() == 0 )
    {
    }

    ~LaszipRuntime()
    {
        if ( loaded )
            laszip_unload_dll();
    }

    bool loaded{ false };
};

const LaszipRuntime& GetLaszipRuntime_()
{
    static const LaszipRuntime runtime;
    return runtime;
}

struct ObjVertexKey
{
    int vertexIndex{ -1 };
    int normalIndex{ -1 };

    bool operator ==( const ObjVertexKey& other ) const
    {
        return vertexIndex == other.vertexIndex && normalIndex == other.normalIndex;
    }
};

struct ObjVertexKeyHash
{
    std::size_t operator()( const ObjVertexKey& key ) const noexcept
    {
        const std::uint64_t a = std::uint32_t( key.vertexIndex + 1 );
        const std::uint64_t b = std::uint32_t( key.normalIndex + 1 );
        return std::size_t( ( a << 32 ) ^ b );
    }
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

struct PlyProperty
{
    std::string name;
    PlyScalarType type{ PlyScalarType::Unknown };
    std::size_t offset{ 0 };
};

struct PlyHeader
{
    bool binaryLittleEndian{ false };
    std::uint64_t vertexCount{ 0 };
    std::vector<PlyProperty> vertexProperties;
    std::size_t vertexStride{ 0 };
    std::streamoff dataOffset{ 0 };
};

enum class PcdDataEncoding
{
    Ascii,
    Binary,
    BinaryCompressed,
    Unknown
};

struct PcdField
{
    std::string name;
    std::size_t size{ 0 };
    char type{ 'F' };
    std::size_t count{ 1 };
    std::size_t binaryOffset{ 0 };
    std::size_t asciiColumn{ 0 };
};

struct PcdHeader
{
    std::vector<PcdField> fields;
    std::uint64_t width{ 0 };
    std::uint64_t height{ 1 };
    std::uint64_t points{ 0 };
    std::size_t pointStride{ 0 };
    std::streamoff dataOffset{ 0 };
    PcdDataEncoding encoding{ PcdDataEncoding::Unknown };
};

int SpatialBucketIndex_( const glm::vec3& localPosition, const Bounds& bounds )
{
    const glm::vec3 size = bounds.size();
    auto axisBucket = [&]( float value, float minValue, float extent ) -> int
    {
        if ( extent <= 1e-6f )
            return 0;
        const float normalized = std::clamp( ( value - minValue ) / extent, 0.0f, 0.999999f );
        return std::clamp( int( normalized * float( kPointSpatialGridResolution ) ), 0, kPointSpatialGridResolution - 1 );
    };

    const int ix = axisBucket( localPosition.x, bounds.min.x, size.x );
    const int iy = axisBucket( localPosition.y, bounds.min.y, size.y );
    const int iz = axisBucket( localPosition.z, bounds.min.z, size.z );
    return ix + iy * kPointSpatialGridResolution + iz * kPointSpatialGridResolution * kPointSpatialGridResolution;
}



void InitPointCloudObject_( const std::filesystem::path& path, SceneObject& object, const glm::dvec3& minD, const glm::dvec3& maxD )
{
    object = {};
    object.kind = DataKind::PointCloud;
    object.name = path.stem().string();
    object.sourcePath = path;
    object.sourceCenterD = ( minD + maxD ) * 0.5;
    object.localBounds.min = glm::vec3( minD - object.sourceCenterD );
    object.localBounds.max = glm::vec3( maxD - object.sourceCenterD );
    object.localBounds.valid = true;
    object.bounds = object.localBounds;
}

void BuildPointCloudChunks_( SceneObject& object, const std::vector<std::size_t>& bucketCounts, const std::vector<std::size_t>& bucketOffsets )
{
    object.rawPointCount = object.pointPositions.size();
    object.rawVertexCount = object.pointPositions.size();
    object.pointChunks.clear();

    for ( std::size_t bucket = 0; bucket < bucketCounts.size(); ++bucket )
    {
        const std::size_t bucketBegin = bucketOffsets[bucket];
        const std::size_t bucketEnd = bucketBegin + bucketCounts[bucket];
        if ( bucketBegin >= bucketEnd )
            continue;

        for ( std::size_t chunkBegin = bucketBegin; chunkBegin < bucketEnd; chunkBegin += kPointChunkSize )
        {
            PointChunk currentChunk;
            currentChunk.begin = chunkBegin;
            currentChunk.end = std::min( chunkBegin + kPointChunkSize, bucketEnd );
            currentChunk.bounds = {};
            for ( std::size_t i = currentChunk.begin; i < currentChunk.end; ++i )
                currentChunk.bounds.include( object.pointPositions[i] );
            object.pointChunks.push_back( currentChunk );
        }
    }
}

PlyScalarType ParsePlyScalarType_( const std::string& rawType )
{
    const std::string type = ToLowerCopy( rawType );
    if ( type == "char" || type == "int8" )
        return PlyScalarType::Int8;
    if ( type == "uchar" || type == "uint8" || type == "uchar8" )
        return PlyScalarType::UInt8;
    if ( type == "short" || type == "int16" )
        return PlyScalarType::Int16;
    if ( type == "ushort" || type == "uint16" )
        return PlyScalarType::UInt16;
    if ( type == "int" || type == "int32" )
        return PlyScalarType::Int32;
    if ( type == "uint" || type == "uint32" )
        return PlyScalarType::UInt32;
    if ( type == "float" || type == "float32" )
        return PlyScalarType::Float32;
    if ( type == "double" || type == "float64" )
        return PlyScalarType::Float64;
    return PlyScalarType::Unknown;
}

std::size_t PlyScalarSize_( PlyScalarType type )
{
    switch ( type )
    {
    case PlyScalarType::Int8:
    case PlyScalarType::UInt8:
        return 1;
    case PlyScalarType::Int16:
    case PlyScalarType::UInt16:
        return 2;
    case PlyScalarType::Int32:
    case PlyScalarType::UInt32:
    case PlyScalarType::Float32:
        return 4;
    case PlyScalarType::Float64:
        return 8;
    default:
        return 0;
    }
}

bool ReadPlyHeader_( std::ifstream& in, PlyHeader& header, std::string& error )
{
    header = {};
    std::string line;
    if ( !std::getline( in, line ) )
    {
        error = "不是有效的 PLY 文件";
        return false;
    }
    if ( !line.empty() && line.back() == '\r' )
        line.pop_back();
    if ( line != "ply" )
    {
        error = "不是有效的 PLY 文件";
        return false;
    }

    std::string currentElement;
    while ( std::getline( in, line ) )
    {
        if ( !line.empty() && line.back() == '\r' )
            line.pop_back();

        std::istringstream iss( line );
        std::string keyword;
        iss >> keyword;
        if ( keyword.empty() || keyword == "comment" || keyword == "obj_info" )
            continue;
        if ( keyword == "end_header" )
        {
            header.dataOffset = in.tellg();
            break;
        }
        if ( keyword == "format" )
        {
            std::string format;
            iss >> format;
            header.binaryLittleEndian = format == "binary_little_endian";
            if ( !header.binaryLittleEndian )
            {
                error = "当前仅支持 binary_little_endian PLY";
                return false;
            }
            continue;
        }
        if ( keyword == "element" )
        {
            std::uint64_t count = 0;
            iss >> currentElement >> count;
            if ( currentElement == "vertex" )
                header.vertexCount = count;
            continue;
        }
        if ( keyword == "property" && currentElement == "vertex" )
        {
            std::string typeOrList;
            iss >> typeOrList;
            if ( typeOrList == "list" )
            {
                error = "当前不支持 vertex 中包含 list property 的 PLY";
                return false;
            }

            std::string name;
            iss >> name;
            const PlyScalarType type = ParsePlyScalarType_( typeOrList );
            const std::size_t size = PlyScalarSize_( type );
            if ( name.empty() || type == PlyScalarType::Unknown || size == 0 )
            {
                error = "PLY vertex 属性类型不支持: " + line;
                return false;
            }

            header.vertexProperties.push_back( PlyProperty{ ToLowerCopy( name ), type, header.vertexStride } );
            header.vertexStride += size;
        }
    }

    if ( header.dataOffset <= 0 )
    {
        error = "PLY 头部缺少 end_header";
        return false;
    }
    if ( header.vertexCount == 0 )
    {
        error = "PLY 点数为 0";
        return false;
    }
    if ( header.vertexStride == 0 )
    {
        error = "PLY 缺少 vertex 属性";
        return false;
    }
    return true;
}

const PlyProperty* FindPlyProperty_( const PlyHeader& header, std::initializer_list<const char*> names )
{
    for ( const char* name : names )
    {
        for ( const auto& property : header.vertexProperties )
        {
            if ( property.name == name )
                return &property;
        }
    }
    return nullptr;
}

bool PlyUsesPackedFloatXyz_( const PlyHeader& header, const PlyProperty& x, const PlyProperty& y, const PlyProperty& z )
{
    return header.vertexStride >= 12u &&
        x.type == PlyScalarType::Float32 &&
        y.type == PlyScalarType::Float32 &&
        z.type == PlyScalarType::Float32 &&
        x.offset == 0u &&
        y.offset == 4u &&
        z.offset == 8u;
}

bool ValidatePlyVertexDataSize_( const std::filesystem::path& path, const PlyHeader& header, std::string& error )
{
    const std::uint64_t headerBytes = static_cast<std::uint64_t>( header.dataOffset );
    if ( header.vertexStride > 0u &&
         header.vertexCount > ( std::numeric_limits<std::uint64_t>::max() - headerBytes ) / header.vertexStride )
    {
        error = "PLY vertex 数据区大小溢出: " + path.string();
        return false;
    }

    std::error_code ec;
    const std::uintmax_t actualBytes = std::filesystem::file_size( path, ec );
    if ( ec )
        return true;

    const std::uint64_t expectedMinBytes = headerBytes + header.vertexCount * header.vertexStride;
    if ( actualBytes < std::uintmax_t( expectedMinBytes ) )
    {
        error = "PLY 文件长度不足，vertex 数据区不完整: " + path.string();
        return false;
    }
    return true;
}

double ReadPlyScalarAsDouble_( const char* record, const PlyProperty& property )
{
    const char* ptr = record + std::ptrdiff_t( property.offset );
    switch ( property.type )
    {
    case PlyScalarType::Int8:
    {
        int8_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::UInt8:
    {
        uint8_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::Int16:
    {
        int16_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::UInt16:
    {
        uint16_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::Int32:
    {
        int32_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::UInt32:
    {
        uint32_t value = 0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::Float32:
    {
        float value = 0.0f;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    case PlyScalarType::Float64:
    {
        double value = 0.0;
        std::memcpy( &value, ptr, sizeof( value ) );
        return value;
    }
    default:
        return std::numeric_limits<double>::quiet_NaN();
    }
}

uint8_t ReadPlyColorChannel_( const char* record, const PlyProperty& property )
{
    const double value = ReadPlyScalarAsDouble_( record, property );
    if ( !std::isfinite( value ) )
        return 255;
    if ( property.type == PlyScalarType::Float32 || property.type == PlyScalarType::Float64 )
        return uint8_t( std::clamp( value <= 1.0 ? value : value / 255.0, 0.0, 1.0 ) * 255.0 );
    const double denom = property.type == PlyScalarType::UInt16 || property.type == PlyScalarType::Int16 ? 65535.0 : 255.0;
    return uint8_t( std::clamp( value / denom, 0.0, 1.0 ) * 255.0 );
}

const PcdField* FindPcdField_( const PcdHeader& header, std::initializer_list<const char*> names )
{
    for ( const char* name : names )
    {
        for ( const auto& field : header.fields )
        {
            if ( field.name == name )
                return &field;
        }
    }
    return nullptr;
}

bool ParsePcdHeader_( std::ifstream& in, PcdHeader& header, std::string& error )
{
    header = {};
    std::vector<std::string> fieldNames;
    std::vector<std::size_t> sizes;
    std::vector<char> types;
    std::vector<std::size_t> counts;
    bool dataFound = false;

    std::string line;
    while ( std::getline( in, line ) )
    {
        if ( !line.empty() && line.back() == '\r' )
            line.pop_back();
        if ( line.empty() || line[0] == '#' )
            continue;

        std::istringstream iss( line );
        std::string keyword;
        iss >> keyword;
        keyword = ToLowerCopy( keyword );
        if ( keyword == "version" )
            continue;
        if ( keyword == "fields" )
        {
            std::string name;
            while ( iss >> name )
                fieldNames.push_back( ToLowerCopy( name ) );
        }
        else if ( keyword == "size" )
        {
            std::size_t size = 0;
            while ( iss >> size )
                sizes.push_back( size );
        }
        else if ( keyword == "type" )
        {
            char type = '\0';
            while ( iss >> type )
                types.push_back( char( std::toupper( static_cast<unsigned char>( type ) ) ) );
        }
        else if ( keyword == "count" )
        {
            std::size_t count = 0;
            while ( iss >> count )
                counts.push_back( std::max<std::size_t>( count, 1u ) );
        }
        else if ( keyword == "width" )
        {
            iss >> header.width;
        }
        else if ( keyword == "height" )
        {
            iss >> header.height;
        }
        else if ( keyword == "points" )
        {
            iss >> header.points;
        }
        else if ( keyword == "data" )
        {
            std::string encoding;
            iss >> encoding;
            encoding = ToLowerCopy( encoding );
            if ( encoding == "ascii" )
                header.encoding = PcdDataEncoding::Ascii;
            else if ( encoding == "binary" )
                header.encoding = PcdDataEncoding::Binary;
            else if ( encoding == "binary_compressed" )
                header.encoding = PcdDataEncoding::BinaryCompressed;
            else
                header.encoding = PcdDataEncoding::Unknown;
            header.dataOffset = in.tellg();
            dataFound = true;
            break;
        }
    }

    if ( !dataFound || header.dataOffset <= 0 )
    {
        error = "PCD 头部缺少 DATA 行";
        return false;
    }
    if ( header.encoding == PcdDataEncoding::BinaryCompressed )
    {
        error = "当前不支持 binary_compressed PCD";
        return false;
    }
    if ( header.encoding == PcdDataEncoding::Unknown )
    {
        error = "PCD DATA 类型不支持";
        return false;
    }
    if ( fieldNames.empty() )
    {
        error = "PCD 头部缺少 FIELDS";
        return false;
    }

    if ( sizes.empty() )
        sizes.assign( fieldNames.size(), 4u );
    if ( types.empty() )
        types.assign( fieldNames.size(), 'F' );
    if ( counts.empty() )
        counts.assign( fieldNames.size(), 1u );
    if ( sizes.size() != fieldNames.size() || types.size() != fieldNames.size() || counts.size() != fieldNames.size() )
    {
        error = "PCD FIELDS/SIZE/TYPE/COUNT 数量不一致";
        return false;
    }

    if ( header.points == 0 )
    {
        const std::uint64_t height = std::max<std::uint64_t>( header.height, 1u );
        if ( header.width > 0 && header.width > std::numeric_limits<std::uint64_t>::max() / height )
        {
            error = "PCD WIDTH/HEIGHT 点数溢出";
            return false;
        }
        header.points = header.width * height;
    }
    if ( header.points == 0 )
    {
        error = "PCD 点数为 0";
        return false;
    }

    std::size_t binaryOffset = 0;
    std::size_t asciiColumn = 0;
    header.fields.reserve( fieldNames.size() );
    for ( std::size_t i = 0; i < fieldNames.size(); ++i )
    {
        const char type = types[i];
        const std::size_t size = sizes[i];
        const std::size_t count = counts[i];
        if ( size == 0 || count == 0 || ( type != 'F' && type != 'I' && type != 'U' ) )
        {
            error = "PCD 字段类型不支持: " + fieldNames[i];
            return false;
        }
        header.fields.push_back( PcdField{ fieldNames[i], size, type, count, binaryOffset, asciiColumn } );
        binaryOffset += size * count;
        asciiColumn += count;
    }
    header.pointStride = binaryOffset;
    if ( header.pointStride == 0 )
    {
        error = "PCD 点记录长度为 0";
        return false;
    }
    return true;
}

bool ValidatePcdBinaryDataSize_( const std::filesystem::path& path, const PcdHeader& header, std::string& error )
{
    if ( header.encoding != PcdDataEncoding::Binary )
        return true;

    const std::uint64_t headerBytes = static_cast<std::uint64_t>( header.dataOffset );
    if ( header.pointStride > 0u &&
         header.points > ( std::numeric_limits<std::uint64_t>::max() - headerBytes ) / header.pointStride )
    {
        error = "PCD binary 数据区大小溢出: " + path.string();
        return false;
    }

    std::error_code ec;
    const std::uintmax_t actualBytes = std::filesystem::file_size( path, ec );
    if ( ec )
        return true;

    const std::uint64_t expectedMinBytes = headerBytes + header.points * header.pointStride;
    if ( actualBytes < std::uintmax_t( expectedMinBytes ) )
    {
        error = "PCD 文件长度不足，binary 数据区不完整: " + path.string();
        return false;
    }
    return true;
}

double ReadPcdBinaryScalar_( const char* record, const PcdField& field, std::size_t component = 0 )
{
    if ( component >= field.count )
        return std::numeric_limits<double>::quiet_NaN();

    const char* ptr = record + std::ptrdiff_t( field.binaryOffset + component * field.size );
    if ( field.type == 'F' )
    {
        if ( field.size == 4u )
        {
            float value = 0.0f;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 8u )
        {
            double value = 0.0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        return std::numeric_limits<double>::quiet_NaN();
    }
    if ( field.type == 'I' )
    {
        if ( field.size == 1u )
        {
            int8_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 2u )
        {
            int16_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 4u )
        {
            int32_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 8u )
        {
            int64_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return static_cast<double>( value );
        }
    }
    if ( field.type == 'U' )
    {
        if ( field.size == 1u )
        {
            uint8_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 2u )
        {
            uint16_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 4u )
        {
            uint32_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return value;
        }
        if ( field.size == 8u )
        {
            uint64_t value = 0;
            std::memcpy( &value, ptr, sizeof( value ) );
            return static_cast<double>( value );
        }
    }
    return std::numeric_limits<double>::quiet_NaN();
}

std::uint32_t ReadPcdPackedColorBits_( const char* record, const PcdField& field )
{
    if ( field.size != 4u )
        return 0x00ffffffu;

    std::uint32_t bits = 0;
    std::memcpy( &bits, record + std::ptrdiff_t( field.binaryOffset ), sizeof( bits ) );
    return bits;
}

std::uint8_t PcdColorChannelFromScalar_( double value )
{
    if ( !std::isfinite( value ) )
        return 255;
    if ( value <= 1.0 )
        return uint8_t( std::clamp( value, 0.0, 1.0 ) * 255.0 );
    const double denom = value > 255.0 ? 65535.0 : 255.0;
    return uint8_t( std::clamp( value / denom, 0.0, 1.0 ) * 255.0 );
}

std::optional<std::uint32_t> ParsePcdAsciiPackedColorBits_( const std::string& token )
{
    if ( token.empty() )
        return std::nullopt;

    char* end = nullptr;
    const unsigned long integerValue = std::strtoul( token.c_str(), &end, 10 );
    if ( end && *end == '\0' )
        return static_cast<std::uint32_t>( integerValue );

    char* floatEnd = nullptr;
    const float packedFloat = std::strtof( token.c_str(), &floatEnd );
    if ( !floatEnd || *floatEnd != '\0' || !std::isfinite( packedFloat ) )
        return std::nullopt;

    std::uint32_t bits = 0;
    std::memcpy( &bits, &packedFloat, sizeof( bits ) );
    return bits;
}

glm::u8vec4 ColorFromPackedBits_( std::uint32_t bits )
{
    return glm::u8vec4(
        uint8_t( ( bits >> 16 ) & 0xffu ),
        uint8_t( ( bits >> 8 ) & 0xffu ),
        uint8_t( bits & 0xffu ),
        uint8_t( ( bits >> 24 ) & 0xffu ) == 0 ? 255 : uint8_t( ( bits >> 24 ) & 0xffu ) );
}

} // namespace

bool LoadObjFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress )
{
    if ( progress && !progress( 0.0f ) )
    {
        error = "Loading canceled";
        return false;
    }

    tinyobj::ObjReader reader;
    tinyobj::ObjReaderConfig config;
    config.mtl_search_path = path.parent_path().string();
    config.triangulate = true;

    if ( !reader.ParseFromFile( path.string(), config ) )
    {
        error = reader.Error().empty() ? "OBJ 解析失败" : reader.Error();
        return false;
    }

    if ( progress && !progress( 0.35f ) )
    {
        error = "Loading canceled";
        return false;
    }

    if ( !reader.Warning().empty() )
        std::cerr << "[MineScene][OBJ] " << reader.Warning() << '\n';

    const auto& attrib = reader.GetAttrib();
    const auto& shapes = reader.GetShapes();

    object = {};
    object.kind = DataKind::Mesh;
    object.name = path.stem().string();
    object.sourcePath = path;
    constexpr glm::vec4 kDefaultMeshColor( 0.68f, 0.74f, 0.46f, 1.0f );
    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );
    std::unordered_map<ObjVertexKey, uint32_t, ObjVertexKeyHash> uniqueVertices;
    bool hasCompleteNormals = true;

    for ( const auto& shape : shapes )
    {
        for ( const auto& index : shape.mesh.indices )
        {
            if ( index.normal_index < 0 || ( std::size_t( index.normal_index ) * 3u + 2u ) >= attrib.normals.size() )
            {
                hasCompleteNormals = false;
                break;
            }
        }
        if ( !hasCompleteNormals )
            break;
    }

    for ( const auto& shape : shapes )
    {
        std::size_t indexOffset = 0;
        for ( const auto& faceVertexCount : shape.mesh.num_face_vertices )
        {
            if ( faceVertexCount != 3 )
            {
                indexOffset += std::size_t( faceVertexCount );
                continue;
            }

            std::array<uint32_t, 3> triIndices{};
            for ( int v = 0; v < 3; ++v )
            {
                const tinyobj::index_t index = shape.mesh.indices[indexOffset + std::size_t( v )];
                if ( index.vertex_index < 0 || ( std::size_t( index.vertex_index ) * 3u + 2u ) >= attrib.vertices.size() )
                {
                    error = "OBJ 顶点索引越界";
                    return false;
                }

                Vertex vertex;
                vertex.position = glm::vec3(
                    attrib.vertices[std::size_t( index.vertex_index ) * 3u + 0u],
                    attrib.vertices[std::size_t( index.vertex_index ) * 3u + 1u],
                    attrib.vertices[std::size_t( index.vertex_index ) * 3u + 2u] );
                vertex.color = kDefaultMeshColor;

                if ( index.normal_index >= 0 && ( std::size_t( index.normal_index ) * 3u + 2u ) < attrib.normals.size() )
                {
                    vertex.normal = glm::normalize( glm::vec3(
                        attrib.normals[std::size_t( index.normal_index ) * 3u + 0u],
                        attrib.normals[std::size_t( index.normal_index ) * 3u + 1u],
                        attrib.normals[std::size_t( index.normal_index ) * 3u + 2u] ) );
                }
                else
                {
                    vertex.normal = glm::vec3( 0.0f );
                }

                const ObjVertexKey key{
                    index.vertex_index,
                    hasCompleteNormals ? index.normal_index : -1
                };
                const auto [it, inserted] = uniqueVertices.try_emplace( key, uint32_t( object.vertices.size() ) );
                if ( inserted )
                    object.vertices.push_back( vertex );
                triIndices[std::size_t( v )] = it->second;

                minD = glm::min( minD, glm::dvec3( vertex.position ) );
                maxD = glm::max( maxD, glm::dvec3( vertex.position ) );
            }

            object.indices.insert( object.indices.end(), triIndices.begin(), triIndices.end() );
            object.rawFaceCount += 1;
            indexOffset += std::size_t( faceVertexCount );
        }
    }

    object.rawVertexCount = object.vertices.size();
    if ( object.vertices.empty() || object.indices.empty() )
    {
        error = "OBJ 中未找到可显示三角面";
        return false;
    }

    object.sourceCenterD = ( minD + maxD ) * 0.5;
    object.localBounds = {};
    for ( auto& vertex : object.vertices )
    {
        vertex.position = glm::vec3( glm::dvec3( vertex.position ) - object.sourceCenterD );
        vertex.normal = hasCompleteNormals ? vertex.normal : glm::vec3( 0.0f );
        object.localBounds.include( vertex.position );
    }

    if ( !hasCompleteNormals )
    {
        for ( std::size_t i = 0; i + 2 < object.indices.size(); i += 3 )
        {
            const uint32_t ia = object.indices[i + 0];
            const uint32_t ib = object.indices[i + 1];
            const uint32_t ic = object.indices[i + 2];
            const glm::vec3& a = object.vertices[ia].position;
            const glm::vec3& b = object.vertices[ib].position;
            const glm::vec3& c = object.vertices[ic].position;
            const glm::vec3 faceNormal = glm::cross( b - a, c - a );
            if ( !AllFinite( faceNormal ) || glm::dot( faceNormal, faceNormal ) <= 1e-18f )
                continue;
            object.vertices[ia].normal += faceNormal;
            object.vertices[ib].normal += faceNormal;
            object.vertices[ic].normal += faceNormal;
        }

        for ( auto& vertex : object.vertices )
        {
            const float normalLen2 = glm::dot( vertex.normal, vertex.normal );
            vertex.normal = normalLen2 > 1e-18f ? glm::normalize( vertex.normal ) : glm::vec3( 0.0f, 0.0f, 1.0f );
        }
    }

    BuildMeshAcceleration( object );
    object.bounds = object.localBounds;

    if ( progress && !progress( 1.0f ) )
    {
        error = "Loading canceled";
        return false;
    }
    return true;
}

bool LoadPlyPointCloudFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress )
{
    if ( progress && !progress( 0.0f ) )
    {
        error = "Loading canceled";
        return false;
    }

    std::ifstream in( path, std::ios::binary );
    if ( !in )
    {
        error = "无法打开 PLY 文件: " + path.string();
        return false;
    }

    PlyHeader header;
    if ( !ReadPlyHeader_( in, header, error ) )
        return false;

    const PlyProperty* xProp = FindPlyProperty_( header, { "x" } );
    const PlyProperty* yProp = FindPlyProperty_( header, { "y" } );
    const PlyProperty* zProp = FindPlyProperty_( header, { "z" } );
    if ( xProp == nullptr || yProp == nullptr || zProp == nullptr )
    {
        error = "PLY vertex 缺少 x/y/z 属性";
        return false;
    }
    if ( !ValidatePlyVertexDataSize_( path, header, error ) )
        return false;

    const PlyProperty* redProp = FindPlyProperty_( header, { "red", "r", "diffuse_red" } );
    const PlyProperty* greenProp = FindPlyProperty_( header, { "green", "g", "diffuse_green" } );
    const PlyProperty* blueProp = FindPlyProperty_( header, { "blue", "b", "diffuse_blue" } );
    const PlyProperty* alphaProp = FindPlyProperty_( header, { "alpha", "a" } );
    const bool hasColor = redProp != nullptr && greenProp != nullptr && blueProp != nullptr;
    const bool packedFloatXyz = PlyUsesPackedFloatXyz_( header, *xProp, *yProp, *zProp );

    const std::size_t blockVertexCount = std::max<std::size_t>( 1u, ( 8u << 20 ) / header.vertexStride );
    std::vector<char> block( header.vertexStride * blockVertexCount );

    auto readWorldPosition = [&]( const char* record ) -> std::optional<glm::dvec3>
    {
        if ( packedFloatXyz )
        {
            float x = 0.0f;
            float y = 0.0f;
            float z = 0.0f;
            std::memcpy( &x, record + 0, sizeof( x ) );
            std::memcpy( &y, record + 4, sizeof( y ) );
            std::memcpy( &z, record + 8, sizeof( z ) );
            const glm::dvec3 p{ double( x ), double( y ), double( z ) };
            if ( !std::isfinite( p.x ) || !std::isfinite( p.y ) || !std::isfinite( p.z ) )
                return std::nullopt;
            return p;
        }

        const glm::dvec3 p(
            ReadPlyScalarAsDouble_( record, *xProp ),
            ReadPlyScalarAsDouble_( record, *yProp ),
            ReadPlyScalarAsDouble_( record, *zProp ) );
        if ( !std::isfinite( p.x ) || !std::isfinite( p.y ) || !std::isfinite( p.z ) )
            return std::nullopt;
        return p;
    };

    auto forEachVertex = [&]( float progressStart, float progressSpan, const auto& visitor ) -> bool
    {
        in.clear();
        in.seekg( header.dataOffset, std::ios::beg );
        if ( !in )
        {
            error = "PLY 数据区定位失败: " + path.string();
            return false;
        }

        std::uint64_t processed = 0;
        while ( processed < header.vertexCount )
        {
            const std::size_t currentVertexCount = std::size_t( std::min<std::uint64_t>(
                header.vertexCount - processed,
                std::uint64_t( blockVertexCount ) ) );
            const std::size_t currentBytes = currentVertexCount * header.vertexStride;
            in.read( block.data(), std::streamsize( currentBytes ) );
            if ( !in )
            {
                error = "PLY vertex 数据读取中断: " + path.string();
                return false;
            }

            for ( std::size_t i = 0; i < currentVertexCount; ++i )
            {
                const char* record = block.data() + std::ptrdiff_t( i * header.vertexStride );
                if ( !visitor( record ) )
                    return false;
            }

            processed += std::uint64_t( currentVertexCount );
            if ( progress )
            {
                const float localProgress = header.vertexCount > 0
                    ? float( double( processed ) / double( header.vertexCount ) )
                    : 1.0f;
                if ( !progress( progressStart + localProgress * progressSpan ) )
                {
                    error = "Loading canceled";
                    return false;
                }
            }
        }
        return true;
    };

    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );
    std::uint64_t validPointCount = 0;
    if ( !forEachVertex( 0.0f, 0.25f, [&]( const char* record )
    {
        const auto worldPosition = readWorldPosition( record );
        if ( !worldPosition.has_value() )
            return true;
        minD = glm::min( minD, *worldPosition );
        maxD = glm::max( maxD, *worldPosition );
        ++validPointCount;
        return true;
    } ) )
        return false;

    if ( validPointCount == 0 )
    {
        error = "PLY 中未读取到有效点";
        return false;
    }
    if ( validPointCount > std::uint64_t( std::numeric_limits<std::size_t>::max() ) )
    {
        error = "PLY 点数超出当前平台可寻址范围";
        return false;
    }

    object = {};
    object.kind = DataKind::PointCloud;
    object.name = path.stem().string();
    object.sourcePath = path;
    object.sourceCenterD = ( minD + maxD ) * 0.5;
    object.localBounds.min = glm::vec3( minD - object.sourceCenterD );
    object.localBounds.max = glm::vec3( maxD - object.sourceCenterD );
    object.localBounds.valid = true;
    object.bounds = object.localBounds;

    constexpr std::size_t kBucketCount = std::size_t( kPointSpatialGridResolution ) *
        std::size_t( kPointSpatialGridResolution ) *
        std::size_t( kPointSpatialGridResolution );
    std::vector<std::size_t> bucketCounts( kBucketCount, 0u );
    if ( !forEachVertex( 0.25f, 0.20f, [&]( const char* record )
    {
        const auto worldPosition = readWorldPosition( record );
        if ( !worldPosition.has_value() )
            return true;
        const glm::vec3 localPosition = glm::vec3( *worldPosition - object.sourceCenterD );
        ++bucketCounts[std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) )];
        return true;
    } ) )
        return false;

    std::vector<std::size_t> bucketOffsets( kBucketCount, 0u );
    std::vector<std::size_t> bucketCursors( kBucketCount, 0u );
    std::size_t runningOffset = 0;
    for ( std::size_t i = 0; i < kBucketCount; ++i )
    {
        bucketOffsets[i] = runningOffset;
        bucketCursors[i] = runningOffset;
        runningOffset += bucketCounts[i];
    }

    const std::size_t storedPointCount = std::size_t( validPointCount );
    object.pointPositions.resize( storedPointCount );
    object.pointColors.resize( storedPointCount );

    std::size_t stored = 0;
    if ( !forEachVertex( 0.45f, 0.50f, [&]( const char* record )
    {
        const auto worldPosition = readWorldPosition( record );
        if ( !worldPosition.has_value() )
            return true;

        const glm::vec3 localPosition = glm::vec3( *worldPosition - object.sourceCenterD );
        const std::size_t bucket = std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) );
        const std::size_t slot = bucketCursors[bucket]++;
        if ( slot >= object.pointPositions.size() )
        {
            error = "PLY 点云分桶统计不一致";
            return false;
        }

        glm::u8vec4 color( 255, 255, 255, 255 );
        if ( hasColor )
        {
            color = glm::u8vec4(
                ReadPlyColorChannel_( record, *redProp ),
                ReadPlyColorChannel_( record, *greenProp ),
                ReadPlyColorChannel_( record, *blueProp ),
                alphaProp != nullptr ? ReadPlyColorChannel_( record, *alphaProp ) : 255 );
        }
        // 无 RGB 属性的点云使用白色；高程着色由用户显式选择 Z 模式。

        object.pointPositions[slot] = localPosition;
        object.pointColors[slot] = color;
        ++stored;
        return true;
    } ) )
        return false;

    if ( stored != storedPointCount )
    {
        error = "PLY 点云有效点统计不一致";
        return false;
    }

    object.rawPointCount = object.pointPositions.size();
    object.rawVertexCount = object.pointPositions.size();
    for ( std::size_t bucket = 0; bucket < kBucketCount; ++bucket )
    {
        const std::size_t bucketBegin = bucketOffsets[bucket];
        const std::size_t bucketEnd = bucketBegin + bucketCounts[bucket];
        if ( bucketBegin >= bucketEnd )
            continue;

        for ( std::size_t chunkBegin = bucketBegin; chunkBegin < bucketEnd; chunkBegin += kPointChunkSize )
        {
            PointChunk currentChunk;
            currentChunk.begin = chunkBegin;
            currentChunk.end = std::min( chunkBegin + kPointChunkSize, bucketEnd );
            currentChunk.bounds = {};
            for ( std::size_t i = currentChunk.begin; i < currentChunk.end; ++i )
                currentChunk.bounds.include( object.pointPositions[i] );
            object.pointChunks.push_back( currentChunk );
        }
    }

    if ( progress && !progress( 1.0f ) )
    {
        error = "Loading canceled";
        return false;
    }
    return true;
}

bool LoadPcdPointCloudFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress )
{
    if ( progress && !progress( 0.0f ) )
    {
        error = "Loading canceled";
        return false;
    }

    std::ifstream in( path, std::ios::binary );
    if ( !in )
    {
        error = "无法打开 PCD 文件: " + path.string();
        return false;
    }

    PcdHeader header;
    if ( !ParsePcdHeader_( in, header, error ) )
        return false;
    if ( !ValidatePcdBinaryDataSize_( path, header, error ) )
        return false;

    const PcdField* xField = FindPcdField_( header, { "x" } );
    const PcdField* yField = FindPcdField_( header, { "y" } );
    const PcdField* zField = FindPcdField_( header, { "z" } );
    if ( !xField || !yField || !zField )
    {
        error = "PCD 缺少 x/y/z 字段";
        return false;
    }

    const PcdField* rgbField = FindPcdField_( header, { "rgb", "rgba" } );
    const PcdField* redField = FindPcdField_( header, { "r", "red" } );
    const PcdField* greenField = FindPcdField_( header, { "g", "green" } );
    const PcdField* blueField = FindPcdField_( header, { "b", "blue" } );
    const bool hasSeparateColor = redField && greenField && blueField;
    const std::size_t asciiColumnCount = [&]()
    {
        std::size_t count = 0;
        for ( const auto& field : header.fields )
            count = std::max( count, field.asciiColumn + field.count );
        return count;
    }();

    auto parseAsciiScalar = [&]( const std::vector<std::string>& tokens, const PcdField& field, std::size_t component = 0 ) -> std::optional<double>
    {
        if ( component >= field.count )
            return std::nullopt;
        const std::size_t column = field.asciiColumn + component;
        if ( column >= tokens.size() )
            return std::nullopt;
        try
        {
            return std::stod( tokens[column] );
        }
        catch ( ... )
        {
            return std::nullopt;
        }
    };

    auto readAsciiPosition = [&]( const std::vector<std::string>& tokens ) -> std::optional<glm::dvec3>
    {
        const auto x = parseAsciiScalar( tokens, *xField );
        const auto y = parseAsciiScalar( tokens, *yField );
        const auto z = parseAsciiScalar( tokens, *zField );
        if ( !x.has_value() || !y.has_value() || !z.has_value() )
            return std::nullopt;
        const glm::dvec3 p( *x, *y, *z );
        if ( !std::isfinite( p.x ) || !std::isfinite( p.y ) || !std::isfinite( p.z ) )
            return std::nullopt;
        return p;
    };

    auto readBinaryPosition = [&]( const char* record ) -> std::optional<glm::dvec3>
    {
        const glm::dvec3 p(
            ReadPcdBinaryScalar_( record, *xField ),
            ReadPcdBinaryScalar_( record, *yField ),
            ReadPcdBinaryScalar_( record, *zField ) );
        if ( !std::isfinite( p.x ) || !std::isfinite( p.y ) || !std::isfinite( p.z ) )
            return std::nullopt;
        return p;
    };

    auto readAsciiColor = [&]( const std::vector<std::string>& tokens ) -> glm::u8vec4
    {
        if ( hasSeparateColor )
        {
            const auto r = parseAsciiScalar( tokens, *redField );
            const auto g = parseAsciiScalar( tokens, *greenField );
            const auto b = parseAsciiScalar( tokens, *blueField );
            if ( r.has_value() && g.has_value() && b.has_value() )
                return glm::u8vec4( PcdColorChannelFromScalar_( *r ), PcdColorChannelFromScalar_( *g ), PcdColorChannelFromScalar_( *b ), 255 );
        }

        if ( rgbField && rgbField->asciiColumn < tokens.size() )
        {
            if ( const auto bits = ParsePcdAsciiPackedColorBits_( tokens[rgbField->asciiColumn] ) )
                return ColorFromPackedBits_( *bits );
        }

        return glm::u8vec4( 255, 255, 255, 255 );
    };

    auto readBinaryColor = [&]( const char* record ) -> glm::u8vec4
    {
        if ( hasSeparateColor )
        {
            return glm::u8vec4(
                PcdColorChannelFromScalar_( ReadPcdBinaryScalar_( record, *redField ) ),
                PcdColorChannelFromScalar_( ReadPcdBinaryScalar_( record, *greenField ) ),
                PcdColorChannelFromScalar_( ReadPcdBinaryScalar_( record, *blueField ) ),
                255 );
        }

        if ( rgbField )
            return ColorFromPackedBits_( ReadPcdPackedColorBits_( record, *rgbField ) );

        return glm::u8vec4( 255, 255, 255, 255 );
    };

    auto forEachPcdPoint = [&]( float progressStart, float progressSpan, const auto& visitor ) -> bool
    {
        in.clear();
        in.seekg( header.dataOffset, std::ios::beg );
        if ( !in )
        {
            error = "PCD 数据区定位失败: " + path.string();
            return false;
        }

        if ( header.encoding == PcdDataEncoding::Binary )
        {
            const std::size_t blockPointCount = std::max<std::size_t>( 1u, ( 8u << 20 ) / header.pointStride );
            std::vector<char> block( blockPointCount * header.pointStride );
            std::uint64_t processed = 0;
            while ( processed < header.points )
            {
                const std::size_t currentPointCount = std::size_t( std::min<std::uint64_t>(
                    header.points - processed,
                    std::uint64_t( blockPointCount ) ) );
                const std::size_t currentBytes = currentPointCount * header.pointStride;
                in.read( block.data(), std::streamsize( currentBytes ) );
                if ( !in )
                {
                    error = "PCD binary 点记录读取中断: " + path.string();
                    return false;
                }

                for ( std::size_t i = 0; i < currentPointCount; ++i )
                {
                    const char* record = block.data() + std::ptrdiff_t( i * header.pointStride );
                    const auto worldPosition = readBinaryPosition( record );
                    if ( !worldPosition.has_value() )
                        continue;
                    if ( !visitor( *worldPosition, record, nullptr ) )
                        return false;
                }

                processed += std::uint64_t( currentPointCount );
                if ( progress )
                {
                    const float localProgress = header.points > 0 ? float( double( processed ) / double( header.points ) ) : 1.0f;
                    if ( !progress( progressStart + localProgress * progressSpan ) )
                    {
                        error = "Loading canceled";
                        return false;
                    }
                }
            }
            return true;
        }

        std::string line;
        std::vector<std::string> tokens;
        tokens.reserve( asciiColumnCount );
        std::uint64_t processed = 0;
        while ( processed < header.points && std::getline( in, line ) )
        {
            if ( !line.empty() && line.back() == '\r' )
                line.pop_back();
            if ( line.empty() || line[0] == '#' )
                continue;

            tokens.clear();
            std::istringstream iss( line );
            std::string token;
            while ( iss >> token )
                tokens.push_back( token );
            if ( tokens.size() < asciiColumnCount )
            {
                error = "PCD ascii 点记录字段数量不足: " + path.string();
                return false;
            }

            const auto worldPosition = readAsciiPosition( tokens );
            if ( worldPosition.has_value() && !visitor( *worldPosition, nullptr, &tokens ) )
                return false;

            ++processed;
            if ( progress && ( processed % 100000u == 0u || processed == header.points ) )
            {
                const float localProgress = header.points > 0 ? float( double( processed ) / double( header.points ) ) : 1.0f;
                if ( !progress( progressStart + localProgress * progressSpan ) )
                {
                    error = "Loading canceled";
                    return false;
                }
            }
        }

        if ( processed < header.points )
        {
            error = "PCD ascii 点数少于头部 POINTS 声明: " + path.string();
            return false;
        }
        return true;
    };

    glm::dvec3 minD( std::numeric_limits<double>::max() );
    glm::dvec3 maxD( std::numeric_limits<double>::lowest() );
    std::uint64_t validPointCount = 0;
    if ( !forEachPcdPoint( 0.0f, 0.25f, [&]( const glm::dvec3& worldPosition, const char*, const std::vector<std::string>* )
    {
        minD = glm::min( minD, worldPosition );
        maxD = glm::max( maxD, worldPosition );
        ++validPointCount;
        return true;
    } ) )
        return false;

    if ( validPointCount == 0 )
    {
        error = "PCD 中未读取到有效点";
        return false;
    }
    if ( validPointCount > std::uint64_t( std::numeric_limits<std::size_t>::max() ) )
    {
        error = "PCD 点数超出当前平台可寻址范围";
        return false;
    }

    InitPointCloudObject_( path, object, minD, maxD );
    constexpr std::size_t kBucketCount = std::size_t( kPointSpatialGridResolution ) *
        std::size_t( kPointSpatialGridResolution ) *
        std::size_t( kPointSpatialGridResolution );
    std::vector<std::size_t> bucketCounts( kBucketCount, 0u );
    if ( !forEachPcdPoint( 0.25f, 0.20f, [&]( const glm::dvec3& worldPosition, const char*, const std::vector<std::string>* )
    {
        const glm::vec3 localPosition = glm::vec3( worldPosition - object.sourceCenterD );
        ++bucketCounts[std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) )];
        return true;
    } ) )
        return false;

    std::vector<std::size_t> bucketOffsets( kBucketCount, 0u );
    std::vector<std::size_t> bucketCursors( kBucketCount, 0u );
    std::size_t runningOffset = 0;
    for ( std::size_t i = 0; i < kBucketCount; ++i )
    {
        bucketOffsets[i] = runningOffset;
        bucketCursors[i] = runningOffset;
        runningOffset += bucketCounts[i];
    }

    const std::size_t storedPointCount = std::size_t( validPointCount );
    object.pointPositions.resize( storedPointCount );
    object.pointColors.resize( storedPointCount );

    std::size_t stored = 0;
    if ( !forEachPcdPoint( 0.45f, 0.50f, [&]( const glm::dvec3& worldPosition, const char* record, const std::vector<std::string>* tokens )
    {
        const glm::vec3 localPosition = glm::vec3( worldPosition - object.sourceCenterD );
        const std::size_t bucket = std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) );
        const std::size_t slot = bucketCursors[bucket]++;
        if ( slot >= object.pointPositions.size() )
        {
            error = "PCD 点云分桶统计不一致";
            return false;
        }

        object.pointPositions[slot] = localPosition;
        object.pointColors[slot] = record
            ? readBinaryColor( record )
            : readAsciiColor( *tokens );
        ++stored;
        return true;
    } ) )
        return false;

    if ( stored != storedPointCount )
    {
        error = "PCD 点云有效点统计不一致";
        return false;
    }

    BuildPointCloudChunks_( object, bucketCounts, bucketOffsets );
    if ( progress && !progress( 1.0f ) )
    {
        error = "Loading canceled";
        return false;
    }
    return true;
}

bool LoadLasFile( const std::filesystem::path& path, SceneObject& object, std::string& error, const LoadProgressCallback& progress )
{
    if ( progress && !progress( 0.0f ) )
    {
        error = "Loading canceled";
        return false;
    }

    if ( !GetLaszipRuntime_().loaded )
    {
        error = "LASzip 运行库加载失败";
        return false;
    }

    laszip_POINTER reader = nullptr;
    if ( laszip_create( &reader ) != 0 || reader == nullptr )
    {
        error = "LASzip 初始化失败";
        return false;
    }

    bool readerOpen = false;
    const auto laszipError = [&]()
    {
        laszip_CHAR* message = nullptr;
        if ( laszip_get_error( reader, &message ) == 0 && message != nullptr && message[0] != '\0' )
            return std::string( message );
        return std::string( "未知 LASzip 错误" );
    };
    const auto closeReader = [&]()
    {
        if ( readerOpen )
            laszip_close_reader( reader );
        laszip_destroy( reader );
        reader = nullptr;
        readerOpen = false;
    };
    const auto fail = [&]( const std::string& message )
    {
        error = message;
        closeReader();
        return false;
    };

    laszip_BOOL compressed = 0;
    const std::string nativePath = path.string();
    if ( laszip_open_reader( reader, nativePath.c_str(), &compressed ) != 0 )
        return fail( "无法打开 LAS/LAZ 文件: " + nativePath + " (" + laszipError() + ")" );
    readerOpen = true;

    laszip_header_struct* header = nullptr;
    laszip_point_struct* point = nullptr;
    if ( laszip_get_header_pointer( reader, &header ) != 0 || header == nullptr )
        return fail( "LAS/LAZ 头部读取失败: " + laszipError() );
    if ( laszip_get_point_pointer( reader, &point ) != 0 || point == nullptr )
        return fail( "LAS/LAZ 点记录初始化失败: " + laszipError() );

    const std::uint64_t pointCount = header->extended_number_of_point_records > 0
        ? std::uint64_t( header->extended_number_of_point_records )
        : std::uint64_t( header->number_of_point_records );
    if ( pointCount == 0 )
        return fail( "LAS/LAZ 点数为 0" );
    if ( pointCount > std::uint64_t( std::numeric_limits<std::size_t>::max() ) )
        return fail( "LAS/LAZ 点数超出当前平台可寻址范围" );

    const glm::dvec3 minD( header->min_x, header->min_y, header->min_z );
    const glm::dvec3 maxD( header->max_x, header->max_y, header->max_z );
    if ( !std::isfinite( minD.x ) || !std::isfinite( minD.y ) || !std::isfinite( minD.z ) ||
         !std::isfinite( maxD.x ) || !std::isfinite( maxD.y ) || !std::isfinite( maxD.z ) ||
         minD.x > maxD.x || minD.y > maxD.y || minD.z > maxD.z )
    {
        return fail( "LAS/LAZ 包围盒无效" );
    }

    InitPointCloudObject_( path, object, minD, maxD );
    const std::uint8_t pointFormat = header->point_data_format & 0x3fu;
    const bool hasColor = pointFormat == 2 || pointFormat == 3 || pointFormat == 5 ||
        pointFormat == 7 || pointFormat == 8 || pointFormat == 10;

    constexpr std::size_t kBucketCount = std::size_t( kPointSpatialGridResolution ) *
        std::size_t( kPointSpatialGridResolution ) * std::size_t( kPointSpatialGridResolution );
    std::vector<std::size_t> bucketCounts( kBucketCount, 0u );

    const auto worldPosition = [&]()
    {
        return glm::dvec3(
            double( point->X ) * header->x_scale_factor + header->x_offset,
            double( point->Y ) * header->y_scale_factor + header->y_offset,
            double( point->Z ) * header->z_scale_factor + header->z_offset );
    };

    constexpr std::uint64_t kProgressInterval = 65536;
    for ( std::uint64_t i = 0; i < pointCount; ++i )
    {
        if ( laszip_read_point( reader ) != 0 )
            return fail( "LAS/LAZ 点记录读取中断: " + laszipError() );

        const glm::vec3 localPosition = glm::vec3( worldPosition() - object.sourceCenterD );
        ++bucketCounts[std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) )];

        if ( progress && ( ( i + 1 ) % kProgressInterval == 0 || i + 1 == pointCount ) )
        {
            const float localProgress = float( double( i + 1 ) / double( pointCount ) );
            if ( !progress( 0.05f + localProgress * 0.25f ) )
                return fail( "Loading canceled" );
        }
    }

    std::vector<std::size_t> bucketOffsets( kBucketCount, 0u );
    std::vector<std::size_t> bucketCursors( kBucketCount, 0u );
    std::size_t runningOffset = 0;
    for ( std::size_t i = 0; i < kBucketCount; ++i )
    {
        bucketOffsets[i] = runningOffset;
        bucketCursors[i] = runningOffset;
        runningOffset += bucketCounts[i];
    }

    object.pointPositions.resize( std::size_t( pointCount ) );
    object.pointColors.resize( std::size_t( pointCount ) );
    if ( laszip_seek_point( reader, 0 ) != 0 )
        return fail( "LAS/LAZ 数据区重定位失败: " + laszipError() );

    for ( std::uint64_t i = 0; i < pointCount; ++i )
    {
        if ( laszip_read_point( reader ) != 0 )
            return fail( "LAS/LAZ 点记录读取中断: " + laszipError() );

        const glm::dvec3 worldPosD = worldPosition();
        const glm::vec3 localPosition = glm::vec3( worldPosD - object.sourceCenterD );
        glm::u8vec4 color( 255, 255, 255, 255 );
        if ( hasColor )
        {
            const float r = float( point->rgb[0] );
            const float g = float( point->rgb[1] );
            const float b = float( point->rgb[2] );
            const float denominator = ( r > 255.0f || g > 255.0f || b > 255.0f ) ? 65535.0f : 255.0f;
            color = glm::u8vec4(
                std::uint8_t( std::clamp( r / denominator, 0.0f, 1.0f ) * 255.0f ),
                std::uint8_t( std::clamp( g / denominator, 0.0f, 1.0f ) * 255.0f ),
                std::uint8_t( std::clamp( b / denominator, 0.0f, 1.0f ) * 255.0f ),
                255 );
        }

        const std::size_t bucket = std::size_t( SpatialBucketIndex_( localPosition, object.localBounds ) );
        const std::size_t slot = bucketCursors[bucket]++;
        object.pointPositions[slot] = localPosition;
        object.pointColors[slot] = color;

        if ( progress && ( ( i + 1 ) % kProgressInterval == 0 || i + 1 == pointCount ) )
        {
            const float localProgress = float( double( i + 1 ) / double( pointCount ) );
            if ( !progress( 0.30f + localProgress * 0.65f ) )
                return fail( "Loading canceled" );
        }
    }

    BuildPointCloudChunks_( object, bucketCounts, bucketOffsets );
    closeReader();

    if ( progress && !progress( 1.0f ) )
    {
        error = "Loading canceled";
        return false;
    }
    return true;
}

} // namespace ms
