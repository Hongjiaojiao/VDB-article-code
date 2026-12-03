#include "ms/DesktopSupport.h"

#include <turbojpeg.h>
#include <png.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <locale>
#include <sstream>

namespace ms
{

namespace
{

std::uint64_t gPointChunkUseTick = 1;
std::uint64_t gTexturedMeshUseTick = 1;

bool UploadGpuMesh_( const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices, GpuMesh& gpu )
{
    if ( vertices.empty() )
        return false;

    if ( gpu.vao )
    {
        glDeleteVertexArrays( 1, &gpu.vao );
        glDeleteBuffers( 1, &gpu.vbo );
        glDeleteBuffers( 1, &gpu.ebo );
        gpu = {};
    }

    glGenVertexArrays( 1, &gpu.vao );
    glGenBuffers( 1, &gpu.vbo );
    glBindVertexArray( gpu.vao );
    glBindBuffer( GL_ARRAY_BUFFER, gpu.vbo );
    glBufferData( GL_ARRAY_BUFFER, GLsizeiptr( vertices.size() * sizeof( Vertex ) ), vertices.data(), GL_STATIC_DRAW );

    if ( !indices.empty() )
    {
        glGenBuffers( 1, &gpu.ebo );
        glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, gpu.ebo );
        glBufferData( GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr( indices.size() * sizeof( uint32_t ) ), indices.data(), GL_STATIC_DRAW );
        gpu.indexCount = GLsizei( indices.size() );
    }
    else
    {
        gpu.indexCount = GLsizei( vertices.size() );
    }

    glEnableVertexAttribArray( 0 );
    glVertexAttribPointer( 0, 3, GL_FLOAT, GL_FALSE, sizeof( Vertex ), reinterpret_cast<void*>( offsetof( Vertex, position ) ) );
    glEnableVertexAttribArray( 1 );
    glVertexAttribPointer( 1, 3, GL_FLOAT, GL_FALSE, sizeof( Vertex ), reinterpret_cast<void*>( offsetof( Vertex, normal ) ) );
    glEnableVertexAttribArray( 2 );
    glVertexAttribPointer( 2, 4, GL_FLOAT, GL_FALSE, sizeof( Vertex ), reinterpret_cast<void*>( offsetof( Vertex, color ) ) );

    glBindVertexArray( 0 );
    glBindBuffer( GL_ARRAY_BUFFER, 0 );
    return true;
}

bool UploadGpuTexturedMesh_( const std::vector<TexturedVertex>& vertices, const std::vector<uint32_t>& indices, GpuTexturedMesh& gpu )
{
    if ( vertices.empty() )
        return false;

    if ( gpu.vao )
    {
        glDeleteVertexArrays( 1, &gpu.vao );
        glDeleteBuffers( 1, &gpu.vbo );
        glDeleteBuffers( 1, &gpu.ebo );
        gpu.vao = 0;
        gpu.vbo = 0;
        gpu.ebo = 0;
        gpu.indexCount = 0;
    }

    glGenVertexArrays( 1, &gpu.vao );
    glGenBuffers( 1, &gpu.vbo );
    glBindVertexArray( gpu.vao );
    glBindBuffer( GL_ARRAY_BUFFER, gpu.vbo );
    glBufferData( GL_ARRAY_BUFFER, GLsizeiptr( vertices.size() * sizeof( TexturedVertex ) ), vertices.data(), GL_STATIC_DRAW );

    glGenBuffers( 1, &gpu.ebo );
    glBindBuffer( GL_ELEMENT_ARRAY_BUFFER, gpu.ebo );
    glBufferData( GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr( indices.size() * sizeof( uint32_t ) ), indices.data(), GL_STATIC_DRAW );
    gpu.indexCount = GLsizei( indices.size() );

    glEnableVertexAttribArray( 0 );
    glVertexAttribPointer( 0, 3, GL_FLOAT, GL_FALSE, sizeof( TexturedVertex ), reinterpret_cast<void*>( offsetof( TexturedVertex, position ) ) );
    glEnableVertexAttribArray( 1 );
    glVertexAttribPointer( 1, 3, GL_FLOAT, GL_FALSE, sizeof( TexturedVertex ), reinterpret_cast<void*>( offsetof( TexturedVertex, normal ) ) );
    glEnableVertexAttribArray( 2 );
    glVertexAttribPointer( 2, 2, GL_FLOAT, GL_FALSE, sizeof( TexturedVertex ), reinterpret_cast<void*>( offsetof( TexturedVertex, uv ) ) );

    glBindVertexArray( 0 );
    glBindBuffer( GL_ARRAY_BUFFER, 0 );
    return true;
}

std::vector<Vertex> BuildPointChunkVertices_( const SceneObject& object, const PointChunk& chunk, std::size_t stride )
{
    std::vector<Vertex> sampled;
    if ( chunk.begin >= chunk.end || chunk.begin >= object.pointPositions.size() )
        return sampled;

    const std::size_t safeEnd = std::min( chunk.end, object.pointPositions.size() );
    sampled.reserve( ( safeEnd - chunk.begin + stride - 1u ) / stride );
    for ( std::size_t i = chunk.begin; i < safeEnd; i += stride )
    {
        Vertex vertex;
        vertex.position = object.pointPositions[i];
        if ( i < object.pointColors.size() )
        {
            const glm::u8vec4 color = object.pointColors[i];
            vertex.color = glm::vec4(
                float( color.r ) / 255.0f,
                float( color.g ) / 255.0f,
                float( color.b ) / 255.0f,
                float( color.a ) / 255.0f );
        }
        sampled.push_back( vertex );
    }
    return sampled;
}

} // namespace

std::string ToLowerCopy( std::string s )
{
    std::transform( s.begin(), s.end(), s.begin(), []( unsigned char ch ) { return char( std::tolower( ch ) ); } );
    return s;
}

bool EndsWith( const std::filesystem::path& path, const std::string& suffix )
{
    const auto ext = ToLowerCopy( path.extension().string() );
    return ext == suffix;
}

std::string FormatVec3( const glm::vec3& v )
{
    std::ostringstream out;
    out.setf( std::ios::fixed, std::ios::floatfield );
    out.precision( 3 );
    out << v.x << ", " << v.y << ", " << v.z;
    return out.str();
}

std::string HumanCount( std::size_t value )
{
    std::ostringstream out;
    out.imbue( std::locale::classic() );
    out << value;
    return out.str();
}

bool AllFinite( const glm::vec3& v )
{
    return std::isfinite( v.x ) && std::isfinite( v.y ) && std::isfinite( v.z );
}

bool LoadPngRgba( const std::filesystem::path& path, PngImage& image, std::string& error )
{
    FILE* file = std::fopen( path.string().c_str(), "rb" );
    if ( !file )
    {
        error = "无法打开 PNG 资源: " + path.string();
        return false;
    }

    png_byte signature[8];
    if ( std::fread( signature, 1, sizeof( signature ), file ) != sizeof( signature ) || png_sig_cmp( signature, 0, sizeof( signature ) ) != 0 )
    {
        std::fclose( file );
        error = "PNG 头部无效: " + path.string();
        return false;
    }

    png_structp png = png_create_read_struct( PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr );
    png_infop info = png_create_info_struct( png );
    if ( !png || !info )
    {
        if ( png )
            png_destroy_read_struct( &png, nullptr, nullptr );
        std::fclose( file );
        error = "创建 PNG 解析器失败";
        return false;
    }

    if ( setjmp( png_jmpbuf( png ) ) )
    {
        png_destroy_read_struct( &png, &info, nullptr );
        std::fclose( file );
        error = "解析 PNG 失败: " + path.string();
        return false;
    }

    png_init_io( png, file );
    png_set_sig_bytes( png, 8 );
    png_read_info( png, info );

    const png_uint_32 width = png_get_image_width( png, info );
    const png_uint_32 height = png_get_image_height( png, info );
    const int colorType = png_get_color_type( png, info );
    const int bitDepth = png_get_bit_depth( png, info );

    if ( bitDepth == 16 )
        png_set_strip_16( png );
    if ( colorType == PNG_COLOR_TYPE_PALETTE )
        png_set_palette_to_rgb( png );
    if ( colorType == PNG_COLOR_TYPE_GRAY && bitDepth < 8 )
        png_set_expand_gray_1_2_4_to_8( png );
    if ( png_get_valid( png, info, PNG_INFO_tRNS ) )
        png_set_tRNS_to_alpha( png );
    if ( colorType == PNG_COLOR_TYPE_RGB || colorType == PNG_COLOR_TYPE_GRAY || colorType == PNG_COLOR_TYPE_PALETTE )
        png_set_filler( png, 0xFF, PNG_FILLER_AFTER );
    if ( colorType == PNG_COLOR_TYPE_GRAY || colorType == PNG_COLOR_TYPE_GRAY_ALPHA )
        png_set_gray_to_rgb( png );

    png_read_update_info( png, info );

    image.width = int( width );
    image.height = int( height );
    image.pixels.resize( std::size_t( width ) * std::size_t( height ) * 4u );

    std::vector<png_bytep> rows( height );
    for ( png_uint_32 y = 0; y < height; ++y )
        rows[y] = image.pixels.data() + y * width * 4u;

    png_read_image( png, rows.data() );
    png_destroy_read_struct( &png, &info, nullptr );
    std::fclose( file );
    return true;
}

bool LoadImageRgba( const std::filesystem::path& path, PngImage& image, std::string& error )
{
    const std::string ext = ToLowerCopy( path.extension().string() );
    if ( ext == ".png" )
        return LoadPngRgba( path, image, error );

    if ( ext != ".jpg" && ext != ".jpeg" )
    {
        error = "不支持的图像格式: " + path.string();
        return false;
    }

    FILE* file = std::fopen( path.string().c_str(), "rb" );
    if ( !file )
    {
        error = "无法打开图像资源: " + path.string();
        return false;
    }

    if ( std::fseek( file, 0, SEEK_END ) == 0 )
    {
        const long encodedSize = std::ftell( file );
        if ( encodedSize > 0 && std::fseek( file, 0, SEEK_SET ) == 0 )
        {
            std::vector<unsigned char> encoded( static_cast<std::size_t>( encodedSize ) );
            const std::size_t bytesRead = std::fread( encoded.data(), 1, encoded.size(), file );
            if ( bytesRead == encoded.size() )
            {
                tjhandle handle = tjInitDecompress();
                if ( handle )
                {
                    int width = 0;
                    int height = 0;
                    int subsamp = 0;
                    int colorspace = 0;
                    if ( tjDecompressHeader3( handle, encoded.data(), static_cast<unsigned long>( encoded.size() ), &width, &height, &subsamp, &colorspace ) == 0 &&
                         width > 0 && height > 0 )
                    {
                        image.width = width;
                        image.height = height;
                        image.pixels.resize( std::size_t( width ) * std::size_t( height ) * 4u );
                        if ( tjDecompress2(
                                handle,
                                encoded.data(),
                                static_cast<unsigned long>( encoded.size() ),
                                image.pixels.data(),
                                width,
                                0,
                                height,
                                TJPF_RGBA,
                                TJFLAG_FASTDCT | TJFLAG_FASTUPSAMPLE ) == 0 )
                        {
                            tjDestroy( handle );
                            std::fclose( file );
                            return true;
                        }
                    }

                    error = std::string( "libjpeg-turbo 解码失败: " ) + tjGetErrorStr();
                    tjDestroy( handle );
                    std::fclose( file );
                    return false;
                }
            }
            else
                error = "读取 JPEG 数据失败: " + path.string();
        }
        else
            error = "无法定位 JPEG 数据: " + path.string();
    }
    std::fclose( file );
    if ( error.empty() )
        error = "libjpeg-turbo 解码失败: " + path.string();
    return false;
}

GLuint UploadTexture( const PngImage& image )
{
    GLuint texture = 0;
    glGenTextures( 1, &texture );
    glBindTexture( GL_TEXTURE_2D, texture );
    glTexImage2D( GL_TEXTURE_2D, 0, GL_RGBA8, image.width, image.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, image.pixels.data() );
    glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
    glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
    glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE );
    glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE );
    glBindTexture( GL_TEXTURE_2D, 0 );
    return texture;
}

GLuint CompileShader( GLenum type, const char* source, std::string& error )
{
    const GLuint shader = glCreateShader( type );
    glShaderSource( shader, 1, &source, nullptr );
    glCompileShader( shader );

    GLint compiled = GL_FALSE;
    glGetShaderiv( shader, GL_COMPILE_STATUS, &compiled );
    if ( compiled == GL_TRUE )
        return shader;

    GLint logLength = 0;
    glGetShaderiv( shader, GL_INFO_LOG_LENGTH, &logLength );
    std::string log( std::size_t( std::max( 0, logLength ) ), '\0' );
    glGetShaderInfoLog( shader, logLength, nullptr, log.data() );
    glDeleteShader( shader );
    error = log;
    return 0;
}

GLuint LinkProgram( const char* vs, const char* fs, std::string& error )
{
    const GLuint vert = CompileShader( GL_VERTEX_SHADER, vs, error );
    if ( !vert )
        return 0;

    const GLuint frag = CompileShader( GL_FRAGMENT_SHADER, fs, error );
    if ( !frag )
    {
        glDeleteShader( vert );
        return 0;
    }

    const GLuint program = glCreateProgram();
    glAttachShader( program, vert );
    glAttachShader( program, frag );
    glLinkProgram( program );

    glDeleteShader( vert );
    glDeleteShader( frag );

    GLint linked = GL_FALSE;
    glGetProgramiv( program, GL_LINK_STATUS, &linked );
    if ( linked == GL_TRUE )
        return program;

    GLint logLength = 0;
    glGetProgramiv( program, GL_INFO_LOG_LENGTH, &logLength );
    std::string log( std::size_t( std::max( 0, logLength ) ), '\0' );
    glGetProgramInfoLog( program, logLength, nullptr, log.data() );
    glDeleteProgram( program );
    error = log;
    return 0;
}

bool UploadColoredMesh( const ColoredMeshData& mesh, GpuMesh& gpu )
{
    return UploadGpuMesh_( mesh.vertices, mesh.indices, gpu );
}

bool UploadTexturedMesh( const TexturedMeshData& mesh, GpuTexturedMesh& gpu )
{
    return UploadGpuTexturedMesh_( mesh.vertices, mesh.indices, gpu );
}

bool EnsurePointChunkGpu( SceneObject& object, std::size_t chunkIndex, std::size_t stride )
{
    if ( object.kind != DataKind::PointCloud || chunkIndex >= object.pointChunks.size() )
        return false;
    if ( object.pointChunkGpus.size() != object.pointChunks.size() )
        object.pointChunkGpus.resize( object.pointChunks.size() );

    auto& chunkGpu = object.pointChunkGpus[chunkIndex];
    const auto& chunk = object.pointChunks[chunkIndex];
    if ( !chunkGpu.gpu.vao || chunkGpu.uploadedStride != stride )
    {
        const auto sampledChunk = BuildPointChunkVertices_( object, chunk, stride );
        chunkGpu.uploadedPointCount = sampledChunk.size();
        chunkGpu.uploadedStride = stride;
        chunkGpu.gpuBytes = sampledChunk.size() * sizeof( Vertex );
        if ( sampledChunk.empty() )
        {
            DeleteGpuMesh( chunkGpu.gpu );
        }
        else
        {
            UploadGpuMesh_( sampledChunk, {}, chunkGpu.gpu );
        }
    }
    if ( !chunkGpu.gpu.vao )
        return false;
    chunkGpu.lastTouchedTick = gPointChunkUseTick++;
    return true;
}

bool UploadSceneObject( SceneObject& object, std::size_t maxTexturedSubmeshes )
{
    if ( object.kind == DataKind::TexturedMesh )
    {
        bool anyUploaded = false;
        std::size_t uploadedSubmeshes = 0;
        std::size_t residentSubmeshes = 0;
        std::size_t totalSubmeshes = 0;
        for ( auto& submesh : object.texturedSubmeshes )
        {
            const TexturedMeshData* uploadMesh = &submesh.mesh;
            if ( uploadMesh->vertices.empty() || uploadMesh->indices.empty() )
                continue;
            ++totalSubmeshes;

            const bool alreadyResident = submesh.gpu.texture != 0 && submesh.gpu.vao != 0;
            if ( alreadyResident )
            {
                ++residentSubmeshes;
                continue;
            }

            if ( uploadedSubmeshes >= maxTexturedSubmeshes )
                continue;

            std::size_t textureBytes = submesh.gpu.texture ? submesh.textureBytes : 0u;
            if ( !submesh.gpu.texture )
            {
                if ( !submesh.decodedTexture.pixels.empty() )
                {
                    submesh.gpu.texture = UploadTexture( submesh.decodedTexture );
                    textureBytes = std::size_t( submesh.decodedTexture.width ) * std::size_t( submesh.decodedTexture.height ) * 4u;
                    submesh.textureBytes = textureBytes;
                    submesh.decodedTexture = {};
                }
                else
                {
                    PngImage image;
                    std::string error;
                    if ( LoadImageRgba( submesh.texturePath, image, error ) )
                    {
                        submesh.gpu.texture = UploadTexture( image );
                        textureBytes = std::size_t( image.width ) * std::size_t( image.height ) * 4u;
                        submesh.textureBytes = textureBytes;
                    }
                }
            }

            if ( !submesh.gpu.texture )
                continue;

            if ( submesh.gpu.vao || UploadGpuTexturedMesh_( uploadMesh->vertices, uploadMesh->indices, submesh.gpu ) )
            {
                submesh.gpuBytes = textureBytes +
                    uploadMesh->vertices.size() * sizeof( TexturedVertex ) +
                    uploadMesh->indices.size() * sizeof( uint32_t );
                submesh.lastTouchedTick = gTexturedMeshUseTick++;
                ++residentSubmeshes;
                ++uploadedSubmeshes;
                anyUploaded = true;
            }
        }

        object.gpuUploadPending = residentSubmeshes < totalSubmeshes;
        object.renderedPointCount = residentSubmeshes;
        return anyUploaded;
    }

    if ( object.kind == DataKind::PointCloud )
    {
        const std::size_t stride = std::max<std::size_t>( object.renderDiscretization, 1u );
        object.renderedChunkCount = 0;
        if ( !object.pointChunks.empty() )
        {
            if ( object.pointChunkGpus.size() != object.pointChunks.size() )
                object.pointChunkGpus.resize( object.pointChunks.size() );

            object.renderedPointCount = 0;
            for ( const std::size_t chunkIndex : object.activePointChunks )
            {
                if ( !EnsurePointChunkGpu( object, chunkIndex, stride ) )
                    continue;
                auto& chunkGpu = object.pointChunkGpus[chunkIndex];
                ++object.renderedChunkCount;
                object.renderedPointCount += chunkGpu.uploadedPointCount;
            }
            object.gpu.indexCount = GLsizei( object.renderedPointCount );
            return true;
        }

        std::vector<Vertex> sampled;
        sampled.reserve( ( object.pointPositions.size() + stride - 1u ) / stride );
        for ( std::size_t i = 0; i < object.pointPositions.size(); i += stride )
        {
            Vertex vertex;
            vertex.position = object.pointPositions[i];
            if ( i < object.pointColors.size() )
            {
                const glm::u8vec4 color = object.pointColors[i];
                vertex.color = glm::vec4(
                    float( color.r ) / 255.0f,
                    float( color.g ) / 255.0f,
                    float( color.b ) / 255.0f,
                    float( color.a ) / 255.0f );
            }
            sampled.push_back( vertex );
        }
        object.renderedChunkCount = object.pointChunks.empty() ? 0u : object.pointChunks.size();
        object.renderedPointCount = sampled.size();
        if ( sampled.empty() )
        {
            DeleteGpuMesh( object.gpu );
            return true;
        }
        return UploadGpuMesh_( sampled, {}, object.gpu );
    }

    object.renderedPointCount = object.vertices.size();
    return UploadGpuMesh_( object.vertices, object.indices, object.gpu );
}

void DeleteGpuMesh( GpuMesh& gpu )
{
    if ( gpu.vao )
        glDeleteVertexArrays( 1, &gpu.vao );
    if ( gpu.vbo )
        glDeleteBuffers( 1, &gpu.vbo );
    if ( gpu.ebo )
        glDeleteBuffers( 1, &gpu.ebo );
    gpu = {};
}

void DeleteGpuTexturedMesh( GpuTexturedMesh& gpu )
{
    if ( gpu.vao )
        glDeleteVertexArrays( 1, &gpu.vao );
    if ( gpu.vbo )
        glDeleteBuffers( 1, &gpu.vbo );
    if ( gpu.ebo )
        glDeleteBuffers( 1, &gpu.ebo );
    if ( gpu.texture )
        glDeleteTextures( 1, &gpu.texture );
    gpu = {};
}

void DeleteSceneObjectGpu( SceneObject& object )
{
    object.gpuUploadPending = false;
    DeleteGpuMesh( object.gpu );
    for ( auto& submesh : object.texturedSubmeshes )
    {
        DeleteGpuTexturedMesh( submesh.gpu );
        submesh.textureBytes = 0;
        submesh.gpuBytes = 0;
        submesh.lastTouchedTick = 0;
    }
    for ( auto& chunkGpu : object.pointChunkGpus )
    {
        DeleteGpuMesh( chunkGpu.gpu );
        chunkGpu.uploadedPointCount = 0;
        chunkGpu.gpuBytes = 0;
        chunkGpu.lastTouchedTick = 0;
    }
    object.pointChunkGpus.clear();
}

} // namespace ms
