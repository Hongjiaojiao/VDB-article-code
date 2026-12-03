#include "ms/LocalVdbService.h"

#include <json/json.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <system_error>
#include <thread>
#include <tuple>

#include <fcntl.h>
#include <sys/file.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace fs = std::filesystem;

namespace ms
{
namespace
{

struct ProcessResult
{
    bool started{ false };
    bool canceled{ false };
    int exitCode{ -1 };
    std::string error;
};

class MapFileLock
{
public:
    MapFileLock() = default;
    MapFileLock( const MapFileLock& ) = delete;
    MapFileLock& operator=( const MapFileLock& ) = delete;
    ~MapFileLock()
    {
        if ( fd_ >= 0 )
        {
            ::flock( fd_, LOCK_UN );
            ::close( fd_ );
        }
    }

    bool acquire( const fs::path& databaseRoot,
                  const std::string& mapId,
                  const std::string& versionId,
                  bool exclusive,
                  std::string& error )
    {
        std::error_code ec;
        const fs::path directory = databaseRoot / ".locks" / mapId;
        fs::create_directories( directory, ec );
        if ( ec )
        {
            error = ec.message();
            return false;
        }
        const fs::path path = directory / ( versionId + ".lock" );
        fd_ = ::open( path.c_str(), O_CREAT | O_RDWR, 0644 );
        if ( fd_ < 0 || ::flock( fd_, exclusive ? LOCK_EX : LOCK_SH ) != 0 )
        {
            if ( fd_ >= 0 )
                ::close( fd_ );
            fd_ = -1;
            error = "cannot acquire map-version file lock: " + path.string();
            return false;
        }
        return true;
    }

private:
    int fd_{ -1 };
};

std::string YamlQuote( const std::string& value )
{
    std::string quoted = "'";
    for ( const char c : value )
        quoted += c == '\'' ? "''" : std::string( 1, c );
    return quoted + "'";
}

bool ReadJson( const fs::path& path, Json::Value& root, std::string& error )
{
    std::ifstream input( path );
    if ( !input )
    {
        error = "cannot open " + path.string();
        return false;
    }
    Json::CharReaderBuilder builder;
    return Json::parseFromStream( builder, input, &root, &error );
}

bool WriteJsonAtomic( const fs::path& path, const Json::Value& root, std::string& error )
{
    std::error_code ec;
    fs::create_directories( path.parent_path(), ec );
    if ( ec )
    {
        error = ec.message();
        return false;
    }
    const fs::path temporary = path.string() + ".tmp";
    std::ofstream output( temporary );
    if ( !output )
    {
        error = "cannot write " + temporary.string();
        return false;
    }
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "  ";
    output << Json::writeString( builder, root ) << '\n';
    output.close();
    if ( !output )
    {
        error = "failed while writing " + temporary.string();
        return false;
    }
    fs::rename( temporary, path, ec );
    if ( ec )
    {
        fs::remove( temporary );
        error = ec.message();
        return false;
    }
    return true;
}

std::string ReadTextFile( const fs::path& path )
{
    std::ifstream input( path );
    if ( !input )
        return {};
    std::ostringstream text;
    text << input.rdbuf();
    return text.str();
}

std::string UniqueTaskId( const char* prefix )
{
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto micros = std::chrono::duration_cast<std::chrono::microseconds>( now ).count();
    return std::string( prefix ) + "_" + std::to_string( micros ) + "_" +
        std::to_string( static_cast<long long>( ::getpid() ) );
}

ProcessResult RunTool( const fs::path& executable,
                       const fs::path& config,
                       const fs::path& log,
                       float progress,
                       const std::string& detail,
                       const LocalVdbProgressCallback& callback )
{
    ProcessResult result;
    std::error_code ec;
    if ( !fs::is_regular_file( executable, ec ) )
    {
        result.error = "local executable not found: " + executable.string();
        return result;
    }
    fs::create_directories( log.parent_path(), ec );
    if ( ec )
    {
        result.error = ec.message();
        return result;
    }

    const pid_t child = ::fork();
    if ( child < 0 )
    {
        result.error = "failed to start local process";
        return result;
    }
    if ( child == 0 )
    {
        const int logFd = ::open( log.c_str(), O_CREAT | O_WRONLY | O_TRUNC, 0644 );
        if ( logFd >= 0 )
        {
            ::dup2( logFd, STDOUT_FILENO );
            ::dup2( logFd, STDERR_FILENO );
            ::close( logFd );
        }
        ::execl( executable.c_str(), executable.c_str(), "--config", config.c_str(),
                 static_cast<char*>( nullptr ) );
        ::_exit( 127 );
    }

    result.started = true;
    int status = 0;
    for ( ;; )
    {
        const pid_t waited = ::waitpid( child, &status, WNOHANG );
        if ( waited == child )
            break;
        if ( waited < 0 )
        {
            result.error = "failed while waiting for local process";
            return result;
        }
        if ( callback && !callback( progress, detail ) )
        {
            ::kill( child, SIGTERM );
            ::waitpid( child, &status, 0 );
            result.canceled = true;
            return result;
        }
        std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
    }
    result.exitCode = WIFEXITED( status ) ? WEXITSTATUS( status ) : -1;
    return result;
}

bool HasVdbFile( const fs::path& directory )
{
    std::error_code ec;
    for ( fs::recursive_directory_iterator it(
              directory, fs::directory_options::skip_permission_denied, ec ), end;
          !ec && it != end; it.increment( ec ) )
    {
        if ( it->is_regular_file( ec ) && it->path().extension() == ".vdb" )
            return true;
    }
    return false;
}

bool SafeIdentifier( const std::string& value )
{
    if ( value.empty() || value == "." || value == ".." )
        return false;
    return std::all_of( value.begin(), value.end(), []( unsigned char c )
    {
        return std::isalnum( c ) || c == '_' || c == '-' || c == '.';
    } );
}

fs::path DefaultBuildExecutable()
{
    return fs::path( MINESCENE_PROJECT_ROOT ).parent_path() /
        "build/initial_vdb_builder/build_initial_vdb";
}

fs::path DefaultQueryExecutable()
{
    return fs::path( MINESCENE_PROJECT_ROOT ).parent_path() /
        "build/vdb_query/query_vdb_map";
}

void FillBoundsFromTiles( LocalMapInfo& map )
{
    if ( map.hasBounds || map.storageMode != "tiled" || map.tiles.empty() ||
         map.tileSizeX <= 0.0 || map.tileSizeY <= 0.0 )
        return;
    auto minX = map.tiles.front().x;
    auto maxX = minX;
    auto minY = map.tiles.front().y;
    auto maxY = minY;
    for ( const auto& tile : map.tiles )
    {
        minX = std::min( minX, tile.x );
        maxX = std::max( maxX, tile.x );
        minY = std::min( minY, tile.y );
        maxY = std::max( maxY, tile.y );
    }
    map.minX = static_cast<double>( minX ) * map.tileSizeX;
    map.maxX = static_cast<double>( maxX + 1 ) * map.tileSizeX;
    map.minY = static_cast<double>( minY ) * map.tileSizeY;
    map.maxY = static_cast<double>( maxY + 1 ) * map.tileSizeY;
    map.hasBounds = true;
}

} // namespace

InitialMapBuildResult RunLocalInitialMapBuild(
    const InitialMapBuildRequest& request,
    const LocalVdbProgressCallback& progressCallback )
{
    InitialMapBuildResult result;
    std::error_code ec;
    if ( !SafeIdentifier( request.mapId ) || !SafeIdentifier( request.versionId ) )
    {
        result.errorCode = "INVALID_MAP_VERSION";
        result.message = "Invalid map or version identifier.";
        return result;
    }
    if ( !fs::is_regular_file( request.pointCloudPath, ec ) ||
         fs::file_size( request.pointCloudPath, ec ) == 0 || ec )
    {
        result.errorCode = "INVALID_INPUT_FILE";
        result.message = "Point-cloud file does not exist or is empty.";
        return result;
    }
    if ( request.databaseRoot.empty() )
    {
        result.errorCode = "INVALID_DATABASE_ROOT";
        result.message = "Local VDB database directory is empty.";
        return result;
    }

    MapFileLock mapLock;
    std::string lockError;
    if ( !mapLock.acquire(
             request.databaseRoot, request.mapId, request.versionId, true, lockError ) )
    {
        result.errorCode = "MAP_LOCK_FAILED";
        result.message = lockError;
        return result;
    }

    result.taskId = UniqueTaskId( "initial_build" );
    const fs::path taskRoot = request.databaseRoot / ".minescene_tasks" / result.taskId;
    const fs::path stagingRoot = taskRoot / "staging";
    const fs::path stagingVersion = stagingRoot / request.mapId / "versions" / request.versionId;
    const fs::path finalVersion = request.databaseRoot / request.mapId / "versions" / request.versionId;
    if ( fs::exists( finalVersion, ec ) )
    {
        result.errorCode = "MAP_VERSION_EXISTS";
        result.message = "Target map version already exists.";
        return result;
    }
    fs::create_directories( taskRoot, ec );
    if ( ec )
    {
        result.errorCode = "TASK_DIRECTORY_ERROR";
        result.message = ec.message();
        return result;
    }

    const fs::path configPath = taskRoot / "initial_build.yaml";
    const fs::path logPath = taskRoot / "initial_build.log";
    std::ofstream config( configPath );
    config << std::setprecision( 17 )
        << "map:\n  map_id: " << YamlQuote( request.mapId )
        << "\n  version_id: " << YamlQuote( request.versionId )
        << "\ninput:\n  pointcloud_path: " << YamlQuote( request.pointCloudPath.string() )
        << "\n  format: 'auto'\noutput:\n  root_dir: " << YamlQuote( stagingRoot.string() )
        << "\n  storage_mode: " << YamlQuote( request.storageMode )
        << "\nvdb:\n  voxel_size: " << request.voxelSize
        << "\n  grid_name: points\ncoordinate:\n  mode: openvdb_transform"
        << "\n  origin_x: " << request.originX
        << "\n  origin_y: " << request.originY
        << "\n  origin_z: " << request.originZ
        << "\nattributes:\n  rgb_default: {r: 255, g: 255, b: 255}"
        << "\ntiling:\n  tile_size_x_meter: " << request.tileSizeX
        << "\n  tile_size_y_meter: " << request.tileSizeY << '\n';
    config.close();
    if ( !config )
    {
        result.errorCode = "CONFIG_WRITE_FAILED";
        result.message = "Failed to write local initial-build configuration.";
        return result;
    }
    if ( progressCallback && !progressCallback( 0.05f, "Starting local initial VDB build..." ) )
    {
        result.canceled = true;
        result.message = "Local initial-map build canceled.";
        return result;
    }
    const ProcessResult process = RunTool(
        request.buildExecutable.empty() ? DefaultBuildExecutable() : request.buildExecutable,
        configPath, logPath, 0.45f, "Building local initial VDB map...", progressCallback );
    if ( process.canceled )
    {
        result.canceled = true;
        result.message = "Local initial-map build canceled.";
        return result;
    }
    if ( !process.started || process.exitCode != 0 )
    {
        result.errorCode = "INITIAL_BUILD_FAILED";
        result.message = process.error.empty()
            ? "Local initial VDB builder failed; see " + logPath.string()
            : process.error;
        return result;
    }
    if ( !fs::is_regular_file( stagingVersion / "metadata.json", ec ) ||
         !fs::is_regular_file( stagingVersion / "manifest.json", ec ) ||
         !fs::is_regular_file( stagingVersion / "build_report.json", ec ) ||
         !HasVdbFile( stagingVersion ) )
    {
        result.errorCode = "INITIAL_BUILD_ARTIFACT_MISSING";
        result.message = "Local builder did not produce a complete map version.";
        return result;
    }
    Json::Value metadata;
    Json::Value manifest;
    Json::Value buildReport;
    std::string artifactError;
    if ( !ReadJson( stagingVersion / "metadata.json", metadata, artifactError ) ||
         !ReadJson( stagingVersion / "manifest.json", manifest, artifactError ) ||
         !ReadJson( stagingVersion / "build_report.json", buildReport, artifactError ) ||
         metadata.get( "map_id", "" ).asString() != request.mapId ||
         metadata.get( "version_id", "" ).asString() != request.versionId ||
         manifest.get( "map_id", "" ).asString() != request.mapId ||
         buildReport.get( "status", "" ).asString() != "success" )
    {
        result.errorCode = "INITIAL_BUILD_ARTIFACT_INVALID";
        result.message = "Local builder produced invalid map metadata: " + artifactError;
        return result;
    }
    buildReport["output_dir"] = finalVersion.string();
    if ( !WriteJsonAtomic(
             stagingVersion / "build_report.json", buildReport, artifactError ) )
    {
        result.errorCode = "INITIAL_BUILD_REPORT_REWRITE_FAILED";
        result.message = artifactError;
        return result;
    }
    fs::create_directories( finalVersion.parent_path(), ec );
    if ( ec || fs::exists( finalVersion, ec ) )
    {
        result.errorCode = "MAP_PUBLISH_FAILED";
        result.message = ec ? ec.message() : "Target map version appeared before publish.";
        return result;
    }
    fs::rename( stagingVersion, finalVersion, ec );
    if ( ec )
    {
        result.errorCode = "MAP_PUBLISH_FAILED";
        result.message = ec.message();
        return result;
    }
    result.ok = true;
    result.message = "Local initial VDB map built successfully.";
    if ( progressCallback )
        progressCallback( 1.0f, result.message );
    return result;
}

LocalMapCatalogResult ScanLocalMapCatalog( const fs::path& databaseRoot )
{
    LocalMapCatalogResult result;
    std::error_code ec;
    if ( !fs::is_directory( databaseRoot, ec ) )
    {
        result.errorCode = "INVALID_DATABASE_ROOT";
        result.message = "Local VDB database directory does not exist: " + databaseRoot.string();
        return result;
    }
    for ( const auto& mapEntry : fs::directory_iterator(
              databaseRoot, fs::directory_options::skip_permission_denied, ec ) )
    {
        if ( ec || !mapEntry.is_directory() )
            continue;
        const std::string mapId = mapEntry.path().filename().string();
        const fs::path versionsRoot = mapEntry.path() / "versions";
        if ( !SafeIdentifier( mapId ) || !fs::is_directory( versionsRoot, ec ) )
        {
            ec.clear();
            continue;
        }
        for ( const auto& versionEntry : fs::directory_iterator(
                  versionsRoot, fs::directory_options::skip_permission_denied, ec ) )
        {
            if ( ec || !versionEntry.is_directory() )
                continue;
            const std::string versionId = versionEntry.path().filename().string();
            Json::Value metadata;
            Json::Value manifest;
            Json::Value report;
            std::string error;
            if ( !SafeIdentifier( versionId ) ||
                 !ReadJson( versionEntry.path() / "metadata.json", metadata, error ) ||
                 !ReadJson( versionEntry.path() / "manifest.json", manifest, error ) ||
                 !ReadJson( versionEntry.path() / "build_report.json", report, error ) ||
                 metadata.get( "map_id", "" ).asString() != mapId ||
                 metadata.get( "version_id", "" ).asString() != versionId ||
                 manifest.get( "map_id", "" ).asString() != mapId )
                continue;

            LocalMapInfo map;
            map.mapId = mapId;
            map.versionId = versionId;
            map.storageMode = metadata.get( "storage_mode", "single" ).asString();
            map.voxelSize = metadata.get( "voxel_size", 0.0 ).asDouble();
            map.tileSizeX = metadata["tiling"].get( "tile_size_x_meter", 100.0 ).asDouble();
            map.tileSizeY = metadata["tiling"].get( "tile_size_y_meter", 100.0 ).asDouble();
            map.initialTime = report["initial_state"].get( "time_begin", 0.0 ).asDouble();
            map.latestTime = std::max(
                map.initialTime, metadata.get( "last_update_time", 0.0 ).asDouble() );
            for ( const auto& update : metadata["update_history"] )
                map.latestTime = std::max(
                    map.latestTime, update.get( "update_time", 0.0 ).asDouble() );
            map.updateCount = metadata.get( "update_count", Json::UInt64( 0 ) ).asUInt64();

            for ( const auto& version : manifest["versions"] )
            {
                if ( version.get( "version_id", "" ).asString() != versionId )
                    continue;
                for ( const auto& tileValue : version["tiles"] )
                {
                    const Json::Value& key = tileValue["tile_key"];
                    if ( !key.isArray() || key.size() != 2 )
                        continue;
                    LocalMapTile tile;
                    tile.x = key[0].asInt64();
                    tile.y = key[1].asInt64();
                    tile.path = tileValue.get( "path", "" ).asString();
                    tile.fileExists = fs::is_regular_file( versionEntry.path() / tile.path, ec );
                    ec.clear();
                    map.tiles.push_back( std::move( tile ) );
                }
                break;
            }
            const Json::Value& voxelBounds = metadata["voxel_bounds"];
            if ( voxelBounds.isObject() && map.voxelSize > 0.0 )
            {
                const Json::Value& coordinate = metadata["coordinate"];
                map.minX = coordinate.get( "origin_x", 0.0 ).asDouble() +
                    voxelBounds.get( "min_x", 0 ).asDouble() * map.voxelSize;
                map.maxX = coordinate.get( "origin_x", 0.0 ).asDouble() +
                    voxelBounds.get( "max_x", 0 ).asDouble() * map.voxelSize;
                map.minY = coordinate.get( "origin_y", 0.0 ).asDouble() +
                    voxelBounds.get( "min_y", 0 ).asDouble() * map.voxelSize;
                map.maxY = coordinate.get( "origin_y", 0.0 ).asDouble() +
                    voxelBounds.get( "max_y", 0 ).asDouble() * map.voxelSize;
                map.hasBounds = std::isfinite( map.minX ) && std::isfinite( map.maxX ) &&
                    std::isfinite( map.minY ) && std::isfinite( map.maxY ) &&
                    map.minX <= map.maxX && map.minY <= map.maxY;
            }
            FillBoundsFromTiles( map );
            result.maps.push_back( std::move( map ) );
        }
    }
    if ( ec )
    {
        result.errorCode = "DATABASE_SCAN_FAILED";
        result.message = ec.message();
        return result;
    }
    std::sort( result.maps.begin(), result.maps.end(), []( const auto& left, const auto& right )
    {
        return std::tie( left.mapId, left.versionId ) < std::tie( right.mapId, right.versionId );
    } );
    result.ok = true;
    result.message = "Local VDB map catalog loaded.";
    return result;
}

LocalUpdateWindowSettingsResult ReadLocalUpdateWindowSettings( const fs::path& backendTaskRoot )
{
    LocalUpdateWindowSettingsResult result;
    const fs::path windowsRoot = backendTaskRoot / "update_windows";
    const fs::path settingsPath = windowsRoot / "settings.json";
    std::error_code ec;
    if ( fs::is_regular_file( settingsPath, ec ) )
    {
        Json::Value settings;
        std::string error;
        if ( !ReadJson( settingsPath, settings, error ) )
        {
            result.errorCode = "WINDOW_SETTINGS_READ_FAILED";
            result.message = error;
            return result;
        }
        result.durationMinutes = settings.get( "duration_minutes", 10 ).asInt();
    }
    if ( result.durationMinutes < 10 || result.durationMinutes > 60 ||
         result.durationMinutes % 5 != 0 )
    {
        result.errorCode = "INVALID_WINDOW_SETTINGS";
        result.message = "Stored update-window duration is invalid.";
        return result;
    }
    if ( fs::is_directory( windowsRoot, ec ) )
    {
        for ( fs::recursive_directory_iterator it(
                  windowsRoot, fs::directory_options::skip_permission_denied, ec ), end;
              !ec && it != end; it.increment( ec ) )
        {
            if ( !it->is_regular_file( ec ) || it->path().filename() != "window.json" )
                continue;
            Json::Value window;
            std::string error;
            if ( ReadJson( it->path(), window, error ) )
            {
                const std::string status = window.get( "status", "" ).asString();
                if ( status == "collecting" || status == "updating" )
                    ++result.activeWindowCount;
            }
        }
    }
    result.ok = true;
    result.message = "Local update-window settings loaded.";
    return result;
}

LocalUpdateWindowSettingsResult WriteLocalUpdateWindowDuration(
    const fs::path& backendTaskRoot,
    int durationMinutes )
{
    LocalUpdateWindowSettingsResult result;
    if ( durationMinutes < 10 || durationMinutes > 60 || durationMinutes % 5 != 0 )
    {
        result.errorCode = "INVALID_WINDOW_DURATION";
        result.message = "Duration must be 10..60 minutes in 5-minute steps.";
        return result;
    }
    Json::Value settings( Json::objectValue );
    settings["schema_version"] = "backend_update_window_settings_v1";
    settings["duration_minutes"] = durationMinutes;
    std::string error;
    if ( !WriteJsonAtomic(
             backendTaskRoot / "update_windows" / "settings.json", settings, error ) )
    {
        result.errorCode = "WINDOW_SETTINGS_WRITE_FAILED";
        result.message = error;
        return result;
    }
    result = ReadLocalUpdateWindowSettings( backendTaskRoot );
    if ( result.ok )
        result.message = "Update-window duration saved locally.";
    return result;
}

LocalBackendStatusResult ReadLocalBackendStatus( const fs::path& backendTaskRoot )
{
    LocalBackendStatusResult result;
    Json::Value root;
    std::string error;
    const fs::path statusPath = backendTaskRoot / "status" / "current.json";
    if ( !ReadJson( statusPath, root, error ) )
    {
        result.errorCode = "BACKEND_STATUS_NOT_AVAILABLE";
        result.message = error;
        return result;
    }
    if ( root.get( "schema_version", "" ).asString() != "backend_runtime_status_v1" )
    {
        result.errorCode = "BACKEND_STATUS_SCHEMA_INVALID";
        result.message = "Unsupported backend status schema.";
        return result;
    }
    result.serviceStatus = root.get( "service_status", "unknown" ).asString();
    result.generatedTime = root.get( "generated_time", 0.0 ).asDouble();
    result.windowDurationMinutes = root.get( "window_duration_minutes", 10 ).asInt();
    result.uploadingFileCount = root.get( "uploading_file_count", Json::UInt64( 0 ) ).asUInt64();
    result.readyFileCount = root.get( "ready_file_count", Json::UInt64( 0 ) ).asUInt64();
    for ( const auto& value : root["windows"] )
    {
        LocalBackendWindowStatus window;
        window.windowId = value.get( "window_id", "" ).asString();
        window.mapId = value.get( "map_id", "" ).asString();
        window.versionId = value.get( "version_id", "" ).asString();
        window.status = value.get( "status", "" ).asString();
        window.taskId = value.get( "task_id", "" ).asString();
        window.errorMessage = value.get( "error_message", "" ).asString();
        window.startTime = value.get( "start_time", 0.0 ).asDouble();
        window.endTime = value.get( "end_time", 0.0 ).asDouble();
        window.addedFileCount = value.get( "added_file_count", Json::UInt64( 0 ) ).asUInt64();
        window.removedFileCount = value.get( "removed_file_count", Json::UInt64( 0 ) ).asUInt64();
        for ( const auto& batchValue : value["batches"] )
        {
            LocalBackendBatchStatus batch;
            batch.receiptId = batchValue.get( "receipt_id", "" ).asString();
            batch.vehicleId = batchValue.get( "vehicle_id", "" ).asString();
            batch.status = batchValue.get( "status", "" ).asString();
            batch.addedFileCount = batchValue.get( "added_file_count", Json::UInt64( 0 ) ).asUInt64();
            batch.removedFileCount = batchValue.get( "removed_file_count", Json::UInt64( 0 ) ).asUInt64();
            window.batches.push_back( std::move( batch ) );
        }
        result.windows.push_back( std::move( window ) );
    }
    result.ok = true;
    result.message = "Local backend status loaded.";
    return result;
}

LocalHistoryQueryResult RunLocalHistoryQuery(
    const LocalHistoryQueryRequest& request,
    const LocalVdbProgressCallback& progressCallback )
{
    LocalHistoryQueryResult result;
    result.outputPath = request.outputPath;
    result.reportPath = request.reportPath;
    const auto started = std::chrono::steady_clock::now();
    const fs::path versionRoot = request.databaseRoot / request.mapId /
        "versions" / request.versionId;
    std::error_code ec;
    if ( !fs::is_regular_file( versionRoot / "metadata.json", ec ) ||
         !fs::is_regular_file( versionRoot / "manifest.json", ec ) )
    {
        result.errorCode = "MAP_VERSION_NOT_FOUND";
        result.message = "Local VDB map version is incomplete or missing.";
        return result;
    }
    MapFileLock mapLock;
    std::string lockError;
    if ( !mapLock.acquire(
             request.databaseRoot, request.mapId, request.versionId, false, lockError ) )
    {
        result.errorCode = "MAP_LOCK_FAILED";
        result.message = lockError;
        return result;
    }
    fs::create_directories( request.outputPath.parent_path(), ec );
    if ( ec )
    {
        result.errorCode = "OUTPUT_DIRECTORY_ERROR";
        result.message = ec.message();
        return result;
    }
    const std::string taskId = UniqueTaskId( "history_query" );
    const fs::path taskRoot = request.databaseRoot / ".minescene_tasks" / taskId;
    fs::create_directories( taskRoot, ec );
    if ( ec )
    {
        result.errorCode = "TASK_DIRECTORY_ERROR";
        result.message = ec.message();
        return result;
    }
    const fs::path temporaryOutput = taskRoot / "query_result.ply";
    const fs::path temporaryReport = taskRoot / "query_report.json";
    const fs::path configPath = taskRoot / "history_query.yaml";
    const fs::path logPath = taskRoot / "history_query.log";
    std::ofstream config( configPath );
    config << std::setprecision( 17 )
        << "map:\n  map_id: " << YamlQuote( request.mapId )
        << "\n  version_id: " << YamlQuote( request.versionId )
        << "\ndatabase:\n  root_dir: " << YamlQuote( request.databaseRoot.string() )
        << "\nquery:\n  type: " << request.queryType
        << "\n  time_mode: exact_timestamp"
        << "\n  query_time_timestamp: " << request.timestamp
        << "\nlocal_xy:\n  min_x: " << request.minX
        << "\n  max_x: " << request.maxX
        << "\n  min_y: " << request.minY
        << "\n  max_y: " << request.maxY
        << "\ntile_list:\n  tiles:";
    if ( request.tiles.empty() )
        config << " []\n";
    else
    {
        config << '\n';
        for ( const auto& [x, y] : request.tiles )
            config << "    - [" << x << ", " << y << "]\n";
    }
    config << "local_prior_map:\n  center_source: manual\n  center_x: 0\n"
        << "  center_y: 0\n  center_z: 0\n  frame_id: 'map'\n  radius_meter: 100\n"
        << "output:\n  format: binary_ply\n  path: " << YamlQuote( temporaryOutput.string() )
        << "\n  streaming: true"
        << "\nreport:\n  path: " << YamlQuote( temporaryReport.string() ) << '\n';
    config.close();
    if ( !config )
    {
        result.errorCode = "CONFIG_WRITE_FAILED";
        result.message = "Failed to write local query configuration.";
        return result;
    }
    if ( progressCallback && !progressCallback( 0.05f, "Starting local history query..." ) )
    {
        result.canceled = true;
        result.message = "Local history query canceled.";
        return result;
    }
    const ProcessResult process = RunTool(
        request.queryExecutable.empty() ? DefaultQueryExecutable() : request.queryExecutable,
        configPath, logPath, 0.50f, "Querying local VDB history...", progressCallback );
    result.processLog = ReadTextFile( logPath );
    if ( process.canceled )
    {
        result.canceled = true;
        result.message = "Local history query canceled.";
        return result;
    }
    if ( !process.started || process.exitCode != 0 ||
         !fs::is_regular_file( temporaryOutput, ec ) ||
         !fs::is_regular_file( temporaryReport, ec ) )
    {
        result.errorCode = "HISTORY_QUERY_FAILED";
        result.message = process.error.empty()
            ? "Local VDB query failed; see " + logPath.string()
            : process.error;
        return result;
    }
    Json::Value report;
    std::string reportError;
    if ( !ReadJson( temporaryReport, report, reportError ) ||
         report.get( "status", "" ).asString() != "success" )
    {
        result.errorCode = "QUERY_REPORT_INVALID";
        result.message = "Local query report is invalid: " + reportError;
        return result;
    }
    fs::rename( temporaryOutput, request.outputPath, ec );
    if ( ec )
    {
        fs::copy_file( temporaryOutput, request.outputPath,
                       fs::copy_options::overwrite_existing, ec );
        if ( !ec ) fs::remove( temporaryOutput, ec );
    }
    if ( ec )
    {
        result.errorCode = "QUERY_OUTPUT_PUBLISH_FAILED";
        result.message = ec.message();
        return result;
    }
    ec.clear();
    fs::rename( temporaryReport, request.reportPath, ec );
    if ( ec )
    {
        fs::copy_file( temporaryReport, request.reportPath,
                       fs::copy_options::overwrite_existing, ec );
        if ( !ec ) fs::remove( temporaryReport, ec );
    }
    if ( ec )
    {
        result.errorCode = "QUERY_REPORT_PUBLISH_FAILED";
        result.message = ec.message();
        return result;
    }
    result.elapsedSeconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started ).count();
    result.ok = true;
    result.message = "Local history query completed.";
    if ( progressCallback )
        progressCallback( 1.0f, "Local query completed; loading PLY..." );
    return result;
}

} // namespace ms
