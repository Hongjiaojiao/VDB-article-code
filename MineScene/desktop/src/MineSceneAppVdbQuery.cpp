#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <json/json.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace ms
{

namespace
{

struct DateTimeFields
{
    int year{ 0 };
    int month{ 0 };
    int day{ 0 };
    int hour{ 0 };
    int minute{ 0 };
};

bool ReadJsonFile( const fs::path& path, Json::Value& root, std::string& error )
{
    std::ifstream in( path );
    if ( !in )
    {
        error = "failed to open " + path.string();
        return false;
    }

    Json::CharReaderBuilder builder;
    return Json::parseFromStream( builder, in, &root, &error );
}

std::string FormatSeconds( double seconds )
{
    std::ostringstream out;
    out << std::fixed << std::setprecision( seconds < 10.0 ? 3 : 2 ) << seconds << "s";
    return out.str();
}

std::string FormatLocalTime( double timestamp )
{
    if ( !std::isfinite( timestamp ) || timestamp <= 0.0 )
        return "-";

    const auto timeValue = static_cast<std::time_t>( std::floor( timestamp ) );
    std::tm tmValue{};
    if ( !localtime_r( &timeValue, &tmValue ) )
        return "-";

    std::ostringstream out;
    out << std::put_time( &tmValue, "%Y-%m-%d %H:%M:%S" );
    return out.str();
}

std::string FormatLocalMinuteInput( double timestamp )
{
    const auto timeValue = static_cast<std::time_t>( std::floor( timestamp ) );
    std::tm tmValue{};
    if ( !localtime_r( &timeValue, &tmValue ) )
        return {};

    std::ostringstream out;
    out << std::put_time( &tmValue, "%Y-%m-%d %H:%M" );
    return out.str();
}

std::string FileTimeStamp( const DateTimeFields& fields )
{
    std::ostringstream out;
    out << std::setfill( '0' )
        << std::setw( 4 ) << fields.year
        << std::setw( 2 ) << fields.month
        << std::setw( 2 ) << fields.day
        << "_"
        << std::setw( 2 ) << fields.hour
        << std::setw( 2 ) << fields.minute;
    return out.str();
}

std::size_t CountDateTimeDigitGroups( const std::string& input )
{
    std::size_t count = 0;
    for ( std::size_t i = 0; i < input.size(); )
    {
        if ( !std::isdigit( static_cast<unsigned char>( input[i] ) ) )
        {
            ++i;
            continue;
        }

        ++count;
        while ( i < input.size() && std::isdigit( static_cast<unsigned char>( input[i] ) ) )
            ++i;
    }
    return count;
}

bool LocalDateTimeToTimestamp(
    int year,
    int month,
    int day,
    int hour,
    int minute,
    double& timestamp,
    std::string& error )
{
    if ( year < 1970 || year > 2100 || month < 1 || month > 12 ||
         day < 1 || day > 31 || hour < 0 || hour > 23 || minute < 0 || minute > 59 )
    {
        error = "date/time fields are out of range";
        return false;
    }

    std::tm tmValue{};
    tmValue.tm_year = year - 1900;
    tmValue.tm_mon = month - 1;
    tmValue.tm_mday = day;
    tmValue.tm_hour = hour;
    tmValue.tm_min = minute;
    tmValue.tm_sec = 0;
    tmValue.tm_isdst = -1;

    const std::time_t timeValue = std::mktime( &tmValue );
    if ( timeValue == std::time_t( -1 ) )
    {
        error = "failed to convert local time to timestamp";
        return false;
    }

    std::tm check{};
    if ( !localtime_r( &timeValue, &check ) ||
         check.tm_year != year - 1900 ||
         check.tm_mon != month - 1 ||
         check.tm_mday != day ||
         check.tm_hour != hour ||
         check.tm_min != minute )
    {
        error = "invalid calendar date";
        return false;
    }

    timestamp = static_cast<double>( timeValue );
    return true;
}

bool ParseDateTimeInput( const std::string& input, DateTimeFields& fields, std::string& error )
{
    std::vector<int> values;
    std::vector<std::size_t> digitCounts;
    for ( std::size_t i = 0; i < input.size(); )
    {
        if ( !std::isdigit( static_cast<unsigned char>( input[i] ) ) )
        {
            ++i;
            continue;
        }

        int value = 0;
        const std::size_t begin = i;
        while ( i < input.size() && std::isdigit( static_cast<unsigned char>( input[i] ) ) )
        {
            value = value * 10 + int( input[i] - '0' );
            ++i;
        }
        values.push_back( value );
        digitCounts.push_back( i - begin );
    }

    if ( values.size() < 5 )
    {
        error = "请输入完整时间: YYYY-MM-DD HH:MM";
        return false;
    }
    if ( values.size() > 5 )
    {
        error = "时间格式应为 YYYY-MM-DD HH:MM";
        return false;
    }
    const std::size_t minDigits[5] = { 4, 1, 1, 1, 1 };
    const std::size_t maxDigits[5] = { 4, 2, 2, 2, 2 };
    for ( std::size_t i = 0; i < digitCounts.size(); ++i )
    {
        if ( digitCounts[i] < minDigits[i] )
        {
            error = "请输入完整时间: YYYY-MM-DD HH:MM";
            return false;
        }
        if ( digitCounts[i] > maxDigits[i] )
        {
            error = "时间格式应为 YYYY-MM-DD HH:MM";
            return false;
        }
    }

    fields.year = values[0];
    fields.month = values[1];
    fields.day = values[2];
    fields.hour = values[3];
    fields.minute = values[4];
    return true;
}

bool ResolveLocalMinuteQueryTimestamp(
    const std::string& input,
    const VdbMapInfo* map,
    double& timestamp,
    DateTimeFields* parsedFields,
    std::string& error )
{
    DateTimeFields fields;
    if ( !ParseDateTimeInput( input, fields, error ) )
        return false;

    double minuteStart = 0.0;
    if ( !LocalDateTimeToTimestamp( fields.year, fields.month, fields.day, fields.hour, fields.minute, minuteStart, error ) )
        return false;

    const double minuteEnd = minuteStart + 59.999;
    if ( map && map->hasTimeRange )
    {
        if ( minuteEnd < map->initialTime || minuteStart > map->latestTime )
        {
            error = "query minute is outside map time range";
            return false;
        }
        timestamp = std::clamp( minuteEnd, map->initialTime, map->latestTime );
        if ( parsedFields )
            *parsedFields = fields;
        return true;
    }

    timestamp = minuteEnd;
    if ( parsedFields )
        *parsedFields = fields;
    return true;
}

fs::path NormalizePath( const fs::path& path )
{
    std::error_code ec;
    const fs::path absolute = path.is_absolute() ? path : fs::absolute( path, ec );
    if ( ec )
        return path.lexically_normal();
    const fs::path canonical = fs::weakly_canonical( absolute, ec );
    return ec ? absolute.lexically_normal() : canonical;
}

bool SamePath( const fs::path& a, const fs::path& b )
{
    return NormalizePath( a ) == NormalizePath( b );
}

fs::path ReportPathForOutput( const fs::path& outputPath )
{
    fs::path reportDir = outputPath.has_parent_path() ? outputPath.parent_path() : fs::current_path();
    return reportDir / ( outputPath.stem().string() + "_report.json" );
}

void ReadQueryReport( VdbQueryResult& result )
{
    Json::Value report;
    std::string error;
    if ( !ReadJsonFile( result.reportPath, report, error ) )
    {
        if ( result.message.empty() )
            result.message = "failed to read query report: " + error;
        return;
    }

    if ( report["point_statistics"].isObject() )
        result.outputPoints = report["point_statistics"].get( "output_points", Json::UInt64( 0 ) ).asUInt64();
    else
        result.outputPoints = report["candidate_statistics"].get( "output_points", Json::UInt64( 0 ) ).asUInt64();
    result.elapsedSeconds = report["timing"].get( "overall_query_seconds", result.elapsedSeconds ).asDouble();
    if ( report.isMember( "message" ) && !report["message"].asString().empty() )
        result.message = report["message"].asString();
}

std::size_t SelectedTileCount( const VdbMapInfo& map )
{
    return std::count_if( map.tiles.begin(), map.tiles.end(), []( const VdbTileInfo& tile )
    {
        return tile.selected;
    } );
}

} // namespace

bool MineSceneApp::isVdbQueryRunning_() const
{
    if ( !vdbQueryProgress_ )
        return false;
    std::scoped_lock lock( vdbQueryProgress_->mutex );
    return vdbQueryProgress_->active;
}

void MineSceneApp::refreshVdbMaps_()
{
    if ( vdbMapCatalogFuture_.valid() &&
         vdbMapCatalogFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
    {
        vdbQueryStatusMessage_ = trc( "正在读取本地 VDB 地图目录...", "Loading local VDB map catalog..." );
        return;
    }
    if ( vdbMapCatalogFuture_.valid() )
        vdbMapCatalogFuture_.get();

    vdbMapsScanned_ = true;
    vdbQueryStatusMessage_ = trc( "正在读取本地 VDB 地图目录...", "Loading local VDB map catalog..." );
    const fs::path databaseRoot = localVdbRoot_;
    vdbMapCatalogFuture_ = std::async( std::launch::async, [databaseRoot]()
    {
        return ScanLocalMapCatalog( databaseRoot );
    } );
}

void MineSceneApp::pollVdbMapCatalog_()
{
    if ( !vdbMapCatalogFuture_.valid() ||
         vdbMapCatalogFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        return;

    const std::string previousMapId = selectedVdbMapIndex_ >= 0 && selectedVdbMapIndex_ < int( vdbMaps_.size() )
        ? vdbMaps_[std::size_t( selectedVdbMapIndex_ )].mapId : std::string{};
    const std::string previousVersionId = selectedVdbMapIndex_ >= 0 && selectedVdbMapIndex_ < int( vdbMaps_.size() )
        ? vdbMaps_[std::size_t( selectedVdbMapIndex_ )].versionId : std::string{};
    const LocalMapCatalogResult result = vdbMapCatalogFuture_.get();
    if ( !result.ok )
    {
        vdbQueryStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "读取本地 VDB 地图目录失败：" + result.message
            : "Failed to load local VDB map catalog: " + result.message;
        return;
    }

    vdbMaps_.clear();
    selectedVdbMapIndex_ = -1;
    for ( const auto& localMap : result.maps )
    {
        VdbMapInfo map;
        map.mapId = localMap.mapId;
        map.versionId = localMap.versionId;
        map.tiled = localMap.storageMode == "tiled";
        map.tileSizeX = localMap.tileSizeX;
        map.tileSizeY = localMap.tileSizeY;
        map.initialTime = localMap.initialTime;
        map.latestTime = localMap.latestTime;
        map.hasTimeRange = map.initialTime > 0.0 && map.latestTime >= map.initialTime;
        map.hasBounds = localMap.hasBounds;
        map.minX = localMap.minX;
        map.maxX = localMap.maxX;
        map.minY = localMap.minY;
        map.maxY = localMap.maxY;
        map.valid = map.hasTimeRange;
        if ( !map.valid )
            map.error = "local map has no valid history time range";
        for ( const auto& localTile : localMap.tiles )
        {
            VdbTileInfo tile;
            tile.x = localTile.x;
            tile.y = localTile.y;
            tile.relativePath = localTile.path;
            tile.fileExists = localTile.fileExists;
            map.tiles.push_back( std::move( tile ) );
        }
        vdbMaps_.push_back( std::move( map ) );
    }

    int preferredIndex = -1;
    for ( int i = 0; i < int( vdbMaps_.size() ); ++i )
    {
        const auto& map = vdbMaps_[std::size_t( i )];
        if ( map.mapId == previousMapId && map.versionId == previousVersionId )
        {
            preferredIndex = i;
            break;
        }
        if ( preferredIndex < 0 && map.valid )
            preferredIndex = i;
    }
    if ( preferredIndex < 0 && !vdbMaps_.empty() )
        preferredIndex = 0;
    if ( preferredIndex >= 0 )
        selectVdbMap_( preferredIndex );

    vdbQueryStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
        ? "本地数据库包含 " + HumanCount( vdbMaps_.size() ) + " 个地图版本"
        : "Local database contains " + HumanCount( vdbMaps_.size() ) + " map version(s)";
}

void MineSceneApp::refreshUpdateWindowSettings_()
{
    if ( updateWindowSettingsFuture_.valid() &&
         updateWindowSettingsFuture_.wait_for( std::chrono::milliseconds( 0 ) ) !=
             std::future_status::ready )
        return;
    if ( updateWindowSettingsFuture_.valid() )
        updateWindowSettingsFuture_.get();
    updateWindowSettingsStatus_ = trc(
        "正在读取更新窗口设置...", "Loading update-window settings..." );
    const fs::path taskRoot = fs::path( localVdbRoot_ ) / "backend_comm_exec";
    updateWindowSettingsFuture_ = std::async( std::launch::async, [taskRoot]()
    {
        return ReadLocalUpdateWindowSettings( taskRoot );
    } );
}

void MineSceneApp::applyUpdateWindowSettings_()
{
    if ( updateWindowSettingsFuture_.valid() &&
         updateWindowSettingsFuture_.wait_for( std::chrono::milliseconds( 0 ) ) !=
             std::future_status::ready )
        return;
    if ( updateWindowSettingsFuture_.valid() )
        updateWindowSettingsFuture_.get();
    const int durationMinutes = 10 + updateWindowDurationIndex_ * 5;
    updateWindowSettingsStatus_ = trc(
        "正在保存更新窗口设置...", "Saving update-window settings..." );
    const fs::path taskRoot = fs::path( localVdbRoot_ ) / "backend_comm_exec";
    updateWindowSettingsFuture_ = std::async(
        std::launch::async, [taskRoot, durationMinutes]()
    {
        return WriteLocalUpdateWindowDuration( taskRoot, durationMinutes );
    } );
}

void MineSceneApp::pollUpdateWindowSettings_()
{
    if ( !updateWindowSettingsFuture_.valid() ||
         updateWindowSettingsFuture_.wait_for( std::chrono::milliseconds( 0 ) ) !=
             std::future_status::ready )
        return;
    const LocalUpdateWindowSettingsResult result =
        updateWindowSettingsFuture_.get();
    if ( !result.ok )
    {
        updateWindowSettingsStatus_ = language_ == UiLanguage::SimplifiedChinese
            ? "更新窗口设置失败：" + result.message
            : "Update-window settings failed: " + result.message;
        return;
    }
    updateWindowDurationIndex_ = std::clamp(
        ( result.durationMinutes - 10 ) / 5, 0, 10 );
    updateWindowActiveCount_ = result.activeWindowCount;
    updateWindowSettingsStatus_ = language_ == UiLanguage::SimplifiedChinese
        ? "当前更新窗口：" + std::to_string( result.durationMinutes ) + " 分钟"
        : "Current update window: " + std::to_string( result.durationMinutes ) + " minutes";
}

void MineSceneApp::drawUpdateWindowSettingsDialog_()
{
    if ( !updateWindowSettingsDialogVisible_ )
        return;

    ImGui::SetNextWindowSize( ImVec2( 540.0f, 290.0f ), ImGuiCond_FirstUseEver );
    if ( !ImGui::Begin( trc( "地图更新窗口设置", "Map Update Window" ),
                        &updateWindowSettingsDialogVisible_,
                        ImGuiWindowFlags_NoCollapse ) )
    {
        ImGui::End();
        return;
    }

    ImGui::TextWrapped( "%s", trc(
        "该设置写入后端共享的本地配置，所有车端在开始新窗口时读取。正在运行的窗口不会被截断。",
        "This setting is written to the backend's shared local configuration. Active windows are not truncated." ) );
    ImGui::Spacing();
    ImGui::TextUnformatted( trc( "本地 VDB 数据库目录", "Local VDB Database Directory" ) );
    ImGui::SetNextItemWidth( -1.0f );
    if ( ImGui::InputText( "##UpdateWindowVdbRoot", &localVdbRoot_ ) )
    {
        vdbMapsScanned_ = false;
        saveSettings_();
    }

    const bool busy = updateWindowSettingsFuture_.valid() &&
        updateWindowSettingsFuture_.wait_for( std::chrono::milliseconds( 0 ) ) !=
            std::future_status::ready;
    const int selectedMinutes = 10 + updateWindowDurationIndex_ * 5;
    const std::string preview = std::to_string( selectedMinutes ) +
        trc( " 分钟", " minutes" );
    ImGui::Spacing();
    ImGui::TextUnformatted( trc( "新窗口尺度", "New window duration" ) );
    ImGui::SetNextItemWidth( 180.0f );
    ImGui::BeginDisabled( busy );
    if ( ImGui::BeginCombo( "##DedicatedUpdateWindowDuration", preview.c_str() ) )
    {
        for ( int index = 0; index <= 10; ++index )
        {
            const int minutes = 10 + index * 5;
            const std::string label = std::to_string( minutes ) +
                trc( " 分钟", " minutes" );
            if ( ImGui::Selectable( label.c_str(), updateWindowDurationIndex_ == index ) )
                updateWindowDurationIndex_ = index;
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    if ( ImGui::Button( trc( "保存设置", "Save Setting" ) ) )
        applyUpdateWindowSettings_();
    ImGui::SameLine();
    if ( ImGui::Button( trc( "读取当前值", "Reload Current" ) ) )
        refreshUpdateWindowSettings_();
    ImGui::EndDisabled();

    if ( busy )
        ImGui::TextDisabled( "%s", trc( "正在读写本地设置...", "Reading or writing local settings..." ) );
    if ( !updateWindowSettingsStatus_.empty() )
        ImGui::TextWrapped( "%s", updateWindowSettingsStatus_.c_str() );
    ImGui::TextDisabled( "%s: %llu", trc( "当前活动窗口数", "Active windows" ),
        static_cast<unsigned long long>( updateWindowActiveCount_ ) );
    ImGui::TextDisabled( "%s", trc(
        "可选值：10、15、20、25、30、35、40、45、50、55、60 分钟",
        "Allowed: 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60 minutes" ) );

    ImGui::End();
}

void MineSceneApp::selectVdbMap_( int index )
{
    if ( index < 0 || index >= int( vdbMaps_.size() ) )
        return;

    selectedVdbMapIndex_ = index;
    auto& map = vdbMaps_[std::size_t( selectedVdbMapIndex_ )];
    for ( auto& tile : map.tiles )
        tile.selected = false;

    if ( map.valid && map.hasBounds )
    {
        vdbQueryMinX_ = map.minX;
        vdbQueryMaxX_ = map.maxX;
        vdbQueryMinY_ = map.minY;
        vdbQueryMaxY_ = map.maxY;
    }

    const double defaultTime = map.latestTime > 0.0 ? map.latestTime : std::time( nullptr );
    vdbQueryDateTimeInput_ = FormatLocalMinuteInput( defaultTime );

    vdbSpatialQueryMode_ = VdbSpatialQueryMode::Global;
    vdbQueryOutputPathAuto_ = true;
    resetVdbQueryOutputPath_();
}

void MineSceneApp::resetVdbQueryOutputPath_()
{
    if ( selectedVdbMapIndex_ < 0 || selectedVdbMapIndex_ >= int( vdbMaps_.size() ) )
        return;

    const auto& map = vdbMaps_[std::size_t( selectedVdbMapIndex_ )];
    const fs::path outputRoot = settingsFilePath_().parent_path() / "queries";
    DateTimeFields fields;
    std::string error;
    const std::string timeStamp = ParseDateTimeInput( vdbQueryDateTimeInput_, fields, error )
        ? FileTimeStamp( fields )
        : std::string( "query" );
    vdbQueryOutputPath_ = ( outputRoot / ( map.mapId + "_" + timeStamp + ".ply" ) ).string();
    vdbQueryOutputPathAuto_ = true;
}

void MineSceneApp::startVdbQuery_()
{
    if ( isVdbQueryRunning_() )
    {
        vdbQueryStatusMessage_ = trc( "已有 VDB 查询正在执行。", "A VDB query is already running." );
        return;
    }
    if ( isLoading_() )
    {
        vdbQueryStatusMessage_ = trc( "已有数据加载任务正在执行。", "A data loading task is already running." );
        return;
    }
    if ( selectedVdbMapIndex_ < 0 || selectedVdbMapIndex_ >= int( vdbMaps_.size() ) )
    {
        vdbQueryStatusMessage_ = trc( "请先选择 VDB 地图。", "Select a VDB map first." );
        return;
    }

    const auto& map = vdbMaps_[std::size_t( selectedVdbMapIndex_ )];
    if ( !map.valid )
    {
        vdbQueryStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "当前 VDB 地图不可查询: " + map.error
            : "Current VDB map is not queryable: " + map.error;
        return;
    }

    double timestamp = 0.0;
    std::string timeError;
    if ( !ResolveLocalMinuteQueryTimestamp( vdbQueryDateTimeInput_, &map, timestamp, nullptr, timeError ) )
    {
        const std::string displayError = timeError == "query minute is outside map time range"
            ? trc( "查询分钟超出当前地图可查询范围。", "Query minute is outside the selected map time range." )
            : timeError;
        vdbQueryStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "查询时间无效: " + displayError
            : "Invalid query time: " + displayError;
        return;
    }

    LocalHistoryQueryRequest request;
    request.databaseRoot = localVdbRoot_;
    request.mapId = map.mapId;
    request.versionId = map.versionId;
    request.timestamp = timestamp;
    request.queryType = vdbSpatialQueryMode_ == VdbSpatialQueryMode::Global
        ? "global" : ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::TileList ? "tile_list" : "local_xy" );
    request.minX = vdbQueryMinX_;
    request.maxX = vdbQueryMaxX_;
    request.minY = vdbQueryMinY_;
    request.maxY = vdbQueryMaxY_;

    if ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::TileList )
    {
        if ( !map.tiled )
        {
            vdbQueryStatusMessage_ = trc( "当前地图不是 tiled 存储，不能使用 tile 查询。", "The current map is not tiled, so tile query is unavailable." );
            return;
        }
        for ( const auto& tile : map.tiles )
            if ( tile.selected )
                request.tiles.emplace_back( tile.x, tile.y );
        if ( request.tiles.empty() )
        {
            vdbQueryStatusMessage_ = trc( "请至少选择一个 tile。", "Select at least one tile." );
            return;
        }
    }
    else if ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::LocalXY )
    {
        if ( !std::isfinite( request.minX ) || !std::isfinite( request.maxX ) ||
             !std::isfinite( request.minY ) || !std::isfinite( request.maxY ) ||
             request.minX > request.maxX || request.minY > request.maxY )
        {
            vdbQueryStatusMessage_ = trc( "XY 范围无效。", "The XY range is invalid." );
            return;
        }
        if ( map.hasBounds && ( request.minX < map.minX || request.maxX > map.maxX ||
                                request.minY < map.minY || request.maxY > map.maxY ) )
        {
            vdbQueryStatusMessage_ = trc( "XY 范围超出当前地图总范围。", "The XY range exceeds the selected map bounds." );
            return;
        }
    }

    fs::path outputPath( vdbQueryOutputPath_ );
    if ( outputPath.empty() )
    {
        resetVdbQueryOutputPath_();
        outputPath = fs::path( vdbQueryOutputPath_ );
    }
    if ( outputPath.extension() != ".ply" )
    {
        vdbQueryStatusMessage_ = trc( "输出路径必须以 .ply 结尾。", "Output path must end with .ply." );
        return;
    }
    if ( !outputPath.is_absolute() )
        outputPath = fs::absolute( outputPath );
    request.outputPath = outputPath.lexically_normal();
    request.reportPath = ReportPathForOutput( request.outputPath );

    if ( vdbQueryClearBeforeLoad_ && !lastVdbQueryLoadedPath_.empty() )
    {
        const fs::path previousPath = lastVdbQueryLoadedPath_;
        objects_.erase( std::remove_if( objects_.begin(), objects_.end(), [&]( SceneObject& object )
        {
            if ( !SamePath( object.sourcePath, previousPath ) )
                return false;
            if ( renderBackend_ )
                renderBackend_->deleteSceneObjectGpu( object );
            return true;
        } ), objects_.end() );
        if ( objects_.empty() )
            sceneOriginInitialized_ = false;
        else
            updateSceneOrigin_( false );
        clearSelection_();
        refreshPointCloudRenderBudget_();
    }

    vdbQueryProgress_ = std::make_shared<LoadingProgressState>();
    {
        std::scoped_lock lock( vdbQueryProgress_->mutex );
        vdbQueryProgress_->active = true;
        vdbQueryProgress_->progress = 0.0f;
        vdbQueryProgress_->title = trc( "VDB 查询", "VDB Query" );
        vdbQueryProgress_->detail = trc( "正在准备查询...", "Preparing query..." );
    }

    lastVdbQueryResult_ = {};
    lastVdbQueryResult_.outputPath = request.outputPath;
    lastVdbQueryResult_.reportPath = request.reportPath;
    vdbQueryStatusMessage_ = trc( "正在查询本地 VDB 历史...", "Querying local VDB history..." );
    statusMessage_ = vdbQueryStatusMessage_;
    const UiLanguage languageSnapshot = language_;
    vdbQueryFuture_ = std::async( std::launch::async, [request, progress = vdbQueryProgress_, languageSnapshot]()
    {
        auto reportProgress = [progress, languageSnapshot]( float value, const std::string& detail )
        {
            std::scoped_lock lock( progress->mutex );
            progress->progress = std::max( progress->progress, std::clamp( value, 0.0f, 1.0f ) );
            if ( languageSnapshot == UiLanguage::SimplifiedChinese )
            {
                if ( detail == "Starting local history query..." ) progress->detail = "正在启动本地历史查询...";
                else if ( detail == "Querying local VDB history..." ) progress->detail = "正在查询本地 VDB 历史...";
                else if ( detail == "Local query completed; loading PLY..." ) progress->detail = "本地查询完成，正在加载 PLY...";
                else progress->detail = detail;
            }
            else
                progress->detail = detail;
            return !progress->cancelRequested;
        };
        const LocalHistoryQueryResult localResult = RunLocalHistoryQuery( request, reportProgress );
        VdbQueryResult result;
        result.ok = localResult.ok;
        result.canceled = localResult.canceled;
        result.outputPath = localResult.outputPath;
        result.reportPath = localResult.reportPath;
        result.elapsedSeconds = localResult.elapsedSeconds;
        result.message = localResult.message;
        result.processLog = localResult.processLog;
        if ( result.ok )
            ReadQueryReport( result );
        return result;
    } );
}

void MineSceneApp::cancelVdbQuery_()
{
    if ( !vdbQueryProgress_ )
        return;
    std::scoped_lock lock( vdbQueryProgress_->mutex );
    if ( vdbQueryProgress_->active )
        vdbQueryProgress_->cancelRequested = true;
}

void MineSceneApp::pollVdbQueryJob_()
{
    if ( !vdbQueryFuture_.valid() )
        return;
    if ( vdbQueryFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        return;

    VdbQueryResult result = vdbQueryFuture_.get();
    if ( vdbQueryProgress_ )
    {
        std::scoped_lock lock( vdbQueryProgress_->mutex );
        vdbQueryProgress_->active = false;
        vdbQueryProgress_->progress = 1.0f;
    }
    vdbQueryProgress_.reset();
    lastVdbQueryResult_ = result;

    if ( result.canceled )
    {
        vdbQueryStatusMessage_ = result.message;
        statusMessage_ = result.message;
        return;
    }
    if ( !result.ok )
    {
        vdbQueryStatusMessage_ = result.message.empty()
            ? trc( "VDB 查询失败。", "VDB query failed." )
            : result.message;
        if ( !result.processLog.empty() )
            vdbQueryStatusMessage_ += "\n" + result.processLog;
        statusMessage_ = vdbQueryStatusMessage_;
        return;
    }

    vdbQueryStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
        ? "VDB 查询完成: " + HumanCount( result.outputPoints ) + " 点，耗时 " + FormatSeconds( result.elapsedSeconds )
        : "VDB query completed: " + HumanCount( result.outputPoints ) + " points, " + FormatSeconds( result.elapsedSeconds );
    statusMessage_ = vdbQueryStatusMessage_;
    lastVdbQueryLoadedPath_ = result.outputPath;
    openFiles_( { result.outputPath } );
}

void MineSceneApp::drawVdbQueryDialog_()
{
    if ( !vdbQueryDialogVisible_ )
        return;

    if ( !vdbMapsScanned_ )
        refreshVdbMaps_();

    ImGui::SetNextWindowSize( ImVec2( 920.0f, 720.0f ), ImGuiCond_FirstUseEver );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 14.0f, 14.0f ) );
    if ( !ImGui::Begin( trc( "VDB 查询", "VDB Query" ), &vdbQueryDialogVisible_, ImGuiWindowFlags_NoCollapse ) )
    {
        ImGui::PopStyleVar();
        ImGui::End();
        return;
    }

    const bool running = isVdbQueryRunning_();
    if ( ImGui::Button( trc( "刷新地图", "Refresh Maps" ) ) )
        refreshVdbMaps_();
    ImGui::SameLine();
    ImGui::SetNextItemWidth( -1.0f );
    if ( ImGui::InputTextWithHint( "##VdbRoot", trc( "本地 VDB 数据库目录", "Local VDB database directory" ), &localVdbRoot_ ) )
    {
        vdbMapsScanned_ = false;
        saveSettings_();
    }

    ImGui::Separator();
    ImGui::BeginChild( "VdbQueryLeft", ImVec2( 300.0f, 0.0f ), true );
    ImGui::TextUnformatted( trc( "VDB 地图", "VDB Maps" ) );
    ImGui::Separator();
    if ( vdbMaps_.empty() )
    {
        ImGui::TextWrapped( "%s", trc( "本地数据库中没有可查询的地图版本。", "The local database contains no queryable map versions." ) );
    }
    else
    {
        for ( int i = 0; i < int( vdbMaps_.size() ); ++i )
        {
            const auto& map = vdbMaps_[std::size_t( i )];
            const std::string label = map.mapId + " / " + map.versionId + "##" + std::to_string( i );
            if ( !map.valid )
                ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
            if ( ImGui::Selectable( label.c_str(), selectedVdbMapIndex_ == i ) )
                selectVdbMap_( i );
            if ( !map.valid )
                ImGui::PopStyleColor();
            if ( ImGui::IsItemHovered() )
            {
                ImGui::BeginTooltip();
                ImGui::Text( "%s / %s", map.mapId.c_str(), map.versionId.c_str() );
                if ( !map.valid )
                    ImGui::TextWrapped( "%s", map.error.c_str() );
                ImGui::EndTooltip();
            }
        }
    }
    ImGui::EndChild();

    ImGui::SameLine();
    ImGui::BeginChild( "VdbQueryContent", ImVec2( 0.0f, 0.0f ), true );

    VdbMapInfo* selectedMap = selectedVdbMapIndex_ >= 0 && selectedVdbMapIndex_ < int( vdbMaps_.size() )
        ? &vdbMaps_[std::size_t( selectedVdbMapIndex_ )]
        : nullptr;
    if ( !selectedMap )
    {
        ImGui::TextWrapped( "%s", trc( "请选择一个 VDB 地图。", "Select a VDB map." ) );
        ImGui::EndChild();
        ImGui::End();
        ImGui::PopStyleVar();
        return;
    }

    auto& map = *selectedMap;
    ImGui::Text( "%s: %s", trc( "地图", "Map" ), map.mapId.c_str() );
    ImGui::Text( "%s: %s", trc( "版本", "Version" ), map.versionId.c_str() );
    ImGui::Text( "%s: %s", trc( "数据库", "Database" ), localVdbRoot_.c_str() );
    if ( !map.valid )
    {
        ImGui::PushStyleColor( ImGuiCol_Text, uiDanger_ );
        ImGui::TextWrapped( "%s", map.error.c_str() );
        ImGui::PopStyleColor();
        ImGui::EndChild();
        ImGui::End();
        ImGui::PopStyleVar();
        return;
    }
    if ( !map.warning.empty() )
        ImGui::TextDisabled( "%s", map.warning.c_str() );

    ImGui::Separator();
    ImGui::TextUnformatted( trc( "可查询时间范围", "Queryable Time Range" ) );
    if ( map.hasTimeRange )
    {
        ImGui::Text( "%s -> %s", FormatLocalTime( map.initialTime ).c_str(), FormatLocalTime( map.latestTime ).c_str() );
        ImGui::TextDisabled( "%.3f -> %.3f", map.initialTime, map.latestTime );
    }
    else
    {
        ImGui::TextDisabled( "%s", trc( "当前地图缺少有效时间范围。", "This map has no valid time range." ) );
    }

    ImGui::Spacing();
    ImGui::TextUnformatted( trc( "查询时间", "Query Time" ) );
    ImGui::SetNextItemWidth( 240.0f );
    const bool timeChanged = ImGui::InputTextWithHint(
        trc( "年月日时分", "Date Time" ),
        "YYYY-MM-DD HH:MM",
        &vdbQueryDateTimeInput_ );
    if ( timeChanged && vdbQueryOutputPathAuto_ )
        resetVdbQueryOutputPath_();
    ImGui::TextDisabled( "%s", trc( "完整输入后校验，例如 2026-07-17 09:07", "Validated after complete input, e.g. 2026-07-17 09:07" ) );

    double queryTimestamp = 0.0;
    DateTimeFields parsedFields;
    std::string timeError;
    const bool timeInputComplete = CountDateTimeDigitGroups( vdbQueryDateTimeInput_ ) >= 5;
    const bool validTime = timeInputComplete && ResolveLocalMinuteQueryTimestamp( vdbQueryDateTimeInput_, &map, queryTimestamp, &parsedFields, timeError );
    if ( validTime )
        ImGui::TextDisabled( "%s: %.3f", trc( "vdb_query 时间戳", "vdb_query timestamp" ), queryTimestamp );
    else if ( timeInputComplete )
    {
        const std::string displayError = timeError == "query minute is outside map time range"
            ? trc( "查询分钟超出当前地图可查询范围。", "Query minute is outside the selected map time range." )
            : timeError;
        ImGui::TextDisabled( "%s: %s", trc( "时间错误", "Time error" ), displayError.c_str() );
    }
    else
    {
        ImGui::TextDisabled( "%s", trc( "请输入完整的年、月、日、时、分。", "Enter year, month, day, hour, and minute." ) );
    }

    ImGui::Separator();
    ImGui::TextUnformatted( trc( "空间范围", "Spatial Scope" ) );
    int mode = vdbSpatialQueryMode_ == VdbSpatialQueryMode::Global ? 0 : ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::TileList ? 1 : 2 );
    if ( ImGui::RadioButton( trc( "全局", "Global" ), mode == 0 ) )
        vdbSpatialQueryMode_ = VdbSpatialQueryMode::Global;
    ImGui::SameLine();
    ImGui::BeginDisabled( !map.tiled );
    if ( ImGui::RadioButton( trc( "Tile", "Tile" ), mode == 1 ) )
        vdbSpatialQueryMode_ = VdbSpatialQueryMode::TileList;
    ImGui::EndDisabled();
    ImGui::SameLine();
    if ( ImGui::RadioButton( trc( "范围", "Range" ), mode == 2 ) )
        vdbSpatialQueryMode_ = VdbSpatialQueryMode::LocalXY;

    if ( map.hasBounds )
        ImGui::TextDisabled( "%s: X[%.3f, %.3f], Y[%.3f, %.3f]", trc( "地图总范围", "Map bounds" ), map.minX, map.maxX, map.minY, map.maxY );

    if ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::LocalXY )
    {
        ImGui::SetNextItemWidth( 130.0f );
        ImGui::InputDouble( "xmin", &vdbQueryMinX_, 1.0, 10.0, "%.3f" );
        ImGui::SameLine();
        ImGui::SetNextItemWidth( 130.0f );
        ImGui::InputDouble( "xmax", &vdbQueryMaxX_, 1.0, 10.0, "%.3f" );
        ImGui::SetNextItemWidth( 130.0f );
        ImGui::InputDouble( "ymin", &vdbQueryMinY_, 1.0, 10.0, "%.3f" );
        ImGui::SameLine();
        ImGui::SetNextItemWidth( 130.0f );
        ImGui::InputDouble( "ymax", &vdbQueryMaxY_, 1.0, 10.0, "%.3f" );
        if ( map.hasBounds && ImGui::Button( trc( "填入地图总范围", "Use Map Bounds" ) ) )
        {
            vdbQueryMinX_ = map.minX;
            vdbQueryMaxX_ = map.maxX;
            vdbQueryMinY_ = map.minY;
            vdbQueryMaxY_ = map.maxY;
        }
    }
    else if ( vdbSpatialQueryMode_ == VdbSpatialQueryMode::TileList )
    {
        ImGui::Text( "%s: %s / %s", trc( "已选 tile", "Selected tiles" ), HumanCount( SelectedTileCount( map ) ).c_str(), HumanCount( map.tiles.size() ).c_str() );
        if ( ImGui::Button( trc( "全选", "Select All" ) ) )
            for ( auto& tile : map.tiles )
                tile.selected = true;
        ImGui::SameLine();
        if ( ImGui::Button( trc( "清空", "Clear" ) ) )
            for ( auto& tile : map.tiles )
                tile.selected = false;

        std::int64_t minX = std::numeric_limits<std::int64_t>::max();
        std::int64_t maxX = std::numeric_limits<std::int64_t>::lowest();
        std::int64_t minY = std::numeric_limits<std::int64_t>::max();
        std::int64_t maxY = std::numeric_limits<std::int64_t>::lowest();
        std::map<std::pair<std::int64_t, std::int64_t>, std::size_t> tileIndex;
        for ( std::size_t i = 0; i < map.tiles.size(); ++i )
        {
            const auto& tile = map.tiles[i];
            minX = std::min( minX, tile.x );
            maxX = std::max( maxX, tile.x );
            minY = std::min( minY, tile.y );
            maxY = std::max( maxY, tile.y );
            tileIndex[{ tile.x, tile.y }] = i;
        }

        ImGui::BeginChild( "VdbTileGrid", ImVec2( 0.0f, 240.0f ), true );
        const ImVec2 cellSize( 66.0f, 28.0f );
        for ( std::int64_t y = maxY; y >= minY; --y )
        {
            for ( std::int64_t x = minX; x <= maxX; ++x )
            {
                auto found = tileIndex.find( { x, y } );
                const std::string cellId = std::to_string( x ) + "," + std::to_string( y );
                ImGui::PushID( cellId.c_str() );
                if ( found == tileIndex.end() )
                {
                    ImGui::BeginDisabled();
                    ImGui::Button( " ", cellSize );
                    ImGui::EndDisabled();
                }
                else
                {
                    auto& tile = map.tiles[found->second];
                    if ( tile.selected )
                        ImGui::PushStyleColor( ImGuiCol_Button, uiAccentSoft_ );
                    if ( !tile.fileExists )
                        ImGui::PushStyleColor( ImGuiCol_Text, uiDanger_ );
                    const std::string label = std::to_string( x ) + "," + std::to_string( y );
                    if ( ImGui::Button( label.c_str(), cellSize ) )
                        tile.selected = !tile.selected;
                    if ( !tile.fileExists )
                        ImGui::PopStyleColor();
                    if ( tile.selected )
                        ImGui::PopStyleColor();
                    if ( ImGui::IsItemHovered() )
                    {
                        ImGui::BeginTooltip();
                        ImGui::Text( "tile: [%lld, %lld]", static_cast<long long>( tile.x ), static_cast<long long>( tile.y ) );
                        ImGui::TextUnformatted( tile.relativePath.string().c_str() );
                        const double bx0 = double( tile.x ) * map.tileSizeX;
                        const double bx1 = double( tile.x + 1 ) * map.tileSizeX;
                        const double by0 = double( tile.y ) * map.tileSizeY;
                        const double by1 = double( tile.y + 1 ) * map.tileSizeY;
                        ImGui::Text( "X[%.3f, %.3f], Y[%.3f, %.3f]", bx0, bx1, by0, by1 );
                        ImGui::EndTooltip();
                    }
                }
                ImGui::PopID();
                if ( x < maxX )
                    ImGui::SameLine( 0.0f, 4.0f );
            }
        }
        ImGui::EndChild();
    }

    ImGui::Separator();
    ImGui::TextUnformatted( trc( "输出", "Output" ) );
    ImGui::SetNextItemWidth( -150.0f );
    if ( ImGui::InputText( trc( "PLY路径", "PLY path" ), &vdbQueryOutputPath_ ) )
        vdbQueryOutputPathAuto_ = false;
    ImGui::SameLine();
    if ( ImGui::Button( trc( "默认路径", "Default" ) ) )
        resetVdbQueryOutputPath_();
    ImGui::Checkbox( trc( "查询前清空上次查询结果", "Clear previous query result before query" ), &vdbQueryClearBeforeLoad_ );
    ImGui::TextDisabled( "%s: %s", trc( "Report", "Report" ), ReportPathForOutput( fs::path( vdbQueryOutputPath_ ) ).string().c_str() );

    ImGui::Separator();
    const bool canStart = !running && validTime && map.valid;
    ImGui::BeginDisabled( !canStart );
    if ( ImGui::Button( trc( "开始查询", "Start Query" ), ImVec2( 120.0f, 0.0f ) ) )
        startVdbQuery_();
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled( !running );
    if ( ImGui::Button( trc( "取消查询", "Cancel Query" ), ImVec2( 120.0f, 0.0f ) ) )
        cancelVdbQuery_();
    ImGui::EndDisabled();

    if ( !vdbQueryStatusMessage_.empty() )
        ImGui::TextWrapped( "%s", vdbQueryStatusMessage_.c_str() );

    if ( !lastVdbQueryResult_.outputPath.empty() )
    {
        ImGui::Spacing();
        ImGui::TextUnformatted( trc( "最近一次查询", "Last Query" ) );
        ImGui::Text( "%s: %s", trc( "状态", "Status" ), lastVdbQueryResult_.ok ? trc( "成功", "Success" ) : ( lastVdbQueryResult_.canceled ? trc( "已取消", "Canceled" ) : trc( "失败", "Failed" ) ) );
        ImGui::Text( "%s: %s", trc( "耗时", "Elapsed" ), FormatSeconds( lastVdbQueryResult_.elapsedSeconds ).c_str() );
        ImGui::Text( "%s: %s", trc( "点数", "Points" ), HumanCount( lastVdbQueryResult_.outputPoints ).c_str() );
        ImGui::TextWrapped( "%s: %s", trc( "PLY", "PLY" ), lastVdbQueryResult_.outputPath.string().c_str() );
        ImGui::TextWrapped( "%s: %s", trc( "Report", "Report" ), lastVdbQueryResult_.reportPath.string().c_str() );
    }

    ImGui::EndChild();
    ImGui::End();
    ImGui::PopStyleVar();
}

} // namespace ms
