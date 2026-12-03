#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"
#include "ms/FileDialog.h"

#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <string>

namespace fs = std::filesystem;

namespace ms
{
namespace
{

bool IsSafeIdentifier( const std::string& value )
{
    if ( value.empty() || value == "." || value == ".." )
        return false;
    return std::all_of( value.begin(), value.end(), []( unsigned char c )
    {
        return std::isalnum( c ) || c == '_' || c == '-' || c == '.';
    } );
}

bool IsSupportedInitialMapPointCloud( const fs::path& path )
{
    std::string extension = path.extension().string();
    std::transform( extension.begin(), extension.end(), extension.begin(), []( unsigned char c )
    {
        return static_cast<char>( std::tolower( c ) );
    } );
    return extension == ".ply" || extension == ".pcd" || extension == ".las" || extension == ".laz";
}

} // namespace

bool MineSceneApp::isInitialMapBuildRunning_() const
{
    if ( !initialMapBuildFuture_.valid() )
        return false;
    return initialMapBuildFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready;
}

void MineSceneApp::startInitialMapBuild_()
{
    if ( isInitialMapBuildRunning_() )
    {
        initialMapBuildStatusMessage_ = trc( "已有初始地图建图任务正在执行。", "An initial-map build is already running." );
        return;
    }

    const fs::path pointCloudPath( initialMapPointCloudPath_ );
    std::error_code ec;
    if ( !fs::is_regular_file( pointCloudPath, ec ) || !IsSupportedInitialMapPointCloud( pointCloudPath ) )
    {
        initialMapBuildStatusMessage_ = trc(
            "请选择有效的 PLY/PCD/LAS/LAZ 点云文件。",
            "Select a valid PLY/PCD/LAS/LAZ point-cloud file." );
        return;
    }
    if ( localVdbRoot_.empty() )
    {
        initialMapBuildStatusMessage_ = trc( "本地 VDB 数据库目录不能为空。", "Local VDB database directory cannot be empty." );
        return;
    }
    if ( !IsSafeIdentifier( initialMapId_ ) || !IsSafeIdentifier( initialMapVersionId_ ) )
    {
        initialMapBuildStatusMessage_ = trc(
            "地图和版本标识只能包含字母、数字、点、下划线和连字符。",
            "Map and version IDs may contain only letters, digits, dots, underscores, and hyphens." );
        return;
    }
    if ( !std::isfinite( initialMapVoxelSize_ ) || initialMapVoxelSize_ <= 0.0 ||
         !std::isfinite( initialMapTileSize_[0] ) || initialMapTileSize_[0] <= 0.0 ||
         !std::isfinite( initialMapTileSize_[1] ) || initialMapTileSize_[1] <= 0.0 ||
         !std::all_of( initialMapOrigin_.begin(), initialMapOrigin_.end(), []( double value ) { return std::isfinite( value ); } ) )
    {
        initialMapBuildStatusMessage_ = trc( "体素、原点或分块尺寸参数无效。", "Invalid voxel, origin, or tile-size parameters." );
        return;
    }

    InitialMapBuildRequest request;
    request.databaseRoot = localVdbRoot_;
    request.pointCloudPath = pointCloudPath;
    request.mapId = initialMapId_;
    request.versionId = initialMapVersionId_;
    request.storageMode = initialMapStorageMode_ == 0 ? "single" : "tiled";
    request.voxelSize = initialMapVoxelSize_;
    request.originX = initialMapOrigin_[0];
    request.originY = initialMapOrigin_[1];
    request.originZ = initialMapOrigin_[2];
    request.tileSizeX = initialMapTileSize_[0];
    request.tileSizeY = initialMapTileSize_[1];

    initialMapBuildProgress_ = std::make_shared<LoadingProgressState>();
    {
        std::scoped_lock lock( initialMapBuildProgress_->mutex );
        initialMapBuildProgress_->active = true;
        initialMapBuildProgress_->progress = 0.0f;
        initialMapBuildProgress_->title = trc( "构建初始 VDB 地图", "Build Initial VDB Map" );
        initialMapBuildProgress_->detail = trc( "正在准备本地建图...", "Preparing local build..." );
    }

    lastInitialMapBuildResult_ = {};
    initialMapBuildStatusMessage_ = trc( "正在使用本地点云构建 VDB 地图...", "Building VDB map from the local point cloud..." );
    statusMessage_ = initialMapBuildStatusMessage_;
    saveSettings_();

    const UiLanguage languageSnapshot = language_;
    initialMapBuildFuture_ = std::async( std::launch::async,
        [request, progress = initialMapBuildProgress_, languageSnapshot]()
        {
            auto reportProgress = [progress, languageSnapshot]( float value, const std::string& detail )
            {
                std::scoped_lock lock( progress->mutex );
                progress->progress = std::max( progress->progress, std::clamp( value, 0.0f, 1.0f ) );
                if ( !detail.empty() )
                {
                    if ( languageSnapshot == UiLanguage::SimplifiedChinese )
                    {
                        if ( detail == "Starting local initial VDB build..." ) progress->detail = "正在启动本地初始 VDB 建图...";
                        else if ( detail == "Building local initial VDB map..." ) progress->detail = "正在构建本地初始 VDB 地图...";
                        else progress->detail = detail;
                    }
                    else
                        progress->detail = detail;
                }
                return !progress->cancelRequested;
            };
            return RunLocalInitialMapBuild( request, reportProgress );
        } );
}

void MineSceneApp::cancelInitialMapBuild_()
{
    if ( !initialMapBuildProgress_ )
        return;
    std::scoped_lock lock( initialMapBuildProgress_->mutex );
    if ( initialMapBuildProgress_->active )
        initialMapBuildProgress_->cancelRequested = true;
}

void MineSceneApp::pollInitialMapBuildJob_()
{
    if ( !initialMapBuildFuture_.valid() ||
         initialMapBuildFuture_.wait_for( std::chrono::milliseconds( 0 ) ) != std::future_status::ready )
        return;

    lastInitialMapBuildResult_ = initialMapBuildFuture_.get();
    if ( initialMapBuildProgress_ )
    {
        std::scoped_lock lock( initialMapBuildProgress_->mutex );
        initialMapBuildProgress_->active = false;
        if ( lastInitialMapBuildResult_.ok )
            initialMapBuildProgress_->progress = 1.0f;
    }
    initialMapBuildProgress_.reset();

    if ( lastInitialMapBuildResult_.ok )
    {
        initialMapBuildStatusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "初始 VDB 地图构建完成：" + initialMapId_ + "/" + initialMapVersionId_
            : "Initial VDB map built: " + initialMapId_ + "/" + initialMapVersionId_;
        vdbMapsScanned_ = false;
    }
    else if ( lastInitialMapBuildResult_.canceled )
    {
        initialMapBuildStatusMessage_ = trc( "本地建图已取消。", "Local build canceled." );
    }
    else
    {
        initialMapBuildStatusMessage_ = lastInitialMapBuildResult_.message.empty()
            ? trc( "初始 VDB 地图构建失败。", "Initial VDB map build failed." )
            : lastInitialMapBuildResult_.message;
        if ( !lastInitialMapBuildResult_.errorCode.empty() )
            initialMapBuildStatusMessage_ += " [" + lastInitialMapBuildResult_.errorCode + "]";
    }
    statusMessage_ = initialMapBuildStatusMessage_;
}

void MineSceneApp::drawInitialMapBuildDialog_()
{
    if ( !initialMapBuildDialogVisible_ )
        return;

    ImGui::SetNextWindowSize( ImVec2( 720.0f, 610.0f ), ImGuiCond_FirstUseEver );
    if ( !ImGui::Begin( trc( "构建初始 VDB 地图", "Build Initial VDB Map" ),
                        &initialMapBuildDialogVisible_, ImGuiWindowFlags_NoCollapse ) )
    {
        ImGui::End();
        return;
    }

    const bool running = isInitialMapBuildRunning_();
    if ( running )
        ImGui::BeginDisabled();

    ImGui::TextUnformatted( trc( "本地 VDB 数据库目录", "Local VDB Database Directory" ) );
    ImGui::SetNextItemWidth( -1.0f );
    if ( ImGui::InputText( "##InitialMapVdbRoot", &localVdbRoot_ ) )
        saveSettings_();

    ImGui::Spacing();
    ImGui::SeparatorText( trc( "点云文件", "Point-cloud File" ) );
    const float browseWidth = 110.0f;
    ImGui::SetNextItemWidth( std::max( 120.0f, ImGui::GetContentRegionAvail().x - browseWidth - 8.0f ) );
    ImGui::InputText( "##InitialMapPointCloud", &initialMapPointCloudPath_ );
    ImGui::SameLine();
    if ( ImGui::Button( trc( "选择...", "Browse..." ), ImVec2( browseWidth, 0.0f ) ) )
    {
        initialMapFileDialog_.openRequested = true;
        initialMapFileDialog_.pathInput.clear();
    }

    ImGui::Spacing();
    ImGui::SeparatorText( trc( "地图标识", "Map Identity" ) );
    ImGui::Columns( 2, "InitialMapIdentity", false );
    ImGui::TextUnformatted( trc( "地图 ID", "Map ID" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::InputText( "##InitialMapId", &initialMapId_ );
    ImGui::NextColumn();
    ImGui::TextUnformatted( trc( "版本 ID", "Version ID" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::InputText( "##InitialMapVersionId", &initialMapVersionId_ );
    ImGui::Columns( 1 );

    ImGui::Spacing();
    ImGui::SeparatorText( trc( "构建参数", "Build Parameters" ) );
    ImGui::Columns( 2, "InitialMapParameters", false );
    ImGui::TextUnformatted( trc( "存储模式", "Storage Mode" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::Combo( "##InitialMapStorage", &initialMapStorageMode_, trc( "单文件\0分块\0", "Single\0Tiled\0" ) );
    ImGui::NextColumn();
    ImGui::TextUnformatted( trc( "体素尺寸（米）", "Voxel Size (m)" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::InputDouble( "##InitialMapVoxel", &initialMapVoxelSize_, 0.01, 0.1, "%.6f" );
    ImGui::NextColumn();
    ImGui::TextUnformatted( trc( "坐标原点 XYZ", "Origin XYZ" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::InputScalarN( "##InitialMapOrigin", ImGuiDataType_Double, initialMapOrigin_.data(), 3, nullptr, nullptr, "%.6f" );
    ImGui::NextColumn();
    ImGui::TextUnformatted( trc( "分块尺寸 XY（米）", "Tile Size XY (m)" ) );
    ImGui::NextColumn();
    ImGui::SetNextItemWidth( -1.0f );
    ImGui::InputScalarN( "##InitialMapTileSize", ImGuiDataType_Double, initialMapTileSize_.data(), 2, nullptr, nullptr, "%.3f" );
    ImGui::Columns( 1 );

    if ( running )
        ImGui::EndDisabled();

    ImGui::Spacing();
    ImGui::Separator();
    if ( running && initialMapBuildProgress_ )
    {
        float progress = 0.0f;
        std::string detail;
        {
            std::scoped_lock lock( initialMapBuildProgress_->mutex );
            progress = initialMapBuildProgress_->progress;
            detail = initialMapBuildProgress_->detail;
        }
        ImGui::ProgressBar( progress, ImVec2( -1.0f, 0.0f ) );
        ImGui::TextWrapped( "%s", detail.c_str() );
    }
    else if ( !initialMapBuildStatusMessage_.empty() )
    {
        ImGui::TextWrapped( "%s", initialMapBuildStatusMessage_.c_str() );
    }

    if ( running )
    {
        if ( ImGui::Button( trc( "停止等待", "Stop Waiting" ) ) )
            cancelInitialMapBuild_();
        if ( !lastInitialMapBuildResult_.taskId.empty() )
        {
            ImGui::SameLine();
            ImGui::TextDisabled( "%s", lastInitialMapBuildResult_.taskId.c_str() );
        }
    }
    else if ( ImGui::Button( trc( "本地构建", "Build Locally" ), ImVec2( 150.0f, 0.0f ) ) )
    {
        startInitialMapBuild_();
    }

    if ( !lastInitialMapBuildResult_.taskId.empty() )
        ImGui::TextDisabled( "%s: %s", trc( "任务 ID", "Task ID" ), lastInitialMapBuildResult_.taskId.c_str() );
    ImGui::End();
}

void MineSceneApp::drawInitialMapFileDialog_()
{
    const OpenDataDialogLabels labels{
        .title = trc( "选择初始建图点云", "Select Initial-map Point Cloud" ),
        .subtitle = trc( "选择本地 PLY/PCD/LAS/LAZ 点云文件", "Select a local PLY/PCD/LAS/LAZ point cloud" ),
        .currentDirLabel = trc( "当前目录:", "Current directory:" ),
        .pathLabel = trc( "路径", "Path" ),
        .backLabel = trc( "后退", "Back" ),
        .forwardLabel = trc( "前进", "Forward" ),
        .parentLabel = trc( "上一级", "Parent" ),
        .refreshLabel = trc( "刷新", "Refresh" ),
        .openLabel = trc( "选择", "Select" ),
        .cancelLabel = trc( "取消", "Cancel" ),
    };
    const OpenDataDialogResult selected = DrawOpenDataDialog(
        initialMapFileDialog_, windowWidth_, windowHeight_, labels );
    if ( selected.pathsToOpen.empty() )
        return;

    const fs::path path = selected.pathsToOpen.front();
    if ( !fs::is_regular_file( path ) || !IsSupportedInitialMapPointCloud( path ) )
    {
        initialMapBuildStatusMessage_ = trc(
            "初始建图仅支持 PLY/PCD/LAS/LAZ 文件。",
            "Initial-map build supports PLY/PCD/LAS/LAZ files only." );
        return;
    }
    initialMapPointCloudPath_ = path.string();
    saveSettings_();
}

} // namespace ms
