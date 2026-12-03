#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>

namespace ms
{

void MineSceneApp::drawRightPanel_()
{
    const float panelX = panelDockOnRight_ ? ( float( windowWidth_ ) - panelWidth_ ) : 0.0f;
    const float bottomReserved = std::min( kConsoleHeight_, std::max( 0.0f, float( windowHeight_ ) - kRibbonHeight_ - 220.0f ) );
    const float panelHeight = std::max( float( windowHeight_ ) - kRibbonHeight_ - bottomReserved, 120.0f );
    ImGui::SetNextWindowPos( ImVec2( panelX, kRibbonHeight_ ) );
    ImGui::SetNextWindowSize( ImVec2( panelWidth_, panelHeight ) );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 2.0f, 0.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 0.0f, 0.0f ) );
    ImGui::Begin( "RightPanel", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
        ImGuiWindowFlags_NoSavedSettings );

    constexpr float kLayerToolbarHeight = 52.0f;
    constexpr float kLayerToolbarIconSize = 20.0f;
    constexpr float kLayerToolbarSpacing = 1.0f;
    ImGui::BeginChild( "LayerToolbar", ImVec2( 0.0f, kLayerToolbarHeight ), false, ImGuiWindowFlags_NoScrollbar );
    {
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        auto* drawList = ImGui::GetWindowDrawList();
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiCardHeaderBg_ ) );
        drawList->AddLine( ImVec2( pMin.x, pMin.y ), ImVec2( pMax.x, pMin.y ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
        drawList->AddLine( ImVec2( pMin.x, pMax.y - 0.5f ), ImVec2( pMax.x, pMax.y - 0.5f ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
    }
    ImGui::SetCursorPos( ImVec2( 8.0f, 4.0f ) );
    ImGui::PushStyleColor( ImGuiCol_Text, uiTextStrong_ );
    ImGui::TextUnformatted( trc( "DB 树", "DB Tree" ) );
    ImGui::PopStyleColor();
    ImGui::SetCursorPos( ImVec2( 8.0f, 27.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( kLayerToolbarSpacing, 4.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_FramePadding, ImVec2( 0.0f, 0.0f ) );
    if ( iconButton_( "open", trc( "添加图层", "Add layer" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        openDialog_.openRequested = true;
        openDialog_.pathInput.clear();
    }
    ImGui::SameLine();
    if ( iconButton_( "sort", trc( "按名称排序", "Sort by name" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        sortLayersAscending_ = !sortLayersAscending_;
        std::sort( objects_.begin(), objects_.end(), [&]( const SceneObject& a, const SceneObject& b )
        {
            return sortLayersAscending_ ? ( a.name < b.name ) : ( a.name > b.name );
        } );
    }
    ImGui::SameLine();
    if ( iconButton_( "show_all", trc( "全部显示", "Show all" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
        setAllObjectsVisible_( true );
    ImGui::SameLine();
    if ( iconButton_( "show_prev", trc( "仅显示上一图层", "Show only previous layer" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        const auto selectedIt = std::find_if( objects_.begin(), objects_.end(), []( const SceneObject& object )
        {
            return object.selected;
        } );
        if ( selectedIt != objects_.begin() && selectedIt != objects_.end() )
        {
            const std::size_t prevIndex = std::size_t( std::distance( objects_.begin(), selectedIt ) - 1 );
            clearSelection_();
            setOnlyObjectVisible_( prevIndex );
            objects_[prevIndex].selected = true;
        }
    }
    ImGui::SameLine();
    if ( iconButton_( "select_all", trc( "全选图层", "Select all layers" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        for ( auto& object : objects_ )
            object.selected = true;
    }
    ImGui::SameLine();
    if ( iconButton_( "hide_all", trc( "全部隐藏", "Hide all" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
        setAllObjectsVisible_( false );
    ImGui::SameLine();
    if ( iconButton_( "show_next", trc( "仅显示下一图层", "Show only next layer" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        const auto selectedIt = std::find_if( objects_.begin(), objects_.end(), []( const SceneObject& object )
        {
            return object.selected;
        } );
        if ( selectedIt != objects_.end() && std::next( selectedIt ) != objects_.end() )
        {
            const std::size_t nextIndex = std::size_t( std::distance( objects_.begin(), selectedIt ) + 1 );
            clearSelection_();
            setOnlyObjectVisible_( nextIndex );
            objects_[nextIndex].selected = true;
        }
    }
    ImGui::SameLine();
    if ( iconButton_( "unselect_all", trc( "取消全选", "Clear layer selection" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
        clearSelection_();
    ImGui::SameLine();
    if ( iconButton_( "remove", trc( "删除选中图层", "Delete selected layers" ), ImVec2( kLayerToolbarIconSize, kLayerToolbarIconSize ) ) )
    {
        objects_.erase( std::remove_if( objects_.begin(), objects_.end(), [&]( SceneObject& object )
        {
            if ( !object.selected )
                return false;
            renderBackend_->deleteSceneObjectGpu( object );
            return true;
        } ), objects_.end() );
    }
    ImGui::PopStyleVar();
    ImGui::PopStyleVar();
    ImGui::EndChild();

    const auto estimateInfoCardHeight = [&]()
    {
        float height = 0.0f;
        height += 28.0f;
        if ( !infoPanelExpanded_ )
            return height;

        height += 60.0f;
        for ( const auto& object : objects_ )
        {
            if ( !object.selected )
                continue;
            height += object.kind == DataKind::PointCloud ? 140.0f : 100.0f;
        }
        if ( selectedCount_() == 0 )
            height += 22.0f;
        return height;
    };
    const auto estimatePerformanceCardHeight = [&]()
    {
        float height = 28.0f;
        if ( performancePanelExpanded_ )
            height += 100.0f;
        return height;
    };
    const auto estimateBackendStatusCardHeight = [&]()
    {
        return backendStatusPanelExpanded_ ? 190.0f : 28.0f;
    };
    const float remainingPanelHeight = ImGui::GetContentRegionAvail().y;
    const float lowerSectionHeight =
        estimateInfoCardHeight() +
        4.0f +
        estimateBackendStatusCardHeight() +
        4.0f +
        estimatePerformanceCardHeight() +
        4.0f;
    const float layerRegionHeight = std::max( remainingPanelHeight - lowerSectionHeight, 160.0f );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 0.0f, 0.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 0.0f, 2.0f ) );
    ImGui::BeginChild( "LayerList", ImVec2( 0.0f, layerRegionHeight ), false );
    auto iconMenuItem = [&]( const char* iconKey, const char* label )
    {
        const auto startPos = ImGui::GetCursorScreenPos();
        if ( iconKey )
        {
            const auto it = iconTextures_.find( iconKey );
            if ( it != iconTextures_.end() )
            {
                ImGui::Image( ImTextureID( uintptr_t( it->second.texture ) ), ImVec2( 16.0f, 16.0f ), ImVec2( 0.0f, 0.0f ), ImVec2( 1.0f, 1.0f ), uiTextStrong_ );
                ImGui::SameLine( 0.0f, 8.0f );
            }
        }
        if ( ImGui::MenuItem( label ) )
            return true;
        if ( iconKey )
            ImGui::SetCursorScreenPos( ImVec2( startPos.x, ImGui::GetCursorScreenPos().y ) );
        return false;
    };
    auto drawLayerKindIcon = [&]( ImDrawList* drawList, const ImVec2& center, DataKind kind, ImU32 color )
    {
        if ( kind == DataKind::PointCloud )
        {
            drawList->AddCircleFilled( ImVec2( center.x - 5.0f, center.y + 2.5f ), 1.5f, color );
            drawList->AddCircleFilled( ImVec2( center.x - 1.5f, center.y - 3.0f ), 1.7f, color );
            drawList->AddCircleFilled( ImVec2( center.x + 3.5f, center.y - 0.5f ), 1.6f, color );
            drawList->AddCircleFilled( ImVec2( center.x + 5.0f, center.y + 3.5f ), 1.5f, color );
            drawList->AddCircleFilled( ImVec2( center.x + 0.5f, center.y + 4.0f ), 1.4f, color );
            return;
        }

        const ImVec2 p0( center.x - 6.0f, center.y + 4.5f );
        const ImVec2 p1( center.x, center.y - 5.5f );
        const ImVec2 p2( center.x + 6.5f, center.y + 4.5f );
        const ImVec2 p3( center.x - 0.5f, center.y + 1.0f );
        drawList->AddTriangle( p0, p1, p2, color, 1.3f );
        drawList->AddLine( p0, p3, color, 1.0f );
        drawList->AddLine( p1, p3, color, 1.0f );
        drawList->AddLine( p2, p3, color, 1.0f );
    };
    if ( objects_.empty() )
    {
        ImGui::TextDisabled( "%s", trc( "当前未打开任何数据。", "No data is currently open." ) );
    }
    else
    {
        constexpr float kLayerRowHeight = 23.0f;
        for ( std::size_t i = 0; i < objects_.size(); ++i )
        {
            auto& object = objects_[i];
            ImGui::PushID( int( i ) );
            ImGui::PushStyleColor( ImGuiCol_Header, object.selected ? uiAccent_ : ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
            ImGui::PushStyleColor( ImGuiCol_HeaderHovered, object.selected ? uiAccent_ : uiSurface2_ );
            ImGui::PushStyleColor( ImGuiCol_HeaderActive, uiAccent_ );
            ImGui::PushStyleVar( ImGuiStyleVar_FrameRounding, 0.0f );
            if ( ImGui::Selectable( "##row", object.selected, ImGuiSelectableFlags_AllowDoubleClick | ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap, ImVec2( 0.0f, kLayerRowHeight ) ) )
            {
                const ImGuiIO& io = ImGui::GetIO();
                if ( io.KeyShift && lastLayerSelectionIndex_ >= 0 && lastLayerSelectionIndex_ < int( objects_.size() ) )
                {
                    const int rangeBegin = std::min( lastLayerSelectionIndex_, int( i ) );
                    const int rangeEnd = std::max( lastLayerSelectionIndex_, int( i ) );
                    if ( !io.KeyCtrl )
                        clearSelection_();
                    for ( int selectedIndex = rangeBegin; selectedIndex <= rangeEnd; ++selectedIndex )
                        objects_[std::size_t( selectedIndex )].selected = true;
                }
                else if ( io.KeyCtrl )
                {
                    object.selected = !object.selected;
                }
                else
                {
                    clearSelection_();
                    object.selected = true;
                }
                lastLayerSelectionIndex_ = int( i );
                if ( ImGui::IsMouseDoubleClicked( ImGuiMouseButton_Left ) )
                {
                    camera_.fitToBounds( object.bounds );
                    invalidateViewProjectionCache_();
                }
            }
            ImGui::PopStyleVar();
            const ImVec2 rowMin = ImGui::GetItemRectMin();
            const ImVec2 rowMax = ImGui::GetItemRectMax();
            auto* drawList = ImGui::GetWindowDrawList();
            const float rowTextY = rowMin.y + 5.0f;
            const ImU32 textColor = ImGui::GetColorU32( object.selected ? ImVec4( 0.98f, 0.99f, 1.0f, 1.0f ) : uiTextStrong_ );
            const ImVec2 iconCenter( rowMin.x + 18.0f, rowMin.y + kLayerRowHeight * 0.5f );
            drawLayerKindIcon( drawList, iconCenter, object.kind, textColor );
            const ImVec2 textMin( rowMin.x + 34.0f, rowTextY - 1.0f );
            const ImVec2 textMax( rowMax.x - 30.0f, rowMax.y - 4.0f );
            drawList->PushClipRect( textMin, textMax, true );
            drawList->AddText( textMin, textColor, object.name.c_str() );
            drawList->PopClipRect();
            if ( ImGui::BeginPopupContextItem( "LayerContextMenu" ) )
            {
                if ( iconMenuItem( "fit", trc( "适配当前图层", "Fit layer" ) ) )
                {
                    camera_.fitToBounds( object.bounds );
                    invalidateViewProjectionCache_();
                }
                if ( iconMenuItem( "show_all", trc( "仅显示当前图层", "Show only this layer" ) ) )
                    setOnlyObjectVisible_( i );
                if ( iconMenuItem( "settings", trc( "重命名图层", "Rename layer" ) ) )
                {
                    renameLayerIndex_ = int( i );
                    std::fill( renameLayerBuffer_.begin(), renameLayerBuffer_.end(), '\0' );
                    const std::string clipped = object.name.substr( 0, renameLayerBuffer_.size() - 1 );
                    std::copy( clipped.begin(), clipped.end(), renameLayerBuffer_.begin() );
                    renameLayerDialogVisible_ = true;
                }
                if ( iconMenuItem( "remove", trc( "删除图层", "Delete layer" ) ) )
                {
                    renderBackend_->deleteSceneObjectGpu( object );
                    objects_.erase( objects_.begin() + std::ptrdiff_t( i ) );
                    ImGui::EndPopup();
                    ImGui::PopStyleColor( 3 );
                    ImGui::PopID();
                    break;
                }
                ImGui::Separator();
                if ( iconMenuItem( "open", trc( "添加图层", "Add layer" ) ) )
                {
                    openDialog_.openRequested = true;
                    openDialog_.pathInput.clear();
                }
                ImGui::EndPopup();
            }
            const auto it = iconTextures_.find( object.visible ? "show_all" : "hide_all" );
            if ( it != iconTextures_.end() )
            {
                constexpr float kVisibilityButtonRightInset = 14.0f;
                ImGui::SetCursorScreenPos( ImVec2( rowMax.x - 24.0f - kVisibilityButtonRightInset, rowMin.y + 4.0f ) );
                ImGui::PushStyleColor( ImGuiCol_Button, ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
                ImGui::PushStyleColor( ImGuiCol_ButtonHovered, ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
                ImGui::PushStyleColor( ImGuiCol_ButtonActive, ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
                if ( ImGui::ImageButton( "##visibility", ImTextureID( uintptr_t( it->second.texture ) ), ImVec2( 16.0f, 16.0f ), ImVec2( 0.0f, 0.0f ), ImVec2( 1.0f, 1.0f ), ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ), uiTextStrong_ ) )
                    setObjectVisible_( i, !object.visible );
                ImGui::PopStyleColor( 3 );
            }
            ImGui::PopStyleColor( 3 );
            ImGui::PopID();
        }
    }
    if ( ImGui::BeginPopupContextWindow( "LayerListContextMenu", ImGuiPopupFlags_MouseButtonRight | ImGuiPopupFlags_NoOpenOverItems ) )
    {
        if ( iconMenuItem( "open", trc( "添加图层", "Add layer" ) ) )
        {
            openDialog_.openRequested = true;
            openDialog_.pathInput.clear();
        }
        if ( iconMenuItem( "show_all", trc( "全部显示", "Show all" ) ) )
            setAllObjectsVisible_( true );
        if ( iconMenuItem( "hide_all", trc( "全部隐藏", "Hide all" ) ) )
            setAllObjectsVisible_( false );
        ImGui::EndPopup();
    }
    ImGui::EndChild();
    ImGui::PopStyleVar( 2 );

    Bounds allBounds = combinedBounds_();
    auto drawPropertyRow = [&]( const char* label, const std::string& value, bool accentValue = false )
    {
        const float labelWidth = 120.0f;
        ImGui::BeginGroup();

        ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted( label );
        ImGui::PopStyleColor();

        ImGui::SameLine( labelWidth );
        if ( accentValue )
            ImGui::PushStyleColor( ImGuiCol_Text, uiAccent_ );
        else
            ImGui::PushStyleColor( ImGuiCol_Text, uiTextStrong_ );

        ImGui::TextUnformatted( value.c_str() );
        ImGui::PopStyleColor();

        ImGui::EndGroup();
    };
    auto formatFloatLocal = [&]( float value, int precision )
    {
        std::ostringstream out;
        out << std::fixed << std::setprecision( precision ) << value;
        return out.str();
    };
    auto formatColor = [&]( const glm::vec3& color )
    {
        auto toByte = []( float value )
        {
            return int( std::clamp( value, 0.0f, 1.0f ) * 255.0f + 0.5f );
        };
        std::ostringstream out;
        out << toByte( color.x ) << ", "
            << toByte( color.y ) << ", "
            << toByte( color.z );
        return out.str();
    };

    auto drawInfoCard = [&]( const char* id, const char* title, bool& expanded, const auto& body )
    {
        const float headerHeight = 22.0f;
        const float headerWidth = std::max( ImGui::GetContentRegionAvail().x, 80.0f );
        const std::string headerId = std::string( id ) + "_Header";

        ImGui::BeginGroup();
        const ImVec2 minP = ImGui::GetCursorScreenPos();
        if ( ImGui::InvisibleButton( headerId.c_str(), ImVec2( headerWidth, headerHeight ) ) )
            expanded = !expanded;
        const bool hovered = ImGui::IsItemHovered();
        const ImVec2 maxP = ImVec2( minP.x + headerWidth, minP.y + headerHeight );
        auto* drawList = ImGui::GetWindowDrawList();

        drawList->AddRectFilled( minP, maxP, ImGui::GetColorU32( uiCardHeaderBg_ ), 0.0f );
        drawList->AddRect( minP, maxP, ImGui::GetColorU32( uiSeparator_ ), 0.0f, 0, 0.5f );
        if ( hovered )
            drawList->AddRectFilled( minP, maxP, ImGui::GetColorU32( ImVec4( 1.0f, 1.0f, 1.0f, 0.05f ) ), 4.0f );

        const ImU32 textColor = ImGui::GetColorU32( uiTextStrong_ );
        if ( expanded )
            drawList->AddTriangleFilled( ImVec2( minP.x + 8.0f, minP.y + 7.0f ), ImVec2( minP.x + 16.0f, minP.y + 7.0f ), ImVec2( minP.x + 12.0f, minP.y + 13.0f ), textColor );
        else
            drawList->AddTriangleFilled( ImVec2( minP.x + 9.0f, minP.y + 6.0f ), ImVec2( minP.x + 9.0f, minP.y + 14.0f ), ImVec2( minP.x + 15.0f, minP.y + 10.0f ), textColor );

        drawList->AddText( ImVec2( minP.x + 22.0f, minP.y + 3.0f ), textColor, title );

        if ( expanded )
        {
            ImGui::Indent( 8.0f );
            ImGui::Dummy( ImVec2( 0.0f, 4.0f ) );
            body();
            ImGui::Unindent( 8.0f );
            ImGui::Dummy( ImVec2( 0.0f, 4.0f ) );
        }
        ImGui::EndGroup();
    };

    drawInfoCard( "BackendStatusCard", trc( "后端状态", "Backend Status" ), backendStatusPanelExpanded_, [&]()
    {
        const double now = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch() ).count();
        const bool fresh = backendStatus_.generatedTime > 0.0 &&
            std::abs( now - backendStatus_.generatedTime ) <= 5.0;
        std::string serviceState;
        if ( !backendStatus_.ok )
            serviceState = trc( "未检测到", "Not detected" );
        else if ( backendStatus_.serviceStatus == "running" && fresh )
            serviceState = trc( "运行中", "Running" );
        else if ( backendStatus_.serviceStatus == "stopped" )
            serviceState = trc( "已停止", "Stopped" );
        else
            serviceState = trc( "无响应", "Stale" );
        drawPropertyRow( trc( "服务", "Service" ), serviceState,
                         backendStatus_.ok && backendStatus_.serviceStatus == "running" && fresh );
        if ( backendStatus_.ok )
            drawPropertyRow( trc( "数据接收", "Receiving" ),
                trc( "上传中 ", "Uploading " ) + HumanCount( backendStatus_.uploadingFileCount ) +
                trc( " / 已就绪 ", " / Ready " ) + HumanCount( backendStatus_.readyFileCount ) );

        const LocalBackendWindowStatus* current = nullptr;
        const VdbMapInfo* selectedMap = nullptr;
        if ( selectedVdbMapIndex_ >= 0 && selectedVdbMapIndex_ < int( vdbMaps_.size() ) )
            selectedMap = &vdbMaps_[std::size_t( selectedVdbMapIndex_ )];
        for ( const auto& window : backendStatus_.windows )
        {
            if ( selectedMap && ( window.mapId != selectedMap->mapId ||
                                  window.versionId != selectedMap->versionId ) )
                continue;
            if ( window.status == "collecting" || window.status == "updating" )
            {
                current = &window;
                break;
            }
            if ( !current )
                current = &window;
        }
        if ( !current && !selectedMap && !backendStatus_.windows.empty() )
            current = &backendStatus_.windows.front();

        if ( !current )
        {
            drawPropertyRow( trc( "时间窗口", "Window" ), trc( "暂无", "None" ) );
            if ( !backendStatus_.ok )
                ImGui::TextWrapped( "%s", trc(
                    "启动 backend_server 后将自动显示实时状态。",
                    "Start backend_server to show live status." ) );
            return;
        }

        auto shortTime = []( double timestamp )
        {
            const auto value = static_cast<std::time_t>( timestamp );
            std::tm tm{};
            localtime_r( &value, &tm );
            std::ostringstream out;
            out << std::put_time( &tm, "%H:%M:%S" );
            return out.str();
        };
        auto stateText = [&]( const std::string& status )
        {
            if ( status == "collecting" ) return std::string( trc( "接收中", "Collecting" ) );
            if ( status == "updating" ) return std::string( trc( "更新中", "Updating" ) );
            if ( status == "committed" ) return std::string( trc( "已完成", "Committed" ) );
            if ( status == "failed" ) return std::string( trc( "失败", "Failed" ) );
            if ( status == "skipped" ) return std::string( trc( "无数据跳过", "Skipped" ) );
            if ( status == "accepted" ) return std::string( trc( "已接收", "Accepted" ) );
            return status.empty() ? std::string( "-" ) : status;
        };

        drawPropertyRow( trc( "地图", "Map" ), current->mapId );
        drawPropertyRow( trc( "窗口", "Window" ),
            shortTime( current->startTime ) + " - " + shortTime( current->endTime ) );
        drawPropertyRow( trc( "窗口状态", "Window State" ), stateText( current->status ),
                         current->status == "collecting" || current->status == "updating" );
        if ( current->status == "collecting" )
        {
            const long long remaining = static_cast<long long>(
                std::max( 0.0, current->endTime - now ) );
            drawPropertyRow( trc( "剩余时间", "Remaining" ),
                std::to_string( remaining / 60 ) + "m " +
                std::to_string( remaining % 60 ) + "s" );
        }
        drawPropertyRow( trc( "接收批次", "Batches" ),
            HumanCount( current->batches.size() ) );
        drawPropertyRow( trc( "文件", "Files" ),
            "add " + HumanCount( current->addedFileCount ) +
            " / remove " + HumanCount( current->removedFileCount ) );
        if ( !current->taskId.empty() )
            drawPropertyRow( trc( "更新任务", "Update Task" ), current->taskId );
        const std::size_t shown = std::min<std::size_t>( current->batches.size(), 3 );
        for ( std::size_t i = 0; i < shown; ++i )
        {
            const auto& batch = current->batches[i];
            ImGui::TextWrapped( "%s: %s (A%llu/R%llu)",
                batch.vehicleId.c_str(), stateText( batch.status ).c_str(),
                static_cast<unsigned long long>( batch.addedFileCount ),
                static_cast<unsigned long long>( batch.removedFileCount ) );
        }
        if ( !current->errorMessage.empty() )
        {
            ImGui::PushStyleColor( ImGuiCol_Text, ImVec4( 0.95f, 0.36f, 0.30f, 1.0f ) );
            ImGui::TextWrapped( "%s", current->errorMessage.c_str() );
            ImGui::PopStyleColor();
        }
    } );

    ImGui::Dummy( ImVec2( 0.0f, 6.0f ) );

    drawInfoCard( "InformationCard", trc( "属性", "Properties" ), infoPanelExpanded_, [&]()
    {
        drawPropertyRow( trc( "打开对象数", "Opened Objects" ), HumanCount( objects_.size() ) );
        drawPropertyRow( trc( "选中对象数", "Selected Objects" ), HumanCount( selectedCount_() ) );
        if ( allBounds.valid )
            drawPropertyRow( trc( "场景尺寸", "Scene Size" ), FormatVec3( allBounds.size() ) );

        bool hasSelected = false;
        for ( const auto& object : objects_ )
        {
            if ( !object.selected )
                continue;
            hasSelected = true;
            ImGui::Separator();
            drawPropertyRow( trc( "对象名称", "Object Name" ), object.name );
            drawPropertyRow( trc( "对象类型", "Object Type" ),
                object.kind == DataKind::PointCloud ? trc( "点云", "Point Cloud" ) : trc( "网格", "Mesh" ) );
            if ( object.kind == DataKind::PointCloud )
            {
                std::size_t cachedChunkCount = 0;
                std::size_t cachedBytes = 0;
                for ( const auto& chunkGpu : object.pointChunkGpus )
                {
                    if ( chunkGpu.gpu.vao )
                    {
                        ++cachedChunkCount;
                        cachedBytes += chunkGpu.gpuBytes;
                    }
                }
                drawPropertyRow( trc( "点数", "Points" ), HumanCount( object.rawPointCount ) );
                drawPropertyRow( trc( "活跃点数", "Active Points" ), HumanCount( object.activePointCount ) );
                drawPropertyRow( trc( "GPU点数", "GPU Points" ), HumanCount( object.renderedPointCount ) );
                drawPropertyRow( trc( "当前块数", "Rendered Chunks" ),
                    HumanCount( object.renderedChunkCount ) + " / " + HumanCount( object.pointChunks.size() ) );
                drawPropertyRow( trc( "缓存", "Cache" ),
                    HumanCount( cachedChunkCount ) + " / " + formatFloatLocal( float( cachedBytes ) / ( 1024.0f * 1024.0f ), 1 ) + " MB" );
            }
            else
            {
                drawPropertyRow( trc( "顶点数", "Vertices" ), HumanCount( object.rawVertexCount ) );
                drawPropertyRow( trc( "三角面数", "Faces" ), HumanCount( object.rawFaceCount ) );
            }
            const Bounds& localBounds = object.localBounds.valid ? object.localBounds : object.bounds;
            drawPropertyRow( trc( "局部包围盒尺寸", "Local Box Size" ), FormatVec3( localBounds.size() ) );
            drawPropertyRow( trc( "局部包围盒中心", "Local Box Center" ), FormatVec3( localBounds.center() ) );
        }
        if ( !hasSelected )
            drawPropertyRow( trc( "对象名称", "Object Name" ), trc( "-", "-" ) );
    } );

    ImGui::Dummy( ImVec2( 0.0f, 6.0f ) );
    drawInfoCard( "PerformanceCard", trc( "显示", "Display" ), performancePanelExpanded_, [&]()
    {
        const double displayFrameMs = smoothedFrameTimeMs_ > 0.0 ? smoothedFrameTimeMs_ : frameTimeMs_;
        const double fps = displayFrameMs > 1e-3 ? ( 1000.0 / displayFrameMs ) : 0.0;
        drawPropertyRow( trc( "点云渲染预算", "Point Cloud Budget" ), HumanCount( maxRenderedPoints_ ) );
        drawPropertyRow( trc( "当前生效预算", "Active Point Budget" ), HumanCount( currentPointRenderBudget_() ), true );
        drawPropertyRow( trc( "块缓存预算", "Chunk Cache Budget" ),
            formatFloatLocal( float( pointChunkGpuCacheBudgetBytes_ ) / ( 1024.0f * 1024.0f ), 0 ) + " MB" );
        drawPropertyRow( trc( "点大小", "Point Size" ), formatFloatLocal( pointCloudPointSize_, 1 ) + " px" );
        drawPropertyRow( trc( "着色模式", "Color Mode" ), pointColorModeLabel_(), true );
        drawPropertyRow( trc( "背景渐变", "Background Gradient" ), viewportGradientEnabled_ ? trc( "开启", "On" ) : trc( "关闭", "Off" ) );
        drawPropertyRow( trc( "顶部颜色", "Top Color" ), formatColor( viewportClearColor_ ) );
        drawPropertyRow( trc( "底部颜色", "Bottom Color" ), formatColor( viewportGradientBottomColor_ ) );
        drawPropertyRow( trc( "圆形点", "Round Points" ), roundPointSprites_ ? trc( "开启", "On" ) : trc( "关闭", "Off" ) );
        drawPropertyRow( trc( "帧时间", "Frame Time" ),
            formatFloatLocal( float( displayFrameMs ), 1 ) + " ms / " + formatFloatLocal( float( fps ), 1 ) + " FPS", true );
        drawPropertyRow( trc( "渲染CPU时间", "Render CPU Time" ), formatFloatLocal( float( renderCpuTimeMsLastFrame_ ), 2 ) + " ms" );
        drawPropertyRow( trc( "Terra绘制CPU", "Terra Draw CPU" ), formatFloatLocal( float( texturedMeshDrawCpuTimeMsLastFrame_ ), 2 ) + " ms" );
        drawPropertyRow( trc( "Terra可见块", "Visible Terra Blocks" ), HumanCount( texturedMeshVisibleObjectsLastFrame_ ) );
        drawPropertyRow( trc( "Terra子网格", "Visible Terra Submeshes" ),
            HumanCount( texturedMeshDrawnSubmeshesLastFrame_ ) + " / " + HumanCount( texturedMeshVisibleSubmeshesLastFrame_ ) );
        drawPropertyRow( trc( "Terra三角面", "Drawn Terra Triangles" ), HumanCount( texturedMeshDrawnTrianglesLastFrame_ ) );
        drawPropertyRow( trc( "Terra驻留", "Terra Residency" ),
            HumanCount( texturedMeshResidentSubmeshesLastFrame_ ) + " / " +
            formatFloatLocal( float( texturedMeshResidentBytesLastFrame_ ) / ( 1024.0f * 1024.0f ), 1 ) + " MB" );
        drawPropertyRow( trc( "交互降采样", "Adaptive LOD" ), adaptivePointCloudLod_ ? trc( "开启", "On" ) : trc( "关闭", "Off" ) );
        drawPropertyRow( trc( "过渡平滑", "Transition Smoothing" ), smoothPointCloudTransitions_ ? trc( "开启", "On" ) : trc( "关闭", "Off" ) );
        drawPropertyRow( "EDL", edlEnabled_ ? trc( "开启", "On" ) : trc( "关闭", "Off" ) );
        drawPropertyRow( trc( "渲染风格", "Render Style" ),
            modelRenderStyle_ == ModelRenderStyle::Flat ? trc( "纯色", "Flat" ) :
            ( modelRenderStyle_ == ModelRenderStyle::Wireframe ? trc( "线框", "Wireframe" ) :
            ( modelRenderStyle_ == ModelRenderStyle::Shaded ? trc( "实体", "Shaded" ) : trc( "实体+边线", "Shaded + edges" ) ) ) );
    } );

    const float resizeHitWidth = 16.0f;
    const ImVec2 windowPos = ImGui::GetWindowPos();
    const ImVec2 windowSize = ImGui::GetWindowSize();
    const float screenX = panelDockOnRight_ ? windowPos.x : ( windowPos.x + windowSize.x - resizeHitWidth );

    const ImVec2 hitRectMin = ImVec2( screenX, windowPos.y + kLayerToolbarHeight );
    const ImVec2 hitRectMax = ImVec2( screenX + resizeHitWidth, windowPos.y + windowSize.y );
    const bool resizeHovered = ImGui::IsMouseHoveringRect( hitRectMin, hitRectMax );
    const bool resizeClicked = resizeHovered && ImGui::IsMouseClicked( 0 );

    const float visualX = panelDockOnRight_ ? windowPos.x : ( windowPos.x + windowSize.x - 1.0f );

    if ( resizeHovered || panelResizeActive_ )
    {
        ImGui::GetForegroundDrawList()->AddLine(
            ImVec2( visualX, hitRectMin.y ),
            ImVec2( visualX, hitRectMax.y ),
            ImGui::GetColorU32( uiAccent_ ),
            3.0f );
        ImGui::SetMouseCursor( ImGuiMouseCursor_ResizeEW );
    }

    if ( resizeClicked )
        panelResizeActive_ = true;
    if ( panelResizeActive_ )
    {
        if ( ImGui::IsMouseDown( ImGuiMouseButton_Left ) )
        {
            const float mouseX = ImGui::GetMousePos().x;
            const float desiredWidth = panelDockOnRight_ ? ( float( windowWidth_ ) - mouseX ) : mouseX;
            panelWidth_ = std::clamp( desiredWidth, kMinPanelWidth_, kMaxPanelWidth_ );
        }
        else
        {
            panelResizeActive_ = false;
            saveSettings_();
        }
    }

    ImGui::End();
    ImGui::PopStyleVar( 2 );
}

void MineSceneApp::drawGlFilterToolbar_()
{
    if ( viewportRect_.size.x <= 0.0f || viewportRect_.size.y <= 0.0f )
        return;

    const float toolbarX = viewportRect_.pos.x + viewportRect_.size.x;
    ImGui::SetNextWindowPos( ImVec2( toolbarX, kRibbonHeight_ ) );
    ImGui::SetNextWindowSize( ImVec2( kGlFilterToolbarWidth_, viewportRect_.size.y ) );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 6.0f, 8.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 0.0f, 6.0f ) );
    ImGui::Begin( "GLFilterToolbar", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
        ImGuiWindowFlags_NoSavedSettings );

    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiRibbonBg_ ) );
        drawList->AddLine( ImVec2( pMin.x, pMin.y ), ImVec2( pMin.x, pMax.y ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
    }

    ImGui::PushStyleVar( ImGuiStyleVar_FramePadding, ImVec2( 2.0f, 2.0f ) );
    auto toolSeparator = [&]()
    {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddLine(
            ImVec2( p.x + 4.0f, p.y + 1.0f ),
            ImVec2( p.x + kGlFilterToolbarWidth_ - 16.0f, p.y + 1.0f ),
            ImGui::GetColorU32( uiSeparator_ ), 1.0f );
        ImGui::Dummy( ImVec2( 0.0f, 5.0f ) );
    };

    ImGui::PushStyleColor( ImGuiCol_Button, edlEnabled_ ? uiAccentSoft_ : uiSurface1_ );
    ImGui::PushStyleColor( ImGuiCol_ButtonHovered, uiSurface3_ );
    ImGui::PushStyleColor( ImGuiCol_ButtonActive, uiAccent_ );
    if ( ImGui::Button( "EDL##GlToolbar", ImVec2( 34.0f, 26.0f ) ) )
    {
        edlEnabled_ = !edlEnabled_;
        statusMessage_ = edlEnabled_
            ? trc( "已启用 Eye-Dome Lighting", "Eye-Dome Lighting enabled" )
            : trc( "已关闭 Eye-Dome Lighting", "Eye-Dome Lighting disabled" );
        saveSettings_();
    }
    if ( ImGui::IsItemHovered() )
        ImGui::SetTooltip( "%s", trc( "CloudCompare 风格 EDL 深度增强", "CloudCompare-style EDL depth enhancement" ) );
    ImGui::PopStyleColor( 3 );

    toolSeparator();
    if ( iconButton_( "fit", trc( "适配全部数据", "Fit data" ), ImVec2( 26.0f, 26.0f ) ) )
    {
        camera_.fitToBounds( combinedBounds_() );
        invalidateViewProjectionCache_();
        lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
        refreshPointCloudRenderBudget_();
    }
    if ( iconButton_( camera_.perspective() ? "projection_p" : "projection_o", trc( "切换投影模式", "Toggle projection" ), ImVec2( 26.0f, 26.0f ) ) )
    {
        camera_.toggleProjection();
        invalidateViewProjectionCache_();
        saveSettings_();
    }

    toolSeparator();
    if ( iconButton_( "top", trc( "顶视图", "Top view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Top );
    if ( iconButton_( "bottom", trc( "底视图", "Bottom view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Bottom );
    if ( iconButton_( "front", trc( "前视图", "Front view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Front );
    if ( iconButton_( "back", trc( "后视图", "Back view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Back );
    if ( iconButton_( "left", trc( "左视图", "Left view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Left );
    if ( iconButton_( "right", trc( "右视图", "Right view" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Right );
    if ( iconButton_( "iso", trc( "等轴测视图 1", "Isometric view 1" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::Isometric );
    if ( iconButton_( "iso2", trc( "等轴测视图 2", "Isometric view 2" ), ImVec2( 26.0f, 26.0f ) ) )
        setViewPreset_( ViewPreset::IsometricOpposite );

    toolSeparator();
    if ( iconButton_( "settings", trc( "设置", "Open settings" ), ImVec2( 26.0f, 26.0f ) ) )
        settingsDialogVisible_ = true;

    ImGui::PopStyleVar();
    ImGui::End();
    ImGui::PopStyleVar( 2 );
}

void MineSceneApp::drawConsolePanel_()
{
    const float bottomReserved = std::min( kConsoleHeight_, std::max( 0.0f, float( windowHeight_ ) - kRibbonHeight_ - 220.0f ) );
    if ( bottomReserved <= 1.0f )
        return;

    ImGui::SetNextWindowPos( ImVec2( 0.0f, float( windowHeight_ ) - bottomReserved ) );
    ImGui::SetNextWindowSize( ImVec2( float( windowWidth_ ), bottomReserved ) );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 6.0f, 3.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 6.0f, 3.0f ) );
    ImGui::Begin( "ConsolePanel", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
        ImGuiWindowFlags_NoSavedSettings );

    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiSurface0_ ) );
        drawList->AddLine( ImVec2( pMin.x, pMin.y ), ImVec2( pMax.x, pMin.y ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
    }

    ImGui::PushStyleColor( ImGuiCol_Text, uiTextStrong_ );
    ImGui::TextUnformatted( trc( "控制台", "Console" ) );
    ImGui::PopStyleColor();
    ImGui::SameLine();
    ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
    ImGui::Text( "| %s: %s | %s: %s",
        trc( "对象", "Objects" ), HumanCount( objects_.size() ).c_str(),
        trc( "选中", "Selected" ), HumanCount( selectedCount_() ).c_str() );
    ImGui::PopStyleColor();
    ImGui::Separator();

    ImGui::PushStyleColor( ImGuiCol_ChildBg, uiCardBg_ );
    ImGui::BeginChild( "ConsoleLines", ImVec2( 0.0f, 0.0f ), true );
    ImGui::PopStyleColor();

    auto consoleLine = [&]( const char* channel, const std::string& text, const ImVec4& color )
    {
        if ( text.empty() )
            return;
        ImGui::PushStyleColor( ImGuiCol_Text, color );
        ImGui::Text( "[%s]", channel );
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::TextWrapped( "%s", text.c_str() );
    };
    auto formatSecondsLocal = []( double seconds )
    {
        std::ostringstream out;
        out << std::fixed << std::setprecision( seconds < 10.0 ? 3 : 2 ) << seconds << " s";
        return out.str();
    };

    consoleLine( "MineScene", statusMessage_, uiTextMuted_ );
    std::string loadProgressLine;
    if ( loadProgress_ )
    {
        std::scoped_lock lock( loadProgress_->mutex );
        if ( loadProgress_->active )
            loadProgressLine = loadProgress_->title + " - " + loadProgress_->detail;
    }
    if ( !loadProgressLine.empty() )
        consoleLine( "Load", loadProgressLine, uiAccent_ );

    std::string vdbProgressLine;
    if ( vdbQueryProgress_ )
    {
        std::scoped_lock lock( vdbQueryProgress_->mutex );
        if ( vdbQueryProgress_->active )
            vdbProgressLine = vdbQueryProgress_->title + " - " + vdbQueryProgress_->detail;
    }
    if ( !vdbProgressLine.empty() )
        consoleLine( "VDB", vdbProgressLine, uiAccent_ );
    if ( !vdbQueryStatusMessage_.empty() )
        consoleLine( "VDB", vdbQueryStatusMessage_, uiTextMuted_ );
    if ( !lastVdbQueryResult_.outputPath.empty() )
    {
        const std::string state = lastVdbQueryResult_.ok
            ? trc( "成功", "Success" )
            : ( lastVdbQueryResult_.canceled ? trc( "已取消", "Canceled" ) : trc( "失败", "Failed" ) );
        consoleLine( "Query",
            state + " | " + trc( "耗时", "Elapsed" ) + ": " + formatSecondsLocal( lastVdbQueryResult_.elapsedSeconds ) +
            " | " + trc( "点数", "Points" ) + ": " + HumanCount( lastVdbQueryResult_.outputPoints ) +
            " | PLY: " + lastVdbQueryResult_.outputPath.string(),
            lastVdbQueryResult_.ok ? uiAccent_ : uiTextMuted_ );
    }

    ImGui::EndChild();
    ImGui::End();
    ImGui::PopStyleVar( 2 );
}

} // namespace ms
