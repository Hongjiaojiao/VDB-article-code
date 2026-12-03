#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace ms
{

void MineSceneApp::drawLanguageSelector_()
{
    int current = language_ == UiLanguage::SimplifiedChinese ? 0 : 1;
    ImGui::SetNextItemWidth( 140.0f );
    if ( ImGui::Combo( "##Language", &current, "简体中文\0English\0" ) )
    {
        language_ = current == 0 ? UiLanguage::SimplifiedChinese : UiLanguage::English;
        if ( window_ )
            glfwSetWindowTitle( window_, windowTitle_() );
        statusMessage_ = language_ == UiLanguage::SimplifiedChinese
            ? "已切换为简体中文界面"
            : "Switched to English UI";
        saveSettings_();
    }
    if ( ImGui::IsItemHovered() )
        ImGui::SetTooltip( "%s", trc( "界面语言", "UI language" ) );
}

bool MineSceneApp::iconButton_( const std::string& key, const char* tooltip, const ImVec2& size, bool active )
{
    const auto it = iconTextures_.find( key );
    if ( it == iconTextures_.end() )
        return false;

    ImGui::PushStyleColor( ImGuiCol_Button, active ? uiAccentSoft_ : ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
    ImGui::PushStyleColor( ImGuiCol_ButtonHovered, uiSurface3_ );
    ImGui::PushStyleColor( ImGuiCol_ButtonActive, active ? uiAccent_ : uiSurface2_ );
    if ( active )
        ImGui::PushStyleColor( ImGuiCol_Border, uiAccent_ );
    const bool pressed = ImGui::ImageButton( tooltip, ImTextureID( uintptr_t( it->second.texture ) ), size, ImVec2( 0.0f, 0.0f ), ImVec2( 1.0f, 1.0f ), ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ), ImGui::GetStyleColorVec4( ImGuiCol_Text ) );
    if ( active )
        ImGui::PopStyleColor();
    ImGui::PopStyleColor( 3 );
    if ( ImGui::IsItemHovered() && tooltip )
        ImGui::SetTooltip( "%s", tooltip );
    return pressed;
}

void MineSceneApp::drawUi_()
{
    drawRibbon_();
    drawRightPanel_();
    drawGlFilterToolbar_();
    drawConsolePanel_();
    drawViewportOverlay_();
    drawSettingsDialog_();
    drawRenameLayerDialog_();
    drawVdbQueryDialog_();
    drawUpdateWindowSettingsDialog_();
    drawInitialMapBuildDialog_();
    drawTerrainMeshDialog_();
    drawFileDialog_();
    drawInitialMapFileDialog_();
    drawLoadingOverlay_();
}

void MineSceneApp::drawRibbon_()
{
    ImGui::SetNextWindowPos( ImVec2( 0.0f, 0.0f ) );
    ImGui::SetNextWindowSize( ImVec2( float( windowWidth_ ), kRibbonHeight_ ) );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 0.0f, 0.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 0.0f, 0.0f ) );
    ImGui::Begin( "Ribbon", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
        ImGuiWindowFlags_NoSavedSettings );
    
    // Row 1: Title Bar (28.0f)
    ImGui::BeginChild( "RibbonHeader", ImVec2( 0.0f, 28.0f ), false, ImGuiWindowFlags_NoScrollbar );
    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiRibbonHeaderBg_ ) );
    }

    const float headerY = 2.0f;
    const float logoX = 12.0f;
    const float logoY = 2.0f;
    const float logoW = 28.0f;
    const float logoH = 24.0f;
    const float titleX = 48.0f;

    // Draw Logo
    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 base = ImGui::GetWindowPos();
        const ImVec2 minP( base.x + logoX, base.y + logoY );
        const ImVec2 maxP( minP.x + logoW, minP.y + logoH );
        drawList->AddRectFilled( minP, maxP, ImGui::GetColorU32( ImVec4( 0.10f, 0.12f, 0.15f, 1.0f ) ), 6.0f );
        drawList->AddRect( minP, maxP, ImGui::GetColorU32( ImVec4( 0.25f, 0.29f, 0.35f, 1.0f ) ), 6.0f, 0, 1.0f );

        const ImU32 soil = ImGui::GetColorU32( ImVec4( 0.66f, 0.44f, 0.18f, 1.0f ) );
        const ImU32 bench = ImGui::GetColorU32( ImVec4( 0.90f, 0.67f, 0.22f, 1.0f ) );
        const ImU32 accent = ImGui::GetColorU32( ImVec4( 0.20f, 0.72f, 0.86f, 1.0f ) );
        const ImU32 sky = ImGui::GetColorU32( ImVec4( 0.15f, 0.18f, 0.22f, 1.0f ) );
        drawList->AddRectFilled( ImVec2( minP.x + 2.0f, minP.y + 2.0f ), ImVec2( maxP.x - 2.0f, minP.y + 9.0f ), sky, 4.0f );
        const ImVec2 pitTopL( minP.x + 4.0f, minP.y + 10.0f );
        const ImVec2 pitTopR( maxP.x - 4.0f, minP.y + 10.0f );
        const ImVec2 pitBottom( minP.x + logoW * 0.50f, maxP.y - 3.0f );
        const ImVec2 pitPoly[] = { pitTopL, pitTopR, pitBottom };
        drawList->AddConvexPolyFilled( pitPoly, 3, soil );
        drawList->AddLine( ImVec2( minP.x + 6.0f, minP.y + 11.0f ), ImVec2( minP.x + 13.0f, maxP.y - 4.0f ), bench, 1.5f );
        drawList->AddLine( ImVec2( maxP.x - 6.0f, minP.y + 11.0f ), ImVec2( maxP.x - 13.0f, maxP.y - 4.0f ), bench, 1.5f );
        drawList->AddLine( ImVec2( minP.x + 9.0f, minP.y + 14.0f ), ImVec2( maxP.x - 9.0f, minP.y + 14.0f ), bench, 1.2f );
        drawList->AddLine( ImVec2( minP.x + 11.0f, minP.y + 17.0f ), ImVec2( maxP.x - 11.0f, minP.y + 17.0f ), bench, 1.2f );
        drawList->AddLine( ImVec2( minP.x + 20.0f, minP.y + 6.0f ), ImVec2( minP.x + 24.0f, minP.y + 10.0f ), accent, 1.4f );
        drawList->AddLine( ImVec2( minP.x + 22.0f, minP.y + 4.0f ), ImVec2( minP.x + 22.0f, minP.y + 8.5f ), accent, 1.4f );
        drawList->AddCircleFilled( ImVec2( minP.x + 8.0f, minP.y + 6.0f ), 1.6f, accent );
    }

    // Draw Title
    ImGui::SetCursorPos( ImVec2( titleX, headerY ) );
    ImGui::AlignTextToFramePadding();
    ImGui::PushStyleColor( ImGuiCol_Text, uiRibbonHeaderText_ );
    const char* titleText = windowTitle_();
    ImGui::TextUnformatted( titleText );
    ImGui::PopStyleColor();

    // Window Controls
    const float buttonWidth = 28.0f;
    const float maximizeWidth = 28.0f;
    const float languageWidth = 140.0f;
    const float controlSpacing = 6.0f;
    const float rightMargin = 8.0f;
    const float headerRight = ImGui::GetWindowContentRegionMax().x;
    const float controlsWidth = languageWidth + buttonWidth * 2 + maximizeWidth + controlSpacing * 3;
    const float controlsStartX = headerRight - rightMargin - controlsWidth;

    auto drawWindowControl = [&]( const char* id, const ImVec2& size,
                                  const ImVec4& hoverColor, const ImVec4& activeColor,
                                  const char* tooltip, const auto& onClick, const auto& drawGlyph )
    {
        ImGui::PushStyleColor( ImGuiCol_Button, ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
        ImGui::PushStyleColor( ImGuiCol_ButtonHovered, hoverColor );
        ImGui::PushStyleColor( ImGuiCol_ButtonActive, activeColor );
        ImGui::PushID( id );
        if ( ImGui::Button( "##WindowControl", size ) ) onClick();
        drawGlyph( ImGui::GetWindowDrawList(), ImGui::GetItemRectMin(), ImGui::GetItemRectMax() );
        if ( ImGui::IsItemHovered() && tooltip ) ImGui::SetTooltip( "%s", tooltip );
        ImGui::PopID();
        ImGui::PopStyleColor( 3 );
    };

    ImGui::SetCursorPos( ImVec2( controlsStartX, headerY ) );
    drawLanguageSelector_();
    ImGui::SameLine( 0.0f, controlSpacing );
    drawWindowControl( "MinimizeWindow", ImVec2( buttonWidth, 24.0f ), uiSurface3_, uiSurface2_, trc( "最小化窗口", "Minimize window" ), [&]() { glfwIconifyWindow( window_ ); },
        [&]( ImDrawList* drawList, const ImVec2& rectMin, const ImVec2& rectMax ) {
            const float y = rectMax.y - 7.0f;
            drawList->AddLine( ImVec2( rectMin.x + 7.0f, y ), ImVec2( rectMax.x - 7.0f, y ), ImGui::GetColorU32( uiRibbonHeaderText_ ), 1.6f );
        } );
    ImGui::SameLine( 0.0f, controlSpacing );
    const bool maximized = glfwGetWindowAttrib( window_, GLFW_MAXIMIZED ) == GLFW_TRUE;
    drawWindowControl( "ToggleMaximizeWindow", ImVec2( maximizeWidth, 24.0f ), uiSurface3_, uiSurface2_, maximized ? trc( "还原窗口", "Restore window" ) : trc( "最大化窗口", "Maximize window" ), [&](){ if ( maximized ) glfwRestoreWindow( window_ ); else glfwMaximizeWindow( window_ ); },
        [&]( ImDrawList* drawList, const ImVec2& rectMin, const ImVec2& rectMax ) {
            const ImU32 color = ImGui::GetColorU32( uiRibbonHeaderText_ );
            if ( maximized ) {
                drawList->AddRect( ImVec2( rectMin.x + 8.0f, rectMin.y + 8.0f ), ImVec2( rectMax.x - 9.0f, rectMax.y - 7.0f ), color, 0.0f, 0, 1.2f );
                drawList->AddRect( ImVec2( rectMin.x + 10.0f, rectMin.y + 6.0f ), ImVec2( rectMax.x - 7.0f, rectMax.y - 9.0f ), color, 0.0f, 0, 1.2f );
            } else {
                drawList->AddRect( ImVec2( rectMin.x + 8.0f, rectMin.y + 7.0f ), ImVec2( rectMax.x - 8.0f, rectMax.y - 7.0f ), color, 0.0f, 0, 1.2f );
            }
        } );
    ImGui::SameLine( 0.0f, controlSpacing );
    drawWindowControl( "CloseWindow", ImVec2( buttonWidth, 24.0f ), uiDanger_, uiDangerActive_, trc( "关闭窗口", "Close window" ), [&]() { glfwSetWindowShouldClose( window_, GLFW_TRUE ); },
        [&]( ImDrawList* drawList, const ImVec2& rectMin, const ImVec2& rectMax ) {
            const ImU32 color = ImGui::GetColorU32( uiRibbonHeaderText_ );
            drawList->AddLine( ImVec2( rectMin.x + 8.0f, rectMin.y + 7.0f ), ImVec2( rectMax.x - 8.0f, rectMax.y - 7.0f ), color, 1.4f );
            drawList->AddLine( ImVec2( rectMin.x + 8.0f, rectMax.y - 7.0f ), ImVec2( rectMax.x - 8.0f, rectMin.y + 7.0f ), color, 1.4f );
        } );
    
    // Drag Zone
    const float dragStartX = titleX + ImGui::CalcTextSize( titleText ).x + 12.0f;
    const float dragWidth = controlsStartX - dragStartX - 12.0f;
    if ( dragWidth > 20.0f )
    {
        ImGui::SetCursorPos( ImVec2( dragStartX, headerY ) );
        ImGui::InvisibleButton( "RibbonDragZone", ImVec2( dragWidth, 24.0f ) );
        if ( ImGui::IsItemActivated() )
        {
            ribbonDragActive_ = true;
            ribbonDragMouseStart_ = ImGui::GetMousePos();
            glfwGetWindowPos( window_, &ribbonDragWindowStartX_, &ribbonDragWindowStartY_ );
        }
        if ( ribbonDragActive_ )
        {
            if ( ImGui::IsMouseDown( ImGuiMouseButton_Left ) )
            {
                const ImVec2 mousePos = ImGui::GetMousePos();
                glfwSetWindowPos( window_, ribbonDragWindowStartX_ + int( mousePos.x - ribbonDragMouseStart_.x ), ribbonDragWindowStartY_ + int( mousePos.y - ribbonDragMouseStart_.y ) );
            }
            else ribbonDragActive_ = false;
        }
    }
    ImGui::EndChild();

    // Row 2: CloudCompare-style menu row.
    ImGui::BeginChild( "MainMenuRow", ImVec2( 0.0f, 24.0f ), false, ImGuiWindowFlags_NoScrollbar );
    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiRibbonBg_ ) );
        drawList->AddLine( ImVec2( pMin.x, pMax.y - 0.5f ), ImVec2( pMax.x, pMax.y - 0.5f ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
    }
    auto menuButton = [&]( const char* id, const char* label, float width )
    {
        ImGui::PushStyleColor( ImGuiCol_Button, ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
        ImGui::PushStyleColor( ImGuiCol_ButtonHovered, uiSurface2_ );
        ImGui::PushStyleColor( ImGuiCol_ButtonActive, uiSurface3_ );
        ImGui::PushStyleColor( ImGuiCol_Text, uiRibbonTextStrong_ );
        if ( ImGui::Button( label, ImVec2( width, 20.0f ) ) )
            ImGui::OpenPopup( id );
        ImGui::PopStyleColor( 4 );
        return ImGui::BeginPopup( id );
    };
    auto setPointColorMode = [&]( PointColorMode mode )
    {
        pointColorMode_ = mode;
        edlNeutralPointColor_ = pointColorMode_ == PointColorMode::Neutral;
        statusMessage_ = std::string( trc( "着色模式：", "Color mode: " ) ) + pointColorModeLabel_();
        saveSettings_();
    };
    ImGui::SetCursorPos( ImVec2( 8.0f, 2.0f ) );
    if ( menuButton( "FileMenu", trc( "文件", "File" ), 44.0f ) )
    {
        if ( ImGui::MenuItem( trc( "打开数据", "Open data" ) ) )
        {
            openDialog_.openRequested = true;
            openDialog_.pathInput.clear();
        }
        if ( ImGui::MenuItem( trc( "构建初始 VDB 地图", "Build initial VDB map" ) ) )
        {
            initialMapBuildDialogVisible_ = true;
        }
        if ( ImGui::MenuItem( trc( "VDB 查询", "VDB query" ) ) )
        {
            vdbQueryDialogVisible_ = true;
            if ( !vdbMapsScanned_ )
                refreshVdbMaps_();
        }
        ImGui::EndPopup();
    }
    ImGui::SameLine( 0.0f, 2.0f );
    if ( menuButton( "EditMenu", trc( "编辑", "Edit" ), 44.0f ) )
    {
        if ( ImGui::MenuItem( trc( "清空选择", "Clear selection" ), nullptr, false, selectedCount_() > 0 ) )
            clearSelection_();
        ImGui::EndPopup();
    }
    ImGui::SameLine( 0.0f, 2.0f );
    if ( menuButton( "DisplayMenu", trc( "显示", "Display" ), 52.0f ) )
    {
        if ( ImGui::MenuItem( trc( "适配全部数据", "Fit data" ), nullptr, false, !objects_.empty() ) )
        {
            camera_.fitToBounds( combinedBounds_() );
            invalidateViewProjectionCache_();
            lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
            refreshPointCloudRenderBudget_();
        }
        if ( ImGui::MenuItem( "EDL", nullptr, edlEnabled_ ) )
        {
            edlEnabled_ = !edlEnabled_;
            saveSettings_();
        }
        if ( ImGui::BeginMenu( trc( "点云/网格着色", "Cloud / mesh color" ) ) )
        {
            if ( ImGui::MenuItem( trc( "原始颜色/贴图", "Source color/texture" ), nullptr, pointColorMode_ == PointColorMode::SourceRgb ) )
                setPointColorMode( PointColorMode::SourceRgb );
            if ( ImGui::MenuItem( trc( "按高程", "Elevation" ), nullptr, pointColorMode_ == PointColorMode::Elevation ) )
                setPointColorMode( PointColorMode::Elevation );
            if ( ImGui::MenuItem( trc( "Clear颜色", "Clear colors" ), nullptr, pointColorMode_ == PointColorMode::Neutral ) )
                setPointColorMode( PointColorMode::Neutral );
            ImGui::EndMenu();
        }
        if ( ImGui::MenuItem( trc( "切换投影", "Toggle projection" ) ) )
        {
            camera_.toggleProjection();
            invalidateViewProjectionCache_();
            saveSettings_();
        }
        ImGui::EndPopup();
    }
    ImGui::SameLine( 0.0f, 2.0f );
    if ( menuButton( "ViewsMenu", trc( "3D 视图", "3D Views" ), 70.0f ) )
    {
        if ( ImGui::MenuItem( trc( "前视图", "Front view" ) ) )
            setViewPreset_( ViewPreset::Front );
        if ( ImGui::MenuItem( trc( "后视图", "Back view" ) ) )
            setViewPreset_( ViewPreset::Back );
        if ( ImGui::MenuItem( trc( "左视图", "Left view" ) ) )
            setViewPreset_( ViewPreset::Left );
        if ( ImGui::MenuItem( trc( "右视图", "Right view" ) ) )
            setViewPreset_( ViewPreset::Right );
        if ( ImGui::MenuItem( trc( "顶视图", "Top view" ) ) )
            setViewPreset_( ViewPreset::Top );
        if ( ImGui::MenuItem( trc( "底视图", "Bottom view" ) ) )
            setViewPreset_( ViewPreset::Bottom );
        if ( ImGui::MenuItem( trc( "等轴测 1", "Isometric 1" ) ) )
            setViewPreset_( ViewPreset::Isometric );
        if ( ImGui::MenuItem( trc( "等轴测 2", "Isometric 2" ) ) )
            setViewPreset_( ViewPreset::IsometricOpposite );
        ImGui::EndPopup();
    }
    ImGui::SameLine( 0.0f, 2.0f );
    if ( menuButton( "ToolsMenu", trc( "工具", "Tools" ), 46.0f ) )
    {
        const bool hasSingleSelectedPointCloud = std::count_if(
            objects_.begin(), objects_.end(), []( const SceneObject& object )
            {
                return object.selected && object.kind == DataKind::PointCloud && !object.pointPositions.empty();
            } ) == 1 && selectedCount_() == 1;
        if ( ImGui::MenuItem(
                 trc( "从选中点云构建 Mesh", "Build mesh from selected point cloud" ),
                 nullptr,
                 false,
                 hasSingleSelectedPointCloud && !isTerrainMeshRunning_() ) )
        {
            terrainMeshDialogVisible_ = true;
            terrainMeshStatusMessage_.clear();
        }
        ImGui::Separator();
        if ( ImGui::MenuItem( trc( "地图更新窗口设置", "Map update window" ) ) )
        {
            updateWindowSettingsDialogVisible_ = true;
            refreshUpdateWindowSettings_();
        }
        ImGui::Separator();
        if ( ImGui::MenuItem( trc( "设置", "Settings" ) ) )
            settingsDialogVisible_ = true;
        ImGui::EndPopup();
    }
    ImGui::EndChild();

    // Row 3: compact toolbar.
    ImGui::BeginChild( "MainToolbarRow", ImVec2( 0.0f, 34.0f ), false, ImGuiWindowFlags_NoScrollbar );
    drawMainToolbar_();
    ImGui::EndChild();

    ImGui::End();
    ImGui::PopStyleVar( 2 );
}

void MineSceneApp::drawMainToolbar_()
{
    {
        auto* drawList = ImGui::GetWindowDrawList();
        const ImVec2 pMin = ImGui::GetWindowPos();
        const ImVec2 pMax = ImVec2( pMin.x + ImGui::GetWindowWidth(), pMin.y + ImGui::GetWindowHeight() );
        drawList->AddRectFilled( pMin, pMax, ImGui::GetColorU32( uiRibbonBg_ ) );
        drawList->AddLine( ImVec2( pMin.x, pMax.y - 0.5f ), ImVec2( pMax.x, pMax.y - 0.5f ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
    }

    ImGui::SetCursorPos( ImVec2( 8.0f, 5.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 3.0f, 0.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_FramePadding, ImVec2( 2.0f, 2.0f ) );

    auto separator = [&]()
    {
        ImGui::SameLine( 0.0f, 7.0f );
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddLine( ImVec2( p.x, p.y + 1.0f ), ImVec2( p.x, p.y + 22.0f ), ImGui::GetColorU32( uiSeparator_ ), 1.0f );
        ImGui::SetCursorPosX( ImGui::GetCursorPosX() + 4.0f );
        ImGui::SameLine( 0.0f, 6.0f );
    };
    auto action = [&]( const char* icon, const char* tip, bool active, const auto& onClick )
    {
        if ( iconButton_( icon, tip, ImVec2( 22.0f, 22.0f ), active ) )
            onClick();
        ImGui::SameLine();
    };

    action( "open", trc( "打开 OBJ/LAS/LAZ/PLY/PCD", "Open OBJ/LAS/LAZ/PLY/PCD" ), false, [&]()
    {
        openDialog_.openRequested = true;
        openDialog_.pathInput.clear();
    } );
    action( "info", trc( "查询 VDB 地图并加载结果", "Query a VDB map and load the result" ), vdbQueryDialogVisible_, [&]()
    {
        vdbQueryDialogVisible_ = true;
        if ( !vdbMapsScanned_ )
            refreshVdbMaps_();
    } );
    separator();

    action( "fit", trc( "适配全部数据", "Fit data" ), false, [&]()
    {
        camera_.fitToBounds( combinedBounds_() );
        invalidateViewProjectionCache_();
        lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
        refreshPointCloudRenderBudget_();
    } );
    action( "front", trc( "前视图", "Front view" ), false, [&]() { setViewPreset_( ViewPreset::Front ); } );
    action( "back", trc( "后视图", "Back view" ), false, [&]() { setViewPreset_( ViewPreset::Back ); } );
    action( "left", trc( "左视图", "Left view" ), false, [&]() { setViewPreset_( ViewPreset::Left ); } );
    action( "right", trc( "右视图", "Right view" ), false, [&]() { setViewPreset_( ViewPreset::Right ); } );
    action( "top", trc( "顶视图", "Top view" ), false, [&]() { setViewPreset_( ViewPreset::Top ); } );
    action( "bottom", trc( "底视图", "Bottom view" ), false, [&]() { setViewPreset_( ViewPreset::Bottom ); } );
    action( "iso", trc( "等轴测视图 1", "Isometric view 1" ), false, [&]() { setViewPreset_( ViewPreset::Isometric ); } );
    action( "iso2", trc( "等轴测视图 2", "Isometric view 2" ), false, [&]() { setViewPreset_( ViewPreset::IsometricOpposite ); } );
    action( camera_.perspective() ? "projection_p" : "projection_o", trc( "切换投影模式", "Toggle projection" ), false, [&]()
    {
        camera_.toggleProjection();
        invalidateViewProjectionCache_();
        saveSettings_();
    } );
    separator();

    action( "camera", trc( "视图操作模式", "View navigation mode" ), interactionMode_ == InteractionMode::View, [&]()
    {
        interactionMode_ = InteractionMode::View;
        boxSelecting_ = false;
        dragMoved_ = false;
        saveSettings_();
    } );
    action( "select", trc( "点选/框选对象", "Pick / box select" ), interactionMode_ == InteractionMode::Select, [&]()
    {
        interactionMode_ = InteractionMode::Select;
        boxSelecting_ = false;
        dragMoved_ = false;
        saveSettings_();
    } );
    action( "unselect_all", trc( "清空选择", "Clear selection" ), false, [&]() { clearSelection_(); } );
    separator();

    ImGui::PushStyleColor( ImGuiCol_Button, edlEnabled_ ? uiAccentSoft_ : ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
    ImGui::PushStyleColor( ImGuiCol_ButtonHovered, uiSurface3_ );
    ImGui::PushStyleColor( ImGuiCol_ButtonActive, uiAccent_ );
    if ( ImGui::Button( "EDL", ImVec2( 38.0f, 22.0f ) ) )
    {
        edlEnabled_ = !edlEnabled_;
        saveSettings_();
    }
    if ( ImGui::IsItemHovered() )
        ImGui::SetTooltip( "%s", trc( "Eye-Dome Lighting 深度增强", "Eye-Dome Lighting depth enhancement" ) );
    ImGui::PopStyleColor( 3 );
    ImGui::SameLine();

    auto colorModeButton = [&]( const char* label, PointColorMode mode, const char* tooltip, float width )
    {
        const bool active = pointColorMode_ == mode;
        ImGui::PushStyleColor( ImGuiCol_Button, active ? uiAccentSoft_ : ImVec4( 0.0f, 0.0f, 0.0f, 0.0f ) );
        ImGui::PushStyleColor( ImGuiCol_ButtonHovered, uiSurface3_ );
        ImGui::PushStyleColor( ImGuiCol_ButtonActive, uiAccent_ );
        if ( ImGui::Button( label, ImVec2( width, 22.0f ) ) )
        {
            pointColorMode_ = mode;
            edlNeutralPointColor_ = pointColorMode_ == PointColorMode::Neutral;
            statusMessage_ = std::string( trc( "着色模式：", "Color mode: " ) ) + pointColorModeLabel_();
            saveSettings_();
        }
        if ( ImGui::IsItemHovered() )
            ImGui::SetTooltip( "%s", tooltip );
        ImGui::PopStyleColor( 3 );
        ImGui::SameLine();
    };
    colorModeButton( "RGB", PointColorMode::SourceRgb, trc( "显示文件原始颜色/贴图", "Show source colors/textures" ), 34.0f );
    colorModeButton( "Z", PointColorMode::Elevation, trc( "按高程着色", "Color by elevation" ), 26.0f );
    colorModeButton( "CLR", PointColorMode::Neutral, trc( "Clear颜色/统一浅色显示", "Clear colors / neutral display" ), 34.0f );

    action( "settings", trc( "设置", "Open settings" ), false, [&]() { settingsDialogVisible_ = true; } );

    ImGui::PopStyleVar( 2 );
}

} // namespace ms
