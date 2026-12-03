#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace ms
{

fs::path MineSceneApp::settingsFilePath_() const
{
#if defined( _WIN32 )
    if ( const char* appData = std::getenv( "APPDATA" ) )
        return fs::path( appData ) / "MineSceneDesktop" / "settings.ini";
    if ( const char* localAppData = std::getenv( "LOCALAPPDATA" ) )
        return fs::path( localAppData ) / "MineSceneDesktop" / "settings.ini";
#elif defined( __APPLE__ )
    if ( const char* home = std::getenv( "HOME" ) )
        return fs::path( home ) / "Library" / "Application Support" / "MineSceneDesktop" / "settings.ini";
#else
    if ( const char* xdgConfigHome = std::getenv( "XDG_CONFIG_HOME" ) )
        return fs::path( xdgConfigHome ) / "MineSceneDesktop" / "settings.ini";
    if ( const char* home = std::getenv( "HOME" ) )
        return fs::path( home ) / ".config" / "MineSceneDesktop" / "settings.ini";
#endif
    if ( !executableDir_.empty() )
        return executableDir_ / "settings.ini";
    return fs::path( ".minescene_desktop.ini" );
}

void MineSceneApp::loadSettings_()
{
    const fs::path path = settingsFilePath_();
    std::ifstream in( path );
    if ( !in )
        return;

    std::string line;
    bool pointColorModeLoaded = false;
    bool legacyEdlNeutralLoaded = false;
    bool edlStrengthLoaded = false;
    bool edlRadiusLoaded = false;
    bool pointSizeLoaded = false;
    bool roundPointsLoaded = false;
    bool viewportClearLoaded = false;
    bool viewportGradientEnabledLoaded = false;
    bool viewportGradientBottomLoaded = false;
    int edlProfileVersion = 0;
    while ( std::getline( in, line ) )
    {
        const std::size_t eq = line.find( '=' );
        if ( eq == std::string::npos )
            continue;

        const std::string key = line.substr( 0, eq );
        const std::string value = line.substr( eq + 1 );
        int parsed = 0;

        if ( key == "controller.size" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                controllerPixelSize_ = std::max( parsed, 96 );
        }
        else if ( key == "controller.xoffset" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                controllerPixelXoffset_ = parsed;
        }
        else if ( key == "controller.yoffset" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                controllerPixelYoffset_ = parsed;
        }
        else if ( key == "ui.language" )
        {
            language_ = value == "en" ? UiLanguage::English : UiLanguage::SimplifiedChinese;
        }
        else if ( key == "ui.theme" )
        {
            theme_ = value == "light" ? UiTheme::Light : UiTheme::Dark;
        }
        else if ( key == "camera.perspective" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                camera_.setPerspective( parsed != 0 );
        }
        else if ( key == "ui.interaction_mode" )
        {
            interactionMode_ = value == "select" ? InteractionMode::Select : InteractionMode::View;
        }
        else if ( key == "ui.model_render_style" )
        {
            if ( value == "flat" )
                modelRenderStyle_ = ModelRenderStyle::Flat;
            else if ( value == "shaded" )
                modelRenderStyle_ = ModelRenderStyle::Shaded;
            else if ( value == "wireframe" )
                modelRenderStyle_ = ModelRenderStyle::Wireframe;
            else
                modelRenderStyle_ = ModelRenderStyle::ShadedWithEdges;
        }
        else if ( key == "render.edl_enabled" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                edlEnabled_ = parsed != 0;
        }
        else if ( key == "render.edl_profile_version" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                edlProfileVersion = std::max( parsed, 0 );
        }
        else if ( key == "render.edl_strength" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                edlStrength_ = std::clamp( parsedFloat, 0.10f, 8.0f );
                edlStrengthLoaded = true;
            }
        }
        else if ( key == "render.edl_radius" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                edlRadius_ = std::clamp( parsedFloat, 0.25f, 6.0f );
                edlRadiusLoaded = true;
            }
        }
        else if ( key == "render.edl_neutral_point_color" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
            {
                edlNeutralPointColor_ = parsed != 0;
                legacyEdlNeutralLoaded = true;
            }
        }
        else if ( key == "render.viewport_clear_r" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportClearColor_.x = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportClearLoaded = true;
            }
        }
        else if ( key == "render.viewport_clear_g" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportClearColor_.y = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportClearLoaded = true;
            }
        }
        else if ( key == "render.viewport_clear_b" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportClearColor_.z = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportClearLoaded = true;
            }
        }
        else if ( key == "render.viewport_gradient_enabled" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
            {
                viewportGradientEnabled_ = parsed != 0;
                viewportGradientEnabledLoaded = true;
            }
        }
        else if ( key == "render.viewport_gradient_bottom_r" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportGradientBottomColor_.x = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportGradientBottomLoaded = true;
            }
        }
        else if ( key == "render.viewport_gradient_bottom_g" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportGradientBottomColor_.y = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportGradientBottomLoaded = true;
            }
        }
        else if ( key == "render.viewport_gradient_bottom_b" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                viewportGradientBottomColor_.z = std::clamp( parsedFloat, 0.0f, 1.0f );
                viewportGradientBottomLoaded = true;
            }
        }
        else if ( key == "ui.panel_side" )
        {
            panelDockOnRight_ = value == "right";
        }
        else if ( key == "ui.panel_width" )
        {
            std::istringstream parser( value );
            float parsedWidth = 0.0f;
            if ( parser >> parsedWidth )
                panelWidth_ = std::clamp( parsedWidth, kMinPanelWidth_, kMaxPanelWidth_ );
        }
        else if ( key == "window.width" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                windowWidth_ = std::max( parsed, 960 );
        }
        else if ( key == "window.height" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                windowHeight_ = std::max( parsed, 640 );
        }
        else if ( key == "window.pos_x" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                windowPosX_ = parsed;
        }
        else if ( key == "window.pos_y" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                windowPosY_ = parsed;
        }
        else if ( key == "window.maximized" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                windowMaximized_ = parsed != 0;
        }
        else if ( key == "dialog.open_dir" )
        {
            fs::path openDir( value );
            if ( !openDir.empty() && fs::exists( openDir ) && fs::is_directory( openDir ) )
                openDialog_.currentDir = std::move( openDir );
        }
        else if ( key == "dialog.initial_map_dir" )
        {
            fs::path openDir( value );
            if ( !openDir.empty() && fs::exists( openDir ) && fs::is_directory( openDir ) )
                initialMapFileDialog_.currentDir = std::move( openDir );
        }
        else if ( key == "vdb.root_dir" )
        {
            if ( !value.empty() )
                localVdbRoot_ = value;
        }
        else if ( key == "initial_map.pointcloud_path" )
        {
            initialMapPointCloudPath_ = value;
        }
        else if ( key == "pointcloud.max_render_points" )
        {
            std::istringstream parser( value );
            std::size_t parsedSize = 0;
            if ( parser >> parsedSize )
                maxRenderedPoints_ = std::clamp(
                    parsedSize,
                    kMinRenderedPointsLimit_,
                    kMaxRenderedPointsLimit_ );
        }
        else if ( key == "pointcloud.chunk_cache_budget_mb" )
        {
            std::istringstream parser( value );
            std::size_t parsedMb = 0;
            if ( parser >> parsedMb )
            {
                pointChunkGpuCacheBudgetBytes_ = std::clamp<std::size_t>(
                    parsedMb * 1024u * 1024u,
                    kMinPointChunkGpuCacheBudgetBytes_,
                    kMaxPointChunkGpuCacheBudgetBytes_ );
            }
        }
        else if ( key == "pointcloud.point_size" )
        {
            std::istringstream parser( value );
            float parsedFloat = 0.0f;
            if ( parser >> parsedFloat )
            {
                pointCloudPointSize_ = std::clamp( parsedFloat, 1.0f, 12.0f );
                pointSizeLoaded = true;
            }
        }
        else if ( key == "pointcloud.color_mode" )
        {
            if ( value == "elevation" )
                pointColorMode_ = PointColorMode::Elevation;
            else if ( value == "neutral" || value == "clear" )
                pointColorMode_ = PointColorMode::Neutral;
            else
                pointColorMode_ = PointColorMode::SourceRgb;
            pointColorModeLoaded = true;
        }
        else if ( key == "pointcloud.round_points" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
            {
                roundPointSprites_ = parsed != 0;
                roundPointsLoaded = true;
            }
        }
        else if ( key == "pointcloud.adaptive_lod" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                adaptivePointCloudLod_ = parsed != 0;
        }
        else if ( key == "pointcloud.smooth_transitions" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                smoothPointCloudTransitions_ = parsed != 0;
        }
        else if ( key == "textured_mesh.upload_mode" )
        {
            texturedMeshUploadMode_ = value == "progressive"
                ? TexturedMeshUploadMode::Progressive
                : TexturedMeshUploadMode::Immediate;
        }
        else if ( key == "textured_mesh.uploads_per_frame" )
        {
            std::istringstream parser( value );
            std::size_t parsedCount = 0;
            if ( parser >> parsedCount )
                texturedMeshUploadsPerFrame_ = std::clamp<std::size_t>( parsedCount, 1u, 32u );
        }
        else if ( key == "debug.show_active_chunks" )
        {
            std::istringstream parser( value );
            if ( parser >> parsed )
                debugShowActiveChunks_ = parsed != 0;
        }
    }

    // Migrate older, overly wide panel defaults to the newer compact layout.
    if ( panelWidth_ >= 319.5f && panelWidth_ <= 320.5f )
        panelWidth_ = kRightPanelWidth_;

    if ( !pointColorModeLoaded && legacyEdlNeutralLoaded )
        pointColorMode_ = edlNeutralPointColor_ ? PointColorMode::Neutral : PointColorMode::SourceRgb;
    edlNeutralPointColor_ = pointColorMode_ == PointColorMode::Neutral;

    const auto nearlyEqual = []( float lhs, float rhs )
    {
        return std::abs( lhs - rhs ) < 0.01f;
    };
    const bool oldFlatViewportColor =
        nearlyEqual( viewportClearColor_.x, 0.02f ) &&
        nearlyEqual( viewportClearColor_.y, 0.20f ) &&
        nearlyEqual( viewportClearColor_.z, 0.28f );
    if ( !viewportGradientEnabledLoaded )
        viewportGradientEnabled_ = true;
    if ( !viewportGradientBottomLoaded )
    {
        viewportGradientBottomColor_ = glm::vec3(
            kDefaultViewportBottomR_,
            kDefaultViewportBottomG_,
            kDefaultViewportBottomB_ );
    }
    if ( !viewportClearLoaded || ( edlProfileVersion < 2 && oldFlatViewportColor ) )
    {
        viewportClearColor_ = glm::vec3(
            kDefaultViewportTopR_,
            kDefaultViewportTopG_,
            kDefaultViewportTopB_ );
    }
    if ( edlProfileVersion < 2 )
    {
        if ( !edlStrengthLoaded || nearlyEqual( edlStrength_, 1.65f ) )
            edlStrength_ = kDefaultEdlStrength_;
        if ( !edlRadiusLoaded || nearlyEqual( edlRadius_, 1.45f ) )
            edlRadius_ = kDefaultEdlRadius_;
        if ( !roundPointsLoaded || roundPointSprites_ )
            roundPointSprites_ = false;
        if ( !pointSizeLoaded || nearlyEqual( pointCloudPointSize_, 3.0f ) || nearlyEqual( pointCloudPointSize_, 4.0f ) )
            pointCloudPointSize_ = kDefaultPointSize_;
        if ( maxRenderedPoints_ < kMaxRenderedPointsDefault_ )
            maxRenderedPoints_ = kMaxRenderedPointsDefault_;
    }
    if ( edlProfileVersion < 3 )
    {
        if ( !edlStrengthLoaded || nearlyEqual( edlStrength_, 2.45f ) )
            edlStrength_ = kDefaultEdlStrength_;
    }

    viewportClearColor_ = glm::clamp( viewportClearColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
    viewportGradientBottomColor_ = glm::clamp( viewportGradientBottomColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
}

void MineSceneApp::saveSettings_() const
{
    const fs::path path = settingsFilePath_();
    std::error_code ec;
    if ( path.has_parent_path() )
        fs::create_directories( path.parent_path(), ec );

    std::ofstream out( path, std::ios::trunc );
    if ( !out )
        return;

    int savedWidth = windowWidth_;
    int savedHeight = windowHeight_;
    int savedPosX = windowPosX_;
    int savedPosY = windowPosY_;
    bool savedMaximized = windowMaximized_;
    if ( window_ )
    {
        savedMaximized = glfwGetWindowAttrib( window_, GLFW_MAXIMIZED ) == GLFW_TRUE;
        if ( !savedMaximized )
        {
            glfwGetWindowSize( window_, &savedWidth, &savedHeight );
            glfwGetWindowPos( window_, &savedPosX, &savedPosY );
        }
    }

    out << "controller.size=" << controllerPixelSize_ << '\n';
    out << "controller.xoffset=" << controllerPixelXoffset_ << '\n';
    out << "controller.yoffset=" << controllerPixelYoffset_ << '\n';
    out << "ui.language=" << ( language_ == UiLanguage::English ? "en" : "zh" ) << '\n';
    out << "ui.theme=" << ( theme_ == UiTheme::Light ? "light" : "dark" ) << '\n';
    out << "window.width=" << savedWidth << '\n';
    out << "window.height=" << savedHeight << '\n';
    out << "window.pos_x=" << savedPosX << '\n';
    out << "window.pos_y=" << savedPosY << '\n';
    out << "window.maximized=" << ( savedMaximized ? 1 : 0 ) << '\n';
    out << "dialog.open_dir=" << openDialog_.currentDir.string() << '\n';
    out << "dialog.initial_map_dir=" << initialMapFileDialog_.currentDir.string() << '\n';
    out << "vdb.root_dir=" << localVdbRoot_ << '\n';
    out << "initial_map.pointcloud_path=" << initialMapPointCloudPath_ << '\n';
    out << "camera.perspective=" << ( camera_.perspective() ? 1 : 0 ) << '\n';
    out << "ui.interaction_mode=" << ( interactionMode_ == InteractionMode::Select ? "select" : "view" ) << '\n';
    out << "ui.model_render_style="
        << ( modelRenderStyle_ == ModelRenderStyle::Flat ? "flat" :
            ( modelRenderStyle_ == ModelRenderStyle::Shaded ? "shaded" :
            ( modelRenderStyle_ == ModelRenderStyle::Wireframe ? "wireframe" : "shaded_edges" ) ) )
        << '\n';
    out << "render.edl_enabled=" << ( edlEnabled_ ? 1 : 0 ) << '\n';
    out << "render.edl_profile_version=3\n";
    out << "render.edl_strength=" << edlStrength_ << '\n';
    out << "render.edl_radius=" << edlRadius_ << '\n';
    out << "render.edl_neutral_point_color=" << ( pointColorMode_ == PointColorMode::Neutral ? 1 : 0 ) << '\n';
    out << "render.viewport_clear_r=" << viewportClearColor_.x << '\n';
    out << "render.viewport_clear_g=" << viewportClearColor_.y << '\n';
    out << "render.viewport_clear_b=" << viewportClearColor_.z << '\n';
    out << "render.viewport_gradient_enabled=" << ( viewportGradientEnabled_ ? 1 : 0 ) << '\n';
    out << "render.viewport_gradient_bottom_r=" << viewportGradientBottomColor_.x << '\n';
    out << "render.viewport_gradient_bottom_g=" << viewportGradientBottomColor_.y << '\n';
    out << "render.viewport_gradient_bottom_b=" << viewportGradientBottomColor_.z << '\n';
    out << "ui.panel_side=" << ( panelDockOnRight_ ? "right" : "left" ) << '\n';
    out << "ui.panel_width=" << panelWidth_ << '\n';
    out << "pointcloud.max_render_points=" << maxRenderedPoints_ << '\n';
    out << "pointcloud.chunk_cache_budget_mb=" << ( pointChunkGpuCacheBudgetBytes_ / ( 1024u * 1024u ) ) << '\n';
    out << "pointcloud.point_size=" << pointCloudPointSize_ << '\n';
    out << "pointcloud.color_mode="
        << ( pointColorMode_ == PointColorMode::Elevation ? "elevation" :
            ( pointColorMode_ == PointColorMode::Neutral ? "neutral" : "source_rgb" ) )
        << '\n';
    out << "pointcloud.round_points=" << ( roundPointSprites_ ? 1 : 0 ) << '\n';
    out << "pointcloud.adaptive_lod=" << ( adaptivePointCloudLod_ ? 1 : 0 ) << '\n';
    out << "pointcloud.smooth_transitions=" << ( smoothPointCloudTransitions_ ? 1 : 0 ) << '\n';
    out << "textured_mesh.upload_mode=" << ( texturedMeshUploadMode_ == TexturedMeshUploadMode::Progressive ? "progressive" : "immediate" ) << '\n';
    out << "textured_mesh.uploads_per_frame=" << texturedMeshUploadsPerFrame_ << '\n';
    out << "debug.show_active_chunks=" << ( debugShowActiveChunks_ ? 1 : 0 ) << '\n';
}

void MineSceneApp::setControllerPos( int pixelXoffset, int pixelYoffset )
{
    controllerPixelXoffset_ = pixelXoffset;
    controllerPixelYoffset_ = pixelYoffset;
    saveSettings_();
}

void MineSceneApp::setControllerSize( int controllerPixSize )
{
    controllerPixelSize_ = std::max( controllerPixSize, 96 );
    saveSettings_();
}

void MineSceneApp::setMaxRenderedPoints( std::size_t maxRenderedPoints )
{
    maxRenderedPoints_ = std::clamp(
        maxRenderedPoints,
        kMinRenderedPointsLimit_,
        kMaxRenderedPointsLimit_ );
    refreshPointCloudRenderBudget_();
    saveSettings_();
}

void MineSceneApp::setPointChunkGpuCacheBudgetBytes( std::size_t cacheBudgetBytes )
{
    pointChunkGpuCacheBudgetBytes_ = std::clamp<std::size_t>(
        cacheBudgetBytes,
        kMinPointChunkGpuCacheBudgetBytes_,
        kMaxPointChunkGpuCacheBudgetBytes_ );
    trimPointChunkGpuCache_();
    saveSettings_();
}

void MineSceneApp::setTheme( UiTheme theme )
{
    theme_ = theme;
    applyStyle_();
    if ( controllerArrowGpus_[0].vao || controllerArrowGpus_[1].vao )
        refreshControllerArrowMeshes_();
    saveSettings_();
}

void MineSceneApp::applyStyle_()
{
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 2.0f;
    style.ChildRounding = 1.0f;
    style.FrameRounding = 2.0f;
    style.PopupRounding = 2.0f;
    style.ScrollbarRounding = 3.0f;
    style.GrabRounding = 2.0f;
    style.TabRounding = 2.0f;
    style.WindowPadding = ImVec2( 6.0f, 5.0f );
    style.FramePadding = ImVec2( 5.0f, 3.0f );
    style.ItemSpacing = ImVec2( 5.0f, 4.0f );
    style.WindowBorderSize = 1.0f;
    style.ChildBorderSize = 1.0f;
    style.FrameBorderSize = 0.0f;

    if ( theme_ == UiTheme::Light )
    {
        ImGui::StyleColorsLight();
        uiSurface0_ = ImVec4( 0.92f, 0.92f, 0.91f, 1.00f );
        uiSurface1_ = ImVec4( 0.96f, 0.96f, 0.95f, 1.00f );
        uiSurface2_ = ImVec4( 0.86f, 0.87f, 0.88f, 1.00f );
        uiSurface3_ = ImVec4( 0.78f, 0.80f, 0.82f, 1.00f );
        uiAccent_ = ImVec4( 0.00f, 0.45f, 1.00f, 1.00f );
        uiAccentSoft_ = ImVec4( 0.00f, 0.45f, 1.00f, 0.15f );
        uiTextStrong_ = ImVec4( 0.08f, 0.09f, 0.10f, 1.00f );
        uiTextMuted_ = ImVec4( 0.36f, 0.38f, 0.40f, 1.00f );
        style.Colors[ImGuiCol_WindowBg] = uiSurface0_;
        style.Colors[ImGuiCol_ChildBg] = uiSurface1_;
        style.Colors[ImGuiCol_PopupBg] = ImVec4( 0.98f, 0.98f, 0.97f, 0.99f );
        style.Colors[ImGuiCol_FrameBg] = ImVec4( 1.00f, 1.00f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_FrameBgHovered] = ImVec4( 0.91f, 0.94f, 0.98f, 1.0f );
        style.Colors[ImGuiCol_FrameBgActive] = ImVec4( 0.86f, 0.91f, 0.98f, 1.0f );
        style.Colors[ImGuiCol_Button] = ImVec4( 0.90f, 0.91f, 0.92f, 1.0f );
        style.Colors[ImGuiCol_ButtonHovered] = ImVec4( 0.82f, 0.88f, 0.95f, 1.0f );
        style.Colors[ImGuiCol_ButtonActive] = ImVec4( 0.68f, 0.80f, 0.94f, 1.0f );
        style.Colors[ImGuiCol_Header] = ImVec4( 0.86f, 0.91f, 0.98f, 1.0f );
        style.Colors[ImGuiCol_HeaderHovered] = ImVec4( 0.78f, 0.86f, 0.96f, 1.0f );
        style.Colors[ImGuiCol_HeaderActive] = ImVec4( 0.00f, 0.45f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_TabHovered] = ImVec4( 0.84f, 0.88f, 0.93f, 1.0f );
        style.Colors[ImGuiCol_TabActive] = ImVec4( 0.96f, 0.96f, 0.95f, 1.0f );
        style.Colors[ImGuiCol_Separator] = ImVec4( 0.70f, 0.72f, 0.75f, 1.0f );
        style.Colors[ImGuiCol_SeparatorHovered] = ImVec4( 0.60f, 0.63f, 0.69f, 1.0f );
        style.Colors[ImGuiCol_SeparatorActive] = ImVec4( 0.00f, 0.45f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_Border] = ImVec4( 0.72f, 0.74f, 0.77f, 1.0f );
        style.Colors[ImGuiCol_TitleBg] = ImVec4( 1.00f, 1.00f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_TitleBgActive] = ImVec4( 1.00f, 1.00f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_Text] = uiTextStrong_;
        style.Colors[ImGuiCol_TextDisabled] = ImVec4( 0.38f, 0.40f, 0.42f, 0.70f );
        style.Colors[ImGuiCol_CheckMark] = ImVec4( 0.00f, 0.45f, 1.00f, 1.0f );
        style.Colors[ImGuiCol_SliderGrab] = ImVec4( 0.00f, 0.45f, 1.00f, 0.90f );
        style.Colors[ImGuiCol_SliderGrabActive] = ImVec4( 0.00f, 0.50f, 1.00f, 1.0f );
        uiSeparator_ = ImVec4( 0.72f, 0.74f, 0.77f, 0.95f );
        uiCardHeaderBg_ = ImVec4( 0.88f, 0.88f, 0.90f, 1.00f );
        uiCardBg_ = ImVec4( 0.97f, 0.97f, 0.96f, 1.00f );
        uiDanger_ = ImVec4( 0.79f, 0.22f, 0.18f, 1.00f );
        uiDangerActive_ = ImVec4( 0.64f, 0.16f, 0.13f, 1.00f );

        uiRibbonHeaderBg_ = ImVec4( 0.10f, 0.11f, 0.13f, 1.00f );
        uiRibbonHeaderText_ = ImVec4( 0.92f, 0.96f, 1.00f, 1.00f );
        uiRibbonBg_ = ImVec4( 0.93f, 0.93f, 0.92f, 1.00f );
        uiRibbonTextStrong_ = uiTextStrong_;
        uiRibbonTextMuted_ = uiTextMuted_;
        uiRibbonSurface_ = ImVec4( 0.76f, 0.78f, 0.81f, 1.00f );
    }
    else
    {
        ImGui::StyleColorsDark();
        uiSurface0_ = ImVec4( 0.10f, 0.11f, 0.12f, 1.00f );
        uiSurface1_ = ImVec4( 0.12f, 0.13f, 0.15f, 1.00f );
        uiSurface2_ = ImVec4( 0.16f, 0.18f, 0.21f, 1.00f );
        uiSurface3_ = ImVec4( 0.21f, 0.24f, 0.28f, 1.00f );
        uiAccent_ = ImVec4( 0.23f, 0.55f, 0.90f, 1.00f );
        uiAccentSoft_ = ImVec4( 0.17f, 0.39f, 0.49f, 0.95f );
        uiTextStrong_ = ImVec4( 0.92f, 0.96f, 1.00f, 1.00f );
        uiTextMuted_ = ImVec4( 0.62f, 0.66f, 0.71f, 1.00f );
        uiSeparator_ = ImVec4( 0.24f, 0.27f, 0.31f, 0.95f );
        uiCardHeaderBg_ = ImVec4( 0.22f, 0.24f, 0.27f, 0.98f );
        uiCardBg_ = ImVec4( 0.12f, 0.13f, 0.15f, 1.00f );
        uiDanger_ = ImVec4( 0.79f, 0.22f, 0.18f, 1.00f );
        uiDangerActive_ = ImVec4( 0.64f, 0.16f, 0.13f, 1.00f );

        uiRibbonHeaderBg_ = ImVec4( 0.10f, 0.11f, 0.13f, 1.00f );
        uiRibbonHeaderText_ = ImVec4( 0.92f, 0.96f, 1.00f, 1.00f );
        uiRibbonBg_ = ImVec4( 0.10f, 0.11f, 0.13f, 1.00f );
        uiRibbonTextStrong_ = ImVec4( 0.92f, 0.96f, 1.00f, 1.00f );
        uiRibbonTextMuted_ = ImVec4( 0.62f, 0.66f, 0.71f, 1.00f );
        uiRibbonSurface_ = ImVec4( 0.20f, 0.23f, 0.27f, 1.00f );

        style.Colors[ImGuiCol_WindowBg] = ImVec4( 0.10f, 0.11f, 0.12f, 1.0f );
        style.Colors[ImGuiCol_ChildBg] = ImVec4( 0.12f, 0.13f, 0.15f, 1.0f );
        style.Colors[ImGuiCol_PopupBg] = ImVec4( 0.11f, 0.12f, 0.14f, 0.98f );
        style.Colors[ImGuiCol_FrameBg] = ImVec4( 0.16f, 0.18f, 0.21f, 1.0f );
        style.Colors[ImGuiCol_FrameBgHovered] = ImVec4( 0.21f, 0.24f, 0.28f, 1.0f );
        style.Colors[ImGuiCol_FrameBgActive] = ImVec4( 0.24f, 0.28f, 0.33f, 1.0f );
        style.Colors[ImGuiCol_Button] = ImVec4( 0.16f, 0.18f, 0.21f, 1.0f );
        style.Colors[ImGuiCol_ButtonHovered] = ImVec4( 0.21f, 0.24f, 0.28f, 1.0f );
        style.Colors[ImGuiCol_ButtonActive] = ImVec4( 0.17f, 0.39f, 0.49f, 1.0f );
        style.Colors[ImGuiCol_Header] = ImVec4( 0.18f, 0.20f, 0.23f, 1.0f );
        style.Colors[ImGuiCol_HeaderHovered] = ImVec4( 0.21f, 0.24f, 0.28f, 1.0f );
        style.Colors[ImGuiCol_HeaderActive] = ImVec4( 0.17f, 0.39f, 0.49f, 1.0f );
        style.Colors[ImGuiCol_Tab] = ImVec4( 0.14f, 0.15f, 0.17f, 1.0f );
        style.Colors[ImGuiCol_TabHovered] = ImVec4( 0.21f, 0.24f, 0.28f, 1.0f );
        style.Colors[ImGuiCol_TabActive] = ImVec4( 0.17f, 0.39f, 0.49f, 1.0f );
        style.Colors[ImGuiCol_Separator] = ImVec4( 0.22f, 0.24f, 0.27f, 1.0f );
        style.Colors[ImGuiCol_SeparatorHovered] = ImVec4( 0.26f, 0.30f, 0.35f, 1.0f );
        style.Colors[ImGuiCol_SeparatorActive] = ImVec4( 0.17f, 0.39f, 0.49f, 1.0f );
        style.Colors[ImGuiCol_Border] = ImVec4( 0.22f, 0.24f, 0.27f, 1.0f );
        style.Colors[ImGuiCol_TitleBg] = ImVec4( 0.10f, 0.11f, 0.12f, 1.0f );
        style.Colors[ImGuiCol_TitleBgActive] = ImVec4( 0.10f, 0.11f, 0.12f, 1.0f );
        style.Colors[ImGuiCol_Text] = ImVec4( 0.92f, 0.96f, 1.0f, 1.0f );
        style.Colors[ImGuiCol_TextDisabled] = ImVec4( 0.62f, 0.66f, 0.71f, 1.0f );
        style.Colors[ImGuiCol_CheckMark] = ImVec4( 0.23f, 0.55f, 0.90f, 1.0f );
        style.Colors[ImGuiCol_SliderGrab] = ImVec4( 0.23f, 0.55f, 0.90f, 0.90f );
        style.Colors[ImGuiCol_SliderGrabActive] = ImVec4( 0.28f, 0.63f, 0.96f, 1.0f );
    }
}

glm::vec4 MineSceneApp::controllerCubeBaseColor_() const
{
    return theme_ == UiTheme::Light
        ? glm::vec4( 0.93f, 0.94f, 0.96f, 1.0f )
        : glm::vec4( 0.15f, 0.17f, 0.20f, 1.0f );
}

const char* MineSceneApp::trc( const char* zh, const char* en ) const
{
    return language_ == UiLanguage::SimplifiedChinese ? zh : en;
}

const char* MineSceneApp::pointColorModeLabel_() const
{
    switch ( pointColorMode_ )
    {
    case PointColorMode::SourceRgb:
        return trc( "原始颜色/贴图", "Source color/texture" );
    case PointColorMode::Elevation:
        return trc( "按高程", "Elevation" );
    case PointColorMode::Neutral:
        return trc( "Clear颜色", "Clear colors" );
    }
    return trc( "原始颜色/贴图", "Source color/texture" );
}

const char* MineSceneApp::windowTitle_() const
{
    return trc( "矿山场景桌面端", "MineScene Desktop" );
}

bool MineSceneApp::isLoading_() const
{
    if ( !loadProgress_ )
        return false;
    std::scoped_lock lock( loadProgress_->mutex );
    return loadProgress_->active;
}

bool MineSceneApp::loadFonts_( ImGuiIO& io )
{
    std::vector<fs::path> candidates{
        resourcePath_( "fonts/SourceHanSansSC-Medium.otf" ),
        resourcePath_( "fonts/SourceHanSansSC-Regular.otf" ),
        resourcePath_( "fonts/HarmonyOS_Sans_SC_Regular.ttf" ),
        resourcePath_( "fonts/NotoSansCJK-Regular.ttc" ),
        resourcePath_( "fonts/DroidSansFallbackFull.ttf" ),
        resourcePath_( "fonts/NotoSansSC-Regular.otf" ),
        resourcePath_( "fonts/NotoSansSC-Regular.ttf" ),
    };

#if defined( _WIN32 )
    if ( const char* windir = std::getenv( "WINDIR" ) )
    {
        const fs::path fontDir = fs::path( windir ) / "Fonts";
        candidates.push_back( fontDir / "msyh.ttc" );
        candidates.push_back( fontDir / "msyh.ttf" );
        candidates.push_back( fontDir / "msyhbd.ttc" );
        candidates.push_back( fontDir / "simsun.ttc" );
    }
#elif defined( __APPLE__ )
    candidates.push_back( "/System/Library/Fonts/PingFang.ttc" );
    candidates.push_back( "/System/Library/Fonts/Hiragino Sans GB.ttc" );
    candidates.push_back( "/Library/Fonts/Arial Unicode.ttf" );
#else
    candidates.push_back( "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc" );
    candidates.push_back( "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf" );
    candidates.push_back( "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc" );
    candidates.push_back( "/usr/share/fonts/opentype/noto/NotoSansCJK-Light.ttc" );
#endif

    ImFontConfig cfg;
    cfg.OversampleH = 2;
    cfg.OversampleV = 2;
    cfg.PixelSnapH = false;

    const ImWchar* glyphRanges = io.Fonts->GetGlyphRangesChineseFull();
    for ( const auto& candidate : candidates )
    {
        if ( !fs::exists( candidate ) )
            continue;

        if ( io.Fonts->AddFontFromFileTTF( candidate.string().c_str(), 18.0f, &cfg, glyphRanges ) != nullptr )
        {
            fontPath_ = candidate.string();
            return true;
        }
    }

    io.Fonts->AddFontDefault();
    statusMessage_ = trc( "未找到 CJK 字体，中文可能显示为 ?。", "No CJK font found; non-Latin text may appear as ?." );
    return false;
}

} // namespace ms
