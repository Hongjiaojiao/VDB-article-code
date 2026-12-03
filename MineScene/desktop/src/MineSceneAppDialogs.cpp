#include "ms/MineSceneApp.h"

#include "ms/DesktopSupport.h"
#include "ms/FileDialog.h"

#include <imgui.h>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtx/quaternion.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

namespace ms
{

void MineSceneApp::drawSettingsDialog_()
{
    if ( !settingsDialogVisible_ )
        return;

    ImGui::SetNextWindowSize( ImVec2( 720.0f, 520.0f ), ImGuiCond_FirstUseEver );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 14.0f, 14.0f ) );
    if ( !ImGui::Begin( trc( "设置", "Settings" ), &settingsDialogVisible_, ImGuiWindowFlags_NoCollapse ) )
    {
        ImGui::PopStyleVar();
        ImGui::End();
        return;
    }

    ImGui::PushStyleColor( ImGuiCol_ChildBg, ImVec4( uiSurface1_.x, uiSurface1_.y, uiSurface1_.z, 0.65f ) );
    ImGui::BeginChild( "SettingsNav", ImVec2( 156.0f, 0.0f ), true );
    ImGui::PopStyleColor();
    const char* sections[] = {
        trc( "界面", "Interface" ),
        trc( "视图", "View" ),
        trc( "性能", "Performance" ),
        trc( "调试", "Debug" )
    };
    const char* sectionHints[] = {
        trc( "语言与布局", "Language and layout" ),
        trc( "控制器与显示", "Controller and display" ),
        trc( "预算与缓存", "Budgets and cache" ),
        trc( "调试与诊断", "Diagnostics and developer debug options" )
    };
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 6.0f, 8.0f ) );
    for ( int i = 0; i < 4; ++i )
    {
        const bool selected = settingsDialogSection_ == i;
        if ( selected )
            ImGui::PushStyleColor( ImGuiCol_Header, uiAccentSoft_ );
        if ( ImGui::Selectable( sections[i], selected, 0, ImVec2( 0.0f, 32.0f ) ) )
            settingsDialogSection_ = i;
        if ( selected )
            ImGui::PopStyleColor();
        ImGui::SetCursorPosY( ImGui::GetCursorPosY() - 4.0f );
        ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
        ImGui::TextWrapped( "%s", sectionHints[i] );
        ImGui::PopStyleColor();
        if ( i + 1 < 4 )
            ImGui::Separator();
    }
    ImGui::PopStyleVar();
    ImGui::EndChild();

    ImGui::SameLine();
    ImGui::PushStyleColor( ImGuiCol_ChildBg, ImVec4( uiSurface1_.x, uiSurface1_.y, uiSurface1_.z, 0.40f ) );
    ImGui::BeginChild( "SettingsContent", ImVec2( 0.0f, 0.0f ), true );
    ImGui::PopStyleColor();

    auto sectionHeader = [&]( const char* title, const char* hint )
    {
        ImGui::TextUnformatted( title );
        ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
        ImGui::TextWrapped( "%s", hint );
        ImGui::PopStyleColor();
        ImGui::Separator();
    };

    if ( settingsDialogSection_ == 0 )
    {
        sectionHeader( trc( "界面", "Interface" ), trc( "语言、停靠方式与常用界面选项", "Language, docking and basic UI options" ) );
        drawLanguageSelector_();
        ImGui::TextUnformatted( trc( "界面风格", "UI Theme" ) );
        if ( ImGui::RadioButton( trc( "深色", "Dark" ), theme_ == UiTheme::Dark ) )
            setTheme( UiTheme::Dark );
        ImGui::SameLine();
        if ( ImGui::RadioButton( trc( "浅色", "Light" ), theme_ == UiTheme::Light ) )
            setTheme( UiTheme::Light );
        ImGui::Spacing();
        if ( ImGui::Checkbox( trc( "面板停靠右侧", "Dock panel on right" ), &panelDockOnRight_ ) )
            saveSettings_();
    }
    else if ( settingsDialogSection_ == 1 )
    {
        sectionHeader( trc( "视图", "View" ), trc( "视图预设、背景与模型显示方式", "View presets, background and render style" ) );
        if ( cornerViewCubeEnabled_ )
        {
            int controllerSize = controllerPixelSize_;
            if ( ImGui::SliderInt( trc( "控制器大小", "Controller size" ), &controllerSize, 128, 420 ) )
                setControllerSize( controllerSize );
            int controllerX = controllerPixelXoffset_;
            if ( ImGui::DragInt( trc( "X偏移", "X offset" ), &controllerX, 1.0f, -400, 400 ) )
                setControllerPos( controllerX, controllerPixelYoffset_ );
            int controllerY = controllerPixelYoffset_;
            if ( ImGui::DragInt( trc( "Y偏移", "Y offset" ), &controllerY, 1.0f, -400, 400 ) )
                setControllerPos( controllerPixelXoffset_, controllerY );
            if ( ImGui::Button( trc( "恢复控制器默认值", "Reset controller defaults" ) ) )
            {
                setControllerSize( 128 );
                setControllerPos( -18, -18 );
            }

            ImGui::Spacing();
        }
        ImGui::TextUnformatted( trc( "模型渲染风格", "Model Render Style" ) );
        ImGui::Separator();
        if ( ImGui::RadioButton( trc( "纯色", "Flat" ), modelRenderStyle_ == ModelRenderStyle::Flat ) )
        {
            modelRenderStyle_ = ModelRenderStyle::Flat;
            saveSettings_();
        }
        if ( ImGui::RadioButton( trc( "实体", "Shaded" ), modelRenderStyle_ == ModelRenderStyle::Shaded ) )
        {
            modelRenderStyle_ = ModelRenderStyle::Shaded;
            saveSettings_();
        }
        if ( ImGui::RadioButton( trc( "实体+边线", "Shaded + edges" ), modelRenderStyle_ == ModelRenderStyle::ShadedWithEdges ) )
        {
            modelRenderStyle_ = ModelRenderStyle::ShadedWithEdges;
            saveSettings_();
        }
        if ( ImGui::RadioButton( trc( "线框", "Wireframe" ), modelRenderStyle_ == ModelRenderStyle::Wireframe ) )
        {
            modelRenderStyle_ = ModelRenderStyle::Wireframe;
            saveSettings_();
        }

        ImGui::Spacing();
        ImGui::TextUnformatted( trc( "Eye-Dome Lighting", "Eye-Dome Lighting" ) );
        ImGui::Separator();
        if ( ImGui::Checkbox( trc( "启用 EDL", "Enable EDL" ), &edlEnabled_ ) )
            saveSettings_();
        if ( ImGui::SliderFloat( trc( "EDL强度", "EDL strength" ), &edlStrength_, 0.10f, 6.00f, "%.2f" ) )
            saveSettings_();
        if ( ImGui::SliderFloat( trc( "EDL半径", "EDL radius" ), &edlRadius_, 0.25f, 4.00f, "%.2f px" ) )
            saveSettings_();
    }
    else if ( settingsDialogSection_ == 2 )
    {
        sectionHeader( trc( "性能", "Performance" ), trc( "点云预算、缓存与交互性能", "Point-cloud budgets, cache and interaction performance" ) );
        int renderBudget = int( maxRenderedPoints_ );
        if ( ImGui::SliderInt(
                 trc( "点云渲染预算", "Point cloud render budget" ),
                 &renderBudget,
                 int( kMinRenderedPointsLimit_ ),
                 int( kMaxRenderedPointsLimit_ ),
                 "%d" ) )
            setMaxRenderedPoints( std::size_t( renderBudget ) );
        int chunkCacheBudgetMb = int( pointChunkGpuCacheBudgetBytes_ / ( 1024u * 1024u ) );
        if ( ImGui::SliderInt(
                 trc( "块缓存预算(MB)", "Chunk cache budget (MB)" ),
                 &chunkCacheBudgetMb,
                 int( kMinPointChunkGpuCacheBudgetBytes_ / ( 1024u * 1024u ) ),
                 int( kMaxPointChunkGpuCacheBudgetBytes_ / ( 1024u * 1024u ) ),
                 "%d MB" ) )
            setPointChunkGpuCacheBudgetBytes( std::size_t( chunkCacheBudgetMb ) * 1024u * 1024u );
        if ( ImGui::SliderFloat( trc( "点大小", "Point size" ), &pointCloudPointSize_, 1.0f, 12.0f, "%.1f px" ) )
            saveSettings_();

        int pointColorMode = pointColorMode_ == PointColorMode::Elevation ? 1 :
            ( pointColorMode_ == PointColorMode::Neutral ? 2 : 0 );
        const char* colorModeItems[] = {
            trc( "原始颜色/贴图", "Source color/texture" ),
            trc( "按高程", "Elevation" ),
            trc( "Clear颜色", "Clear colors" )
        };
        if ( ImGui::Combo( trc( "点云/网格着色", "Cloud / mesh color" ), &pointColorMode, colorModeItems, IM_ARRAYSIZE( colorModeItems ) ) )
        {
            pointColorMode_ = pointColorMode == 1 ? PointColorMode::Elevation :
                ( pointColorMode == 2 ? PointColorMode::Neutral : PointColorMode::SourceRgb );
            edlNeutralPointColor_ = pointColorMode_ == PointColorMode::Neutral;
            statusMessage_ = std::string( trc( "着色模式：", "Color mode: " ) ) + pointColorModeLabel_();
            saveSettings_();
        }

        if ( ImGui::Checkbox( trc( "视口背景渐变", "Viewport background gradient" ), &viewportGradientEnabled_ ) )
            saveSettings_();
        if ( ImGui::ColorEdit3( trc( "视口顶部颜色", "Viewport top color" ), &viewportClearColor_.x,
                                ImGuiColorEditFlags_NoAlpha | ImGuiColorEditFlags_DisplayRGB ) )
        {
            viewportClearColor_ = glm::clamp( viewportClearColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
            saveSettings_();
        }
        if ( ImGui::ColorEdit3( trc( "视口底部颜色", "Viewport bottom color" ), &viewportGradientBottomColor_.x,
                                ImGuiColorEditFlags_NoAlpha | ImGuiColorEditFlags_DisplayRGB ) )
        {
            viewportGradientBottomColor_ = glm::clamp( viewportGradientBottomColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
            saveSettings_();
        }
        if ( ImGui::Button( trc( "重置##ClearColor", "Reset##ClearColor" ) ) )
        {
            viewportGradientEnabled_ = true;
            viewportClearColor_ = glm::vec3( kDefaultViewportTopR_, kDefaultViewportTopG_, kDefaultViewportTopB_ );
            viewportGradientBottomColor_ = glm::vec3( kDefaultViewportBottomR_, kDefaultViewportBottomG_, kDefaultViewportBottomB_ );
            saveSettings_();
        }

        if ( ImGui::Checkbox( trc( "圆形点", "Round points" ), &roundPointSprites_ ) )
            saveSettings_();
        if ( ImGui::Checkbox( trc( "交互时自动降采样", "Adaptive interaction LOD" ), &adaptivePointCloudLod_ ) )
        {
            updateDynamicPointCloudLod_();
            refreshPointCloudRenderBudget_();
            saveSettings_();
        }
        if ( ImGui::Checkbox( trc( "点云过渡平滑", "Smooth point-cloud transitions" ), &smoothPointCloudTransitions_ ) )
        {
            updateDynamicPointCloudLod_();
            refreshPointCloudRenderBudget_();
            saveSettings_();
        }

        ImGui::Spacing();
        ImGui::TextUnformatted( trc( "Terra纹理上传", "Terra Texture Upload" ) );
        bool useProgressiveUploads = texturedMeshUploadMode_ == TexturedMeshUploadMode::Progressive;
        if ( ImGui::Checkbox( trc( "分帧渐进上传", "Progressive uploads across frames" ), &useProgressiveUploads ) )
        {
            texturedMeshUploadMode_ = useProgressiveUploads
                ? TexturedMeshUploadMode::Progressive
                : TexturedMeshUploadMode::Immediate;

            if ( texturedMeshUploadMode_ == TexturedMeshUploadMode::Immediate && renderBackend_ )
            {
                for ( auto& object : objects_ )
                {
                    if ( object.kind == DataKind::TexturedMesh && object.gpuUploadPending )
                        renderBackend_->uploadSceneObject( object );
                }
            }

            saveSettings_();
        }

        if ( texturedMeshUploadMode_ == TexturedMeshUploadMode::Progressive )
        {
            int uploadsPerFrame = int( texturedMeshUploadsPerFrame_ );
            if ( ImGui::SliderInt( trc( "每帧上传子网格数", "Submeshes uploaded per frame" ), &uploadsPerFrame, 1, 32, "%d" ) )
            {
                texturedMeshUploadsPerFrame_ = std::size_t( uploadsPerFrame );
                saveSettings_();
            }
        }
    }
    else
    {
        sectionHeader( trc( "调试", "Debug" ), trc( "诊断显示与开发调试选项", "Diagnostics and developer debug options" ) );
        if ( ImGui::Checkbox( trc( "显示活跃块调试框", "Show active chunk debug boxes" ), &debugShowActiveChunks_ ) )
            saveSettings_();
    }

    ImGui::Dummy( ImVec2( 0.0f, 18.0f ) );
    ImGui::Separator();
    if ( ImGui::Button( trc( "恢复默认设置", "Restore defaults" ), ImVec2( 150.0f, 0.0f ) ) )
    {
        language_ = UiLanguage::SimplifiedChinese;
        setTheme( UiTheme::Dark );
        panelDockOnRight_ = false;
        setControllerSize( 128 );
        setControllerPos( -18, -18 );
        setMaxRenderedPoints( kMaxRenderedPointsDefault_ );
        setPointChunkGpuCacheBudgetBytes( kPointChunkGpuCacheBudgetDefault_ );
        pointCloudPointSize_ = kDefaultPointSize_;
        roundPointSprites_ = false;
        pointColorMode_ = PointColorMode::Neutral;
        viewportGradientEnabled_ = true;
        viewportClearColor_ = glm::vec3( kDefaultViewportTopR_, kDefaultViewportTopG_, kDefaultViewportTopB_ );
        viewportGradientBottomColor_ = glm::vec3( kDefaultViewportBottomR_, kDefaultViewportBottomG_, kDefaultViewportBottomB_ );
        adaptivePointCloudLod_ = true;
        smoothPointCloudTransitions_ = true;
        edlEnabled_ = true;
        edlNeutralPointColor_ = true;
        edlStrength_ = kDefaultEdlStrength_;
        edlRadius_ = kDefaultEdlRadius_;
        texturedMeshUploadMode_ = TexturedMeshUploadMode::Immediate;
        texturedMeshUploadsPerFrame_ = 3;
        debugShowActiveChunks_ = false;
        modelRenderStyle_ = ModelRenderStyle::Flat;
        if ( renderBackend_ )
        {
            for ( auto& object : objects_ )
            {
                if ( object.kind == DataKind::TexturedMesh && object.gpuUploadPending )
                    renderBackend_->uploadSceneObject( object );
            }
        }
        updateDynamicPointCloudLod_();
        refreshPointCloudRenderBudget_();
        saveSettings_();
        statusMessage_ = trc( "已恢复默认设置", "Restored default settings" );
    }
    ImGui::SameLine();
    if ( ImGui::Button( trc( "关闭", "Close" ), ImVec2( 96.0f, 0.0f ) ) )
        settingsDialogVisible_ = false;

    ImGui::EndChild();

    ImGui::End();
    ImGui::PopStyleVar();
}

void MineSceneApp::drawRenameLayerDialog_()
{
    if ( !renameLayerDialogVisible_ )
        return;

    ImGui::OpenPopup( trc( "重命名图层", "Rename Layer" ) );
    if ( !ImGui::BeginPopupModal( trc( "重命名图层", "Rename Layer" ), &renameLayerDialogVisible_, ImGuiWindowFlags_AlwaysAutoResize ) )
        return;

    const bool validIndex = renameLayerIndex_ >= 0 && renameLayerIndex_ < int( objects_.size() );
    if ( !validIndex )
    {
        renameLayerDialogVisible_ = false;
        renameLayerIndex_ = -1;
        ImGui::EndPopup();
        return;
    }

    ImGui::PushStyleColor( ImGuiCol_Text, uiTextMuted_ );
    ImGui::TextUnformatted( trc( "输入新的图层名称", "Enter a new layer name" ) );
    ImGui::PopStyleColor();
    ImGui::SetNextItemWidth( 320.0f );
    ImGui::InputText( "##RenameLayer", renameLayerBuffer_.data(), renameLayerBuffer_.size() );

    const std::string currentName = renameLayerBuffer_.data();
    const bool canApply = !currentName.empty();
    if ( !canApply )
        ImGui::BeginDisabled();
    if ( ImGui::Button( trc( "确定", "Apply" ), ImVec2( 100.0f, 0.0f ) ) )
    {
        objects_[renameLayerIndex_].name = currentName;
        renameLayerDialogVisible_ = false;
        renameLayerIndex_ = -1;
        statusMessage_ = trc( "图层名称已更新", "Layer name updated" );
    }
    if ( !canApply )
        ImGui::EndDisabled();
    ImGui::SameLine();
    if ( ImGui::Button( trc( "取消", "Cancel" ), ImVec2( 100.0f, 0.0f ) ) )
    {
        renameLayerDialogVisible_ = false;
        renameLayerIndex_ = -1;
    }

    ImGui::EndPopup();
}

void MineSceneApp::drawViewportScaleAndAxes_( ImDrawList* drawList )
{
    if ( !drawList || viewportRect_.size.x <= 120.0f || viewportRect_.size.y <= 120.0f )
        return;

    const float viewportLeft = viewportRect_.pos.x;
    const float viewportRight = viewportRect_.pos.x + viewportRect_.size.x;
    const float viewportBottom = viewportRect_.pos.y + viewportRect_.size.y;
    const float axisLength = std::clamp( viewportRect_.size.y * 0.045f, 28.0f, 40.0f );
    const ImVec2 axisOrigin( viewportRight - 74.0f, viewportBottom - 86.0f );
    const float scaleEndX = axisOrigin.x - axisLength - 28.0f;
    const float maxScaleAvailable = scaleEndX - viewportLeft - 28.0f;
    const bool scaleVisible = combinedBounds_().valid && maxScaleAvailable >= 80.0f;
    const float maxScalePixels = std::clamp( maxScaleAvailable, 80.0f, 280.0f );
    const float targetScalePixels = std::min( maxScalePixels, std::max( 130.0f, viewportRect_.size.x * 0.18f ) );
    const float scaleY = axisOrigin.y + 4.0f;

    auto intersectCameraPlane = [&]( const Ray& ray ) -> std::optional<glm::vec3>
    {
        const glm::vec3 planePoint = camera_.target();
        const glm::vec3 planeNormal = camera_.forward();
        const float denom = glm::dot( ray.dir, planeNormal );
        if ( std::abs( denom ) < 1e-6f )
            return std::nullopt;

        const float t = glm::dot( planePoint - ray.origin, planeNormal ) / denom;
        if ( t <= 0.0f )
            return std::nullopt;
        return ray.origin + ray.dir * t;
    };

    float worldUnitsPerPixel = 0.0f;
    const float samplePixels = std::clamp( viewportRect_.size.x * 0.18f, 64.0f, 180.0f );
    const ImVec2 center(
        viewportRect_.pos.x + viewportRect_.size.x * 0.5f,
        viewportRect_.pos.y + viewportRect_.size.y * 0.5f );
    const auto centerWorld = intersectCameraPlane( camera_.screenRay( center, viewportRect_ ) );
    const auto offsetWorld = intersectCameraPlane( camera_.screenRay( ImVec2( center.x + samplePixels, center.y ), viewportRect_ ) );
    if ( centerWorld.has_value() && offsetWorld.has_value() )
        worldUnitsPerPixel = glm::length( *offsetWorld - *centerWorld ) / samplePixels;

    if ( !( worldUnitsPerPixel > 0.0f ) || !std::isfinite( worldUnitsPerPixel ) )
    {
        const float distance = std::max( glm::length( camera_.position() - camera_.target() ), 1.0f );
        worldUnitsPerPixel = 2.0f * distance * std::tan( glm::radians( 22.5f ) ) / std::max( viewportRect_.size.y, 1.0f );
    }

    float scaleWorldLength = 0.0f;
    float scalePixelLength = 0.0f;
    if ( scaleVisible )
    {
        float bestError = std::numeric_limits<float>::max();
        for ( int exponent = -6; exponent <= 9; ++exponent )
        {
            const float base = std::pow( 10.0f, float( exponent ) );
            for ( const float multiplier : { 1.0f, 2.0f, 5.0f } )
            {
                const float candidateWorld = multiplier * base;
                const float candidatePixels = candidateWorld / worldUnitsPerPixel;
                if ( candidatePixels < 72.0f || candidatePixels > maxScalePixels )
                    continue;
                const float error = std::abs( candidatePixels - targetScalePixels );
                if ( error < bestError )
                {
                    bestError = error;
                    scaleWorldLength = candidateWorld;
                    scalePixelLength = candidatePixels;
                }
            }
        }

        if ( !( scaleWorldLength > 0.0f ) )
        {
            scalePixelLength = std::min( targetScalePixels, maxScalePixels );
            scaleWorldLength = scalePixelLength * worldUnitsPerPixel;
        }
    }

    auto formatScale = []( float value )
    {
        std::ostringstream out;
        if ( value >= 100.0f )
            out << std::fixed << std::setprecision( 0 ) << value;
        else if ( value >= 10.0f )
            out << std::fixed << std::setprecision( value == std::floor( value ) ? 0 : 1 ) << value;
        else if ( value >= 1.0f )
            out << std::fixed << std::setprecision( value == std::floor( value ) ? 0 : 2 ) << value;
        else
            out << std::fixed << std::setprecision( 3 ) << value;
        return out.str();
    };

    const ImU32 shadow = IM_COL32( 0, 0, 0, 170 );
    const ImU32 white = IM_COL32( 245, 248, 250, 245 );
    const ImU32 subtle = IM_COL32( 245, 248, 250, 180 );
    if ( scaleVisible )
    {
        const float scaleStartX = scaleEndX - scalePixelLength;
        const ImVec2 scaleStart( scaleStartX, scaleY );
        const ImVec2 scaleEnd( scaleEndX, scaleY );
        drawList->AddLine( ImVec2( scaleStart.x + 1.0f, scaleStart.y + 1.0f ), ImVec2( scaleEnd.x + 1.0f, scaleEnd.y + 1.0f ), shadow, 1.5f );
        drawList->AddLine( scaleStart, scaleEnd, white, 1.5f );
        drawList->AddLine( ImVec2( scaleStart.x, scaleStart.y - 3.0f ), ImVec2( scaleStart.x, scaleStart.y + 3.0f ), white, 1.2f );
        drawList->AddLine( ImVec2( scaleEnd.x, scaleEnd.y - 3.0f ), ImVec2( scaleEnd.x, scaleEnd.y + 3.0f ), white, 1.2f );

        const std::string scaleLabel = formatScale( scaleWorldLength );
        const ImVec2 labelSize = ImGui::CalcTextSize( scaleLabel.c_str() );
        const ImVec2 labelPos( ( scaleStart.x + scaleEnd.x - labelSize.x ) * 0.5f, scaleY + 8.0f );
        drawList->AddText( ImVec2( labelPos.x + 1.0f, labelPos.y + 1.0f ), shadow, scaleLabel.c_str() );
        drawList->AddText( labelPos, white, scaleLabel.c_str() );
    }

    struct AxisOverlay
    {
        const char* label;
        glm::vec3 direction;
        ImU32 color;
        ImVec2 end;
        float viewDepth;
    };

    std::array<AxisOverlay, 3> axes{
        AxisOverlay{ "X", glm::vec3( 1.0f, 0.0f, 0.0f ), IM_COL32( 255, 65, 70, 255 ), {}, 0.0f },
        AxisOverlay{ "Y", glm::vec3( 0.0f, 1.0f, 0.0f ), IM_COL32( 60, 220, 92, 255 ), {}, 0.0f },
        AxisOverlay{ "Z", glm::vec3( 0.0f, 0.0f, 1.0f ), IM_COL32( 50, 135, 255, 255 ), {}, 0.0f }
    };

    const glm::mat3 viewRot( camera_.viewMatrix() );
    for ( auto& axis : axes )
    {
        const glm::vec3 eyeDir = viewRot * axis.direction;
        ImVec2 screenDir( eyeDir.x, -eyeDir.y );
        const float len = std::sqrt( screenDir.x * screenDir.x + screenDir.y * screenDir.y );
        if ( len > 1e-4f )
        {
            screenDir.x /= len;
            screenDir.y /= len;
        }
        axis.end = ImVec2( axisOrigin.x + screenDir.x * axisLength, axisOrigin.y + screenDir.y * axisLength );
        axis.viewDepth = eyeDir.z;
    }

    std::sort( axes.begin(), axes.end(), []( const AxisOverlay& a, const AxisOverlay& b )
    {
        return a.viewDepth > b.viewDepth;
    } );

    drawList->AddCircleFilled( ImVec2( axisOrigin.x + 1.0f, axisOrigin.y + 1.0f ), 3.0f, shadow );
    drawList->AddCircleFilled( axisOrigin, 2.5f, subtle );
    for ( const auto& axis : axes )
    {
        ImVec2 dir( axis.end.x - axisOrigin.x, axis.end.y - axisOrigin.y );
        const float len = std::max( std::sqrt( dir.x * dir.x + dir.y * dir.y ), 1e-4f );
        dir.x /= len;
        dir.y /= len;
        const ImVec2 perp( -dir.y, dir.x );
        const ImVec2 arrowBase( axis.end.x - dir.x * 7.0f, axis.end.y - dir.y * 7.0f );
        const ImVec2 left( arrowBase.x + perp.x * 3.5f, arrowBase.y + perp.y * 3.5f );
        const ImVec2 right( arrowBase.x - perp.x * 3.5f, arrowBase.y - perp.y * 3.5f );

        drawList->AddLine( ImVec2( axisOrigin.x + 1.0f, axisOrigin.y + 1.0f ), ImVec2( axis.end.x + 1.0f, axis.end.y + 1.0f ), shadow, 2.6f );
        drawList->AddTriangleFilled( ImVec2( axis.end.x + 1.0f, axis.end.y + 1.0f ), ImVec2( left.x + 1.0f, left.y + 1.0f ), ImVec2( right.x + 1.0f, right.y + 1.0f ), shadow );
        drawList->AddLine( axisOrigin, axis.end, axis.color, 2.4f );
        drawList->AddTriangleFilled( axis.end, left, right, axis.color );

        const ImVec2 labelSizeAxis = ImGui::CalcTextSize( axis.label );
        const ImVec2 labelPosAxis(
            axis.end.x + dir.x * 8.0f - labelSizeAxis.x * 0.5f,
            axis.end.y + dir.y * 8.0f - labelSizeAxis.y * 0.5f );
        drawList->AddText( ImVec2( labelPosAxis.x + 1.0f, labelPosAxis.y + 1.0f ), shadow, axis.label );
        drawList->AddText( labelPosAxis, axis.color, axis.label );
    }
}

void MineSceneApp::drawSelectedObjectBounds_( ImDrawList* drawList )
{
    if ( !drawList )
        return;

    static constexpr std::array<std::pair<int, int>, 12> kBoxEdges{{
        { 0, 1 }, { 1, 3 }, { 3, 2 }, { 2, 0 },
        { 4, 5 }, { 5, 7 }, { 7, 6 }, { 6, 4 },
        { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 }
    }};

    const ImVec2 clipMin = viewportRect_.pos;
    const ImVec2 clipMax( viewportRect_.pos.x + viewportRect_.size.x, viewportRect_.pos.y + viewportRect_.size.y );
    drawList->PushClipRect( clipMin, clipMax, true );

    const ImU32 shadowColor = IM_COL32( 0, 0, 0, 190 );
    const ImU32 boxColor = IM_COL32( 190, 220, 0, 245 );
    for ( const auto& object : objects_ )
    {
        if ( !object.visible || !object.selected || !object.bounds.valid )
            continue;

        const auto corners = object.bounds.corners();
        std::array<std::optional<ImVec2>, 8> projectedCorners;
        for ( std::size_t i = 0; i < corners.size(); ++i )
            projectedCorners[i] = projectToViewport_( corners[i] );

        for ( const auto& [a, b] : kBoxEdges )
        {
            const auto& pa = projectedCorners[std::size_t( a )];
            const auto& pb = projectedCorners[std::size_t( b )];
            if ( !pa.has_value() || !pb.has_value() )
                continue;

            drawList->AddLine( ImVec2( pa->x + 1.0f, pa->y + 1.0f ), ImVec2( pb->x + 1.0f, pb->y + 1.0f ), shadowColor, 2.0f );
            drawList->AddLine( *pa, *pb, boxColor, 1.35f );
        }
    }

    drawList->PopClipRect();
}

void MineSceneApp::drawOrbitPivotGizmo_( ImDrawList* drawList )
{
    if ( !drawList || !orbitPivotVisible_ )
        return;

    const double now = window_ ? glfwGetTime() : 0.0;
    if ( !viewOrbiting_ && now > orbitPivotVisibleUntil_ )
    {
        orbitPivotVisible_ = false;
        return;
    }

    Bounds referenceBounds = selectedBounds_();
    if ( !referenceBounds.valid )
        referenceBounds = combinedBounds_();
    if ( !referenceBounds.valid )
        return;

    const ImVec2 clipMin = viewportRect_.pos;
    const ImVec2 clipMax( viewportRect_.pos.x + viewportRect_.size.x, viewportRect_.pos.y + viewportRect_.size.y );
    drawList->PushClipRect( clipMin, clipMax, true );

    const float radius = std::clamp( referenceBounds.radius() * 0.62f, 1.0f, 100000.0f );
    const ImU32 shadowColor = IM_COL32( 0, 0, 0, 185 );
    const ImU32 pivotColor = IM_COL32( 220, 210, 54, 255 );

    auto drawWorldCircle = [&]( const glm::vec3& axisA, const glm::vec3& axisB, ImU32 color )
    {
        constexpr int kSegments = 128;
        std::optional<ImVec2> prevPoint;
        for ( int i = 0; i <= kSegments; ++i )
        {
            const float t = ( float( i ) / float( kSegments ) ) * glm::two_pi<float>();
            const glm::vec3 worldPoint = activeOrbitPivot_ + ( std::cos( t ) * axisA + std::sin( t ) * axisB ) * radius;
            const auto projected = projectToViewport_( worldPoint );
            if ( prevPoint.has_value() && projected.has_value() )
            {
                drawList->AddLine(
                    ImVec2( prevPoint->x + 1.0f, prevPoint->y + 1.0f ),
                    ImVec2( projected->x + 1.0f, projected->y + 1.0f ),
                    shadowColor,
                    2.0f );
                drawList->AddLine( *prevPoint, *projected, color, 1.35f );
            }
            prevPoint = projected;
        }
    };

    drawWorldCircle( glm::vec3( 0.0f, 1.0f, 0.0f ), glm::vec3( 0.0f, 0.0f, 1.0f ), IM_COL32( 210, 42, 40, 245 ) );
    drawWorldCircle( glm::vec3( 1.0f, 0.0f, 0.0f ), glm::vec3( 0.0f, 0.0f, 1.0f ), IM_COL32( 0, 160, 42, 245 ) );
    drawWorldCircle( glm::vec3( 1.0f, 0.0f, 0.0f ), glm::vec3( 0.0f, 1.0f, 0.0f ), IM_COL32( 0, 130, 190, 245 ) );

    if ( const auto center = projectToViewport_( activeOrbitPivot_ ) )
    {
        drawList->AddCircleFilled( ImVec2( center->x + 1.0f, center->y + 1.0f ), 5.0f, shadowColor );
        drawList->AddCircleFilled( *center, 4.5f, pivotColor );
    }

    drawList->PopClipRect();
}

void MineSceneApp::drawViewportOverlay_()
{
    ImGui::SetNextWindowPos( viewportRect_.pos );
    ImGui::SetNextWindowSize( viewportRect_.size );
    ImGui::Begin( "ViewportOverlay", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
        ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoBringToFrontOnFocus |
        ImGuiWindowFlags_NoInputs );

    const auto drawList = ImGui::GetForegroundDrawList();
    drawSelectedObjectBounds_( drawList );
    drawOrbitPivotGizmo_( drawList );
    drawViewportScaleAndAxes_( drawList );

    if ( cornerViewCubeEnabled_ )
    {
        const glm::mat4 cubeModel = glm::scale( glm::mat4_cast( glm::conjugate( camera_.orientation() ) ), glm::vec3( kControllerContentScale_ ) );
        const glm::mat4 controllerView = glm::lookAt( glm::vec3( 0.0f, 0.0f, 4.0f ), glm::vec3( 0.0f ), glm::vec3( 0.0f, 1.0f, 0.0f ) );
        const glm::mat4 controllerProjection = glm::ortho(
            kControllerProjLeft_,
            kControllerProjRight_,
            kControllerProjBottom_,
            kControllerProjTop_,
            0.1f,
            10.0f );

        auto projectControllerPoint = [&]( const glm::vec3& localPoint ) -> ImVec2
        {
            const glm::vec4 clip = controllerProjection * controllerView * cubeModel * glm::vec4( localPoint, 1.0f );
            const glm::vec3 ndc = glm::vec3( clip ) / std::max( clip.w, 1e-6f );
            return ImVec2(
                controllerRect_.pos.x + ( ndc.x * 0.5f + 0.5f ) * controllerRect_.size.x,
                controllerRect_.pos.y + ( -ndc.y * 0.5f + 0.5f ) * controllerRect_.size.y );
        };

        auto axisDepth = [&]( const glm::vec3& localPoint ) -> float
        {
            return ( controllerView * cubeModel * glm::vec4( localPoint, 1.0f ) ).z;
        };

        struct AxisMarker
        {
            const char* label;
            glm::vec3 dir;
            ImU32 color;
        };

        std::array<AxisMarker, 3> axes{
            AxisMarker{ "X", glm::vec3( 1.0f, 0.0f, 0.0f ), IM_COL32( 241, 97, 110, 255 ) },
            AxisMarker{ "Y", glm::vec3( 0.0f, 1.0f, 0.0f ), IM_COL32( 86, 203, 116, 255 ) },
            AxisMarker{ "Z", glm::vec3( 0.0f, 0.0f, 1.0f ), IM_COL32( 67, 131, 255, 255 ) }
        };
        const float axisBase = 0.5f * kControllerCubeSizeLocal_;
        const glm::vec3 axisOriginLocal( -axisBase, -axisBase, -axisBase );

        std::sort( axes.begin(), axes.end(), [&]( const AxisMarker& a, const AxisMarker& b )
        {
            return axisDepth( axisOriginLocal + a.dir * 0.72f ) > axisDepth( axisOriginLocal + b.dir * 0.72f );
        } );
        for ( const auto& axis : axes )
        {
            const ImVec2 labelCenter = projectControllerPoint( axisOriginLocal + axis.dir * 1.12f );
            const ImVec2 labelSize = ImGui::CalcTextSize( axis.label );
            drawList->AddText(
                ImVec2( labelCenter.x - labelSize.x * 0.5f, labelCenter.y - labelSize.y * 0.5f ),
                ImGui::GetColorU32( uiTextStrong_ ),
                axis.label );
        }
    }

    if ( boxSelecting_ )
    {
        ImVec2 minP( std::min( selectionStart_.x, selectionEnd_.x ), std::min( selectionStart_.y, selectionEnd_.y ) );
        ImVec2 maxP( std::max( selectionStart_.x, selectionEnd_.x ), std::max( selectionStart_.y, selectionEnd_.y ) );
        drawList->AddRectFilled( minP, maxP, ImGui::GetColorU32( uiAccentSoft_ ) );
        drawList->AddRect( minP, maxP, ImGui::GetColorU32( uiAccent_ ), 0.0f, 0, 2.0f );
    }

    if ( debugShowActiveChunks_ )
    {
        static constexpr std::array<std::pair<int, int>, 12> kBoxEdges{{
            { 0, 1 }, { 1, 3 }, { 3, 2 }, { 2, 0 },
            { 4, 5 }, { 5, 7 }, { 7, 6 }, { 6, 4 },
            { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 }
        }};

        std::size_t debugChunkDrawn = 0;
        for ( const auto& object : objects_ )
        {
            if ( !object.selected || object.kind != DataKind::PointCloud || object.activePointChunks.empty() )
                continue;

            for ( const std::size_t chunkIndex : object.activePointChunks )
            {
                if ( chunkIndex >= object.pointChunks.size() )
                    continue;

                Bounds worldBounds = object.pointChunks[chunkIndex].bounds;
                worldBounds.min += object.renderTranslation;
                worldBounds.max += object.renderTranslation;
                const auto corners = worldBounds.corners();

                std::array<std::optional<ImVec2>, 8> projectedCorners;
                for ( std::size_t i = 0; i < corners.size(); ++i )
                    projectedCorners[i] = projectToViewport_( corners[i] );

                const ImU32 edgeColor = IM_COL32( 255, 196, 72, 210 );
                for ( const auto& [a, b] : kBoxEdges )
                {
                    if ( !projectedCorners[std::size_t( a )].has_value() || !projectedCorners[std::size_t( b )].has_value() )
                        continue;
                    drawList->AddLine( *projectedCorners[std::size_t( a )], *projectedCorners[std::size_t( b )], edgeColor, 1.5f );
                }
                ++debugChunkDrawn;
            }
        }

        if ( debugChunkDrawn > 0 )
        {
            const std::string label = language_ == UiLanguage::SimplifiedChinese
                ? ( "活跃块调试框: " + HumanCount( debugChunkDrawn ) )
                : ( "Active chunk boxes: " + HumanCount( debugChunkDrawn ) );
            drawList->AddText(
                ImVec2( viewportRect_.pos.x + 18.0f, viewportRect_.pos.y + 18.0f ),
                IM_COL32( 255, 210, 120, 255 ),
                label.c_str() );
        }
    }

    drawViewportContextMenu_();
    ImGui::End();
}

void MineSceneApp::drawViewportContextMenu_()
{
    if ( contextMenuRequested_ )
    {
        ImGui::SetNextWindowPos( contextMenuPos_, ImGuiCond_Always );
        ImGui::OpenPopup( "ViewportContextMenu" );
        contextMenuRequested_ = false;
    }

    ImGui::PushStyleVar( ImGuiStyleVar_PopupRounding, 8.0f );
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 8.0f, 8.0f ) );
    const ImVec4 popupBg = uiSurface1_;
    ImGui::PushStyleColor( ImGuiCol_PopupBg, ImVec4( popupBg.x, popupBg.y, popupBg.z, 0.98f ) );
    ImGui::PushStyleColor( ImGuiCol_HeaderHovered, uiSurface3_ );
    ImGui::PushStyleColor( ImGuiCol_HeaderActive, uiAccentSoft_ );
    if ( ImGui::BeginPopup( "ViewportContextMenu" ) )
    {
        auto iconMenuItem = [&]( const char* iconKey, const char* label, bool selected = false )
        {
            ImGui::PushID( label );
            const auto it = iconTextures_.find( iconKey );
            const ImVec2 startPos = ImGui::GetCursorScreenPos();
            if ( it != iconTextures_.end() )
            {
                ImGui::SetCursorScreenPos( ImVec2( startPos.x + 6.0f, startPos.y + 3.0f ) );
                ImGui::SetCursorScreenPos( ImVec2( startPos.x + 4.0f, startPos.y + 4.0f ) );
                ImGui::Image( ImTextureID( uintptr_t( it->second.texture ) ), ImVec2( 14.0f, 14.0f ), ImVec2( 0.0f, 0.0f ), ImVec2( 1.0f, 1.0f ), uiTextStrong_ );
                ImGui::SetCursorScreenPos( startPos );
            }
            const std::string spacedLabel = std::string( "    " ) + label;
            const bool pressed = ImGui::MenuItem( spacedLabel.c_str(), nullptr, selected );
            ImGui::PopID();
            return pressed;
        };

        if ( iconMenuItem( camera_.perspective() ? "projection_p" : "projection_o", trc( "切换投影模式", "Toggle projection" ) ) )
        {
            camera_.toggleProjection();
            invalidateViewProjectionCache_();
            saveSettings_();
        }
        ImGui::Separator();
        if ( iconMenuItem( "fit", trc( "适配全部数据", "Fit data" ) ) )
        {
            camera_.fitToBounds( combinedBounds_() );
            invalidateViewProjectionCache_();
            lastNavigationInputTime_ = window_ ? glfwGetTime() : -1.0;
            refreshPointCloudRenderBudget_();
        }
        if ( iconMenuItem( "camera", trc( "复位视图", "Reset view" ) ) )
            resetView_();
        if ( iconMenuItem( "front", trc( "前视图", "Front view" ) ) )
            setViewPreset_( ViewPreset::Front );
        if ( iconMenuItem( "back", trc( "后视图", "Back view" ) ) )
            setViewPreset_( ViewPreset::Back );
        if ( iconMenuItem( "left", trc( "左视图", "Left view" ) ) )
            setViewPreset_( ViewPreset::Left );
        if ( iconMenuItem( "right", trc( "右视图", "Right view" ) ) )
            setViewPreset_( ViewPreset::Right );
        if ( iconMenuItem( "top", trc( "顶视图", "Top view" ) ) )
            setViewPreset_( ViewPreset::Top );
        if ( iconMenuItem( "bottom", trc( "底视图", "Bottom view" ) ) )
            setViewPreset_( ViewPreset::Bottom );
        if ( iconMenuItem( "iso", trc( "等轴测视图 1", "Isometric view 1" ) ) )
            setViewPreset_( ViewPreset::Isometric );
        if ( iconMenuItem( "iso2", trc( "等轴测视图 2", "Isometric view 2" ) ) )
            setViewPreset_( ViewPreset::IsometricOpposite );
        ImGui::Separator();
        if ( ImGui::BeginMenu( trc( "模型渲染风格", "Model render style" ) ) )
        {
            if ( ImGui::MenuItem( trc( "纯色", "Flat" ), nullptr, modelRenderStyle_ == ModelRenderStyle::Flat ) )
            {
                modelRenderStyle_ = ModelRenderStyle::Flat;
                saveSettings_();
            }
            if ( ImGui::MenuItem( trc( "实体", "Shaded" ), nullptr, modelRenderStyle_ == ModelRenderStyle::Shaded ) )
            {
                modelRenderStyle_ = ModelRenderStyle::Shaded;
                saveSettings_();
            }
            if ( ImGui::MenuItem( trc( "实体+边线", "Shaded + edges" ), nullptr, modelRenderStyle_ == ModelRenderStyle::ShadedWithEdges ) )
            {
                modelRenderStyle_ = ModelRenderStyle::ShadedWithEdges;
                saveSettings_();
            }
            if ( ImGui::MenuItem( trc( "线框", "Wireframe" ), nullptr, modelRenderStyle_ == ModelRenderStyle::Wireframe ) )
            {
                modelRenderStyle_ = ModelRenderStyle::Wireframe;
                saveSettings_();
            }
            ImGui::EndMenu();
        }
        if ( ImGui::BeginMenu( trc( "点云/网格着色", "Cloud / mesh color" ) ) )
        {
            auto setColorMode = [&]( PointColorMode mode )
            {
                pointColorMode_ = mode;
                edlNeutralPointColor_ = pointColorMode_ == PointColorMode::Neutral;
                statusMessage_ = std::string( trc( "着色模式：", "Color mode: " ) ) + pointColorModeLabel_();
                saveSettings_();
            };
            if ( ImGui::MenuItem( trc( "原始颜色/贴图", "Source color/texture" ), nullptr, pointColorMode_ == PointColorMode::SourceRgb ) )
                setColorMode( PointColorMode::SourceRgb );
            if ( ImGui::MenuItem( trc( "按高程", "Elevation" ), nullptr, pointColorMode_ == PointColorMode::Elevation ) )
                setColorMode( PointColorMode::Elevation );
            if ( ImGui::MenuItem( trc( "Clear颜色", "Clear colors" ), nullptr, pointColorMode_ == PointColorMode::Neutral ) )
                setColorMode( PointColorMode::Neutral );
            ImGui::EndMenu();
        }
        ImGui::EndPopup();
    }
    ImGui::PopStyleColor( 3 );
    ImGui::PopStyleVar( 2 );
}

void MineSceneApp::drawLoadingOverlay_()
{
    auto progressState = loadProgress_;
    if ( progressState )
    {
        std::scoped_lock lock( progressState->mutex );
        if ( !progressState->active && vdbQueryProgress_ )
            progressState = vdbQueryProgress_;
    }
    else
    {
        progressState = vdbQueryProgress_;
    }

    if ( !progressState )
        return;

    bool active = false;
    bool cancelRequested = false;
    float progress = 0.0f;
    std::string title;
    std::string detail;
    {
        std::scoped_lock lock( progressState->mutex );
        active = progressState->active;
        cancelRequested = progressState->cancelRequested;
        progress = progressState->progress;
        title = progressState->title;
        detail = progressState->detail;
    }

    if ( !active )
        return;

    ImGui::SetNextWindowPos( ImVec2( windowWidth_ * 0.5f, windowHeight_ * 0.5f ), ImGuiCond_Always, ImVec2( 0.5f, 0.5f ) );
    ImGui::SetNextWindowSize( ImVec2( 460.0f, 0.0f ) );
    ImGui::Begin( "LoadingOverlay", nullptr,
        ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoTitleBar );
    ImGui::TextUnformatted( title.empty() ? trc( "打开数据", "Open data" ) : title.c_str() );
    ImGui::Separator();
    ImGui::TextWrapped( "%s", detail.empty() ? trc( "正在处理数据...", "Processing data..." ) : detail.c_str() );
    ImGui::Spacing();
    ImGui::ProgressBar( progress, ImVec2( -1.0f, 0.0f ) );
    ImGui::TextDisabled( "%s %.1f%%", trc( "进度", "Progress" ), progress * 100.0f );
    ImGui::Spacing();
    if ( ImGui::Button( cancelRequested ? trc( "正在取消...", "Canceling..." ) : trc( "取消", "Cancel" ) ) && !cancelRequested )
    {
        std::scoped_lock lock( progressState->mutex );
        progressState->cancelRequested = true;
    }
    ImGui::End();
}

void MineSceneApp::drawFileDialog_()
{
    const OpenDataDialogLabels labels{
        .title = trc( "打开数据", "Open Data" ),
        .subtitle = trc( "打开 PLY/LAS/LAZ/PCD 点云、OBJ 网格或 Terra 目录", "Open PLY/LAS/LAZ/PCD point cloud, OBJ mesh, or Terra directory" ),
        .currentDirLabel = trc( "当前目录:", "Current directory:" ),
        .pathLabel = trc( "路径", "Path" ),
        .backLabel = trc( "后退", "Back" ),
        .forwardLabel = trc( "前进", "Forward" ),
        .parentLabel = trc( "上一级", "Parent" ),
        .refreshLabel = trc( "刷新", "Refresh" ),
        .openLabel = trc( "打开", "Open" ),
        .cancelLabel = trc( "取消", "Cancel" ),
    };

    const OpenDataDialogResult result = DrawOpenDataDialog( openDialog_, windowWidth_, windowHeight_, labels );
    if ( !result.statusMessage.empty() )
        statusMessage_ = result.statusMessage;
    if ( !result.pathsToOpen.empty() )
        saveSettings_();
    if ( !result.pathsToOpen.empty() )
        openFiles_( result.pathsToOpen );
}

} // namespace ms
