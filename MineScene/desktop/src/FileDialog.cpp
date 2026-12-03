#include "ms/FileDialog.h"

#include "ms/DesktopSupport.h"
#include "ms/SceneLoaders.h"

#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <algorithm>
#include <exception>
#include <filesystem>
#include <vector>

namespace fs = std::filesystem;

namespace ms
{

namespace
{

constexpr ImVec4 kUiSurface0{ 0.10f, 0.11f, 0.12f, 1.00f };
constexpr ImVec4 kUiSurface1{ 0.12f, 0.13f, 0.15f, 1.0f };
constexpr ImVec4 kUiSurface2{ 0.16f, 0.18f, 0.21f, 1.0f };
constexpr ImVec4 kUiSurface3{ 0.21f, 0.24f, 0.28f, 1.0f };
constexpr ImVec4 kUiAccent{ 0.23f, 0.55f, 0.90f, 1.0f };
constexpr ImVec4 kUiTextMuted{ 0.62f, 0.66f, 0.71f, 1.0f };

ImVec4 MixColor( const ImVec4& a, const ImVec4& b, float t )
{
    return ImVec4(
        a.x + ( b.x - a.x ) * t,
        a.y + ( b.y - a.y ) * t,
        a.z + ( b.z - a.z ) * t,
        a.w + ( b.w - a.w ) * t );
}

void ResetNavigationHistory( FileDialogState& state )
{
    state.navigationHistory.clear();
    state.navigationHistory.push_back( state.currentDir );
    state.navigationIndex = 0;
}

void NavigateToDirectory( FileDialogState& state, const fs::path& dir )
{
    if ( dir.empty() || !fs::exists( dir ) || !fs::is_directory( dir ) )
        return;
    if ( state.currentDir == dir )
        return;

    if ( state.navigationHistory.empty() )
        ResetNavigationHistory( state );

    if ( state.navigationIndex + 1 < state.navigationHistory.size() )
        state.navigationHistory.erase( state.navigationHistory.begin() + static_cast<std::ptrdiff_t>( state.navigationIndex + 1 ), state.navigationHistory.end() );

    state.currentDir = dir;
    state.navigationHistory.push_back( dir );
    state.navigationIndex = state.navigationHistory.size() - 1;
    state.selectedPath.clear();
    state.pathInput.clear();
}

bool DrawNavButton( const char* id, const char* tooltip, int direction, bool enabled )
{
    const ImVec2 size( 28.0f, 28.0f );
    if ( !enabled )
        ImGui::BeginDisabled();

    const bool clicked = ImGui::Button( id, size );
    const ImVec2 min = ImGui::GetItemRectMin();
    const ImVec2 max = ImGui::GetItemRectMax();
    const ImVec2 center( ( min.x + max.x ) * 0.5f, ( min.y + max.y ) * 0.5f );
    ImDrawList* drawList = ImGui::GetWindowDrawList();
    const ImU32 color = ImGui::GetColorU32( enabled ? ImGui::GetStyleColorVec4( ImGuiCol_Text ) : ImGui::GetStyleColorVec4( ImGuiCol_TextDisabled ) );

    if ( direction == 0 )
    {
        drawList->AddLine( ImVec2( center.x, center.y + 7.0f ), ImVec2( center.x, center.y - 4.0f ), color, 1.8f );
        drawList->AddLine( ImVec2( center.x - 4.0f, center.y - 1.0f ), ImVec2( center.x, center.y - 5.0f ), color, 1.8f );
        drawList->AddLine( ImVec2( center.x + 4.0f, center.y - 1.0f ), ImVec2( center.x, center.y - 5.0f ), color, 1.8f );
    }
    else
    {
        const float sign = direction < 0 ? -1.0f : 1.0f;
        drawList->AddLine( ImVec2( center.x - sign * 6.0f, center.y ), ImVec2( center.x + sign * 5.0f, center.y ), color, 1.8f );
        drawList->AddLine( ImVec2( center.x - sign * 6.0f, center.y ), ImVec2( center.x - sign * 2.0f, center.y - 4.0f ), color, 1.8f );
        drawList->AddLine( ImVec2( center.x - sign * 6.0f, center.y ), ImVec2( center.x - sign * 2.0f, center.y + 4.0f ), color, 1.8f );
    }

    if ( ImGui::IsItemHovered() && tooltip != nullptr && tooltip[0] != '\0' )
        ImGui::SetTooltip( "%s", tooltip );

    if ( !enabled )
        ImGui::EndDisabled();
    return enabled && clicked;
}

}

OpenDataDialogResult DrawOpenDataDialog(
    FileDialogState& state,
    int windowWidth,
    int windowHeight,
    const OpenDataDialogLabels& labels )
{
    OpenDataDialogResult result;

    if ( state.openRequested )
    {
        state.openRequested = false;
        state.visible = true;
        if ( state.currentDir.empty() || !fs::exists( state.currentDir ) || !fs::is_directory( state.currentDir ) )
            state.currentDir = fs::current_path();
        state.selectedPath.clear();
        state.pathInput.clear();
        ResetNavigationHistory( state );
    }

    if ( !state.visible )
        return result;

    ImGui::SetNextWindowSize( ImVec2( 780.0f, 580.0f ), ImGuiCond_Appearing );
    ImGui::SetNextWindowPos( ImVec2( windowWidth * 0.5f, windowHeight * 0.5f ), ImGuiCond_Appearing, ImVec2( 0.5f, 0.5f ) );
    
    ImGui::PushStyleVar( ImGuiStyleVar_WindowPadding, ImVec2( 16.0f, 16.0f ) );
    ImGui::PushStyleVar( ImGuiStyleVar_ItemSpacing, ImVec2( 8.0f, 12.0f ) );
    
    const std::string title = std::string( labels.title ) + "###OpenDataWindow";
    if ( ImGui::Begin( title.c_str(), &state.visible, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar ) )
    {
        const ImGuiStyle& style = ImGui::GetStyle();
        const ImVec4 headerBg = MixColor( style.Colors[ImGuiCol_WindowBg], style.Colors[ImGuiCol_FrameBg], 0.35f );
        const ImVec4 toolbarBg = MixColor( style.Colors[ImGuiCol_WindowBg], style.Colors[ImGuiCol_FrameBg], 0.55f );
        const ImVec4 listBg = MixColor( style.Colors[ImGuiCol_WindowBg], style.Colors[ImGuiCol_FrameBg], 0.78f );
        const ImVec4 borderColor = style.Colors[ImGuiCol_Border];
        const ImVec4 textMuted = MixColor( style.Colors[ImGuiCol_Text], style.Colors[ImGuiCol_TextDisabled], 0.60f );
        const float headerHeight = 72.0f;
        const float toolbarHeight = 56.0f;
        const float footerHeight = 72.0f;
        const float rowHeight = 38.0f;
        const float badgeWidth = 60.0f;
        const float badgeHeight = 24.0f;
        const float actionButtonWidth = 92.0f;
        const float footerButtonWidth = 108.0f;

        ImGui::PushStyleColor( ImGuiCol_ChildBg, headerBg );
        ImGui::PushStyleColor( ImGuiCol_Border, borderColor );
        ImGui::BeginChild( "OpenDialogHeader", ImVec2( 0.0f, headerHeight ), true, ImGuiWindowFlags_NoScrollbar );
        ImGui::PopStyleColor( 2 );
        ImGui::SetCursorPos( ImVec2( 14.0f, 10.0f ) );
        ImGui::TextUnformatted( labels.subtitle );
        ImGui::PushStyleColor( ImGuiCol_Text, textMuted );
        ImGui::SetCursorPosX( 14.0f );
        ImGui::TextWrapped( "%s %s", labels.currentDirLabel, state.currentDir.string().c_str() );
        ImGui::PopStyleColor();
        ImGui::EndChild();

        ImGui::PushStyleColor( ImGuiCol_ChildBg, toolbarBg );
        ImGui::PushStyleColor( ImGuiCol_Border, borderColor );
        ImGui::BeginChild( "OpenDialogToolbar", ImVec2( 0.0f, toolbarHeight ), true, ImGuiWindowFlags_NoScrollbar );
        ImGui::PopStyleColor( 2 );
        ImGui::SetCursorPosY( 11.0f );
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted( labels.pathLabel );
        ImGui::SameLine( 0.0f, 12.0f );
        const bool canGoBack = !state.navigationHistory.empty() && state.navigationIndex > 0;
        const bool canGoForward = !state.navigationHistory.empty() && state.navigationIndex + 1 < state.navigationHistory.size();
        const bool canGoParent = state.currentDir.has_parent_path() && state.currentDir.parent_path() != state.currentDir;
        if ( DrawNavButton( "##NavBack", labels.backLabel, -1, canGoBack ) )
        {
            --state.navigationIndex;
            state.currentDir = state.navigationHistory[state.navigationIndex];
            state.selectedPath.clear();
            state.pathInput.clear();
        }
        ImGui::SameLine( 0.0f, 6.0f );
        if ( DrawNavButton( "##NavForward", labels.forwardLabel, 1, canGoForward ) )
        {
            ++state.navigationIndex;
            state.currentDir = state.navigationHistory[state.navigationIndex];
            state.selectedPath.clear();
            state.pathInput.clear();
        }
        ImGui::SameLine( 0.0f, 6.0f );
        if ( DrawNavButton( "##NavParent", labels.parentLabel, 0, canGoParent ) )
            NavigateToDirectory( state, state.currentDir.parent_path() );
        ImGui::SameLine( 0.0f, 10.0f );
        const float inputWidth = std::max(
            160.0f,
            ImGui::GetContentRegionAvail().x - actionButtonWidth - 8.0f );
        ImGui::SetNextItemWidth( inputWidth );
        ImGui::InputText( "##OpenPath", &state.pathInput );
        ImGui::SameLine( 0.0f, 8.0f );
        if ( ImGui::Button( labels.refreshLabel, ImVec2( actionButtonWidth, 0.0f ) ) )
        {
            // Refresh
        }
        ImGui::EndChild();

        ImGui::PushStyleColor( ImGuiCol_ChildBg, listBg );
        ImGui::PushStyleColor( ImGuiCol_Border, borderColor );
        ImGui::BeginChild( "OpenFileList", ImVec2( 0.0f, -footerHeight ), true );
        ImGui::PopStyleColor( 2 );
        
        std::vector<fs::directory_entry> entries;
        try
        {
            for ( const auto& entry : fs::directory_iterator( state.currentDir ) )
            {
                if ( entry.is_directory() || EndsWith( entry.path(), ".obj" ) || EndsWith( entry.path(), ".las" ) || EndsWith( entry.path(), ".laz" ) || EndsWith( entry.path(), ".ply" ) || EndsWith( entry.path(), ".pcd" ) )
                    entries.push_back( entry );
            }
        }
        catch ( ... ) {}

        std::sort( entries.begin(), entries.end(), []( const auto& a, const auto& b )
        {
            if ( a.is_directory() != b.is_directory() )
                return a.is_directory() > b.is_directory();
            return a.path().filename().string() < b.path().filename().string();
        } );

        const float scrollbarWidth = style.ScrollbarSize;

        for ( const auto& entry : entries )
        {
            const bool isDir = entry.is_directory();
            const std::string filename = entry.path().filename().string();
            const std::string label = filename + ( isDir ? "/" : "" );
            const bool selected = state.selectedPath == entry.path();
            
            ImGui::PushID( filename.c_str() );
            ImGui::PushStyleColor( ImGuiCol_Header, isDir ? ImVec4( kUiAccent.x, kUiAccent.y, kUiAccent.z, 0.20f ) : ImVec4( 1, 1, 1, 0.04f ) );
            ImGui::PushStyleColor( ImGuiCol_HeaderHovered, MixColor( headerBg, kUiAccent, 0.35f ) );
            ImGui::PushStyleColor( ImGuiCol_HeaderActive, kUiAccent );
            if ( ImGui::Selectable( "##row", selected, ImGuiSelectableFlags_SpanAllColumns, ImVec2( 0.0f, rowHeight ) ) )
            {
                state.selectedPath = entry.path();
                state.pathInput = entry.path().string();
            }
            const bool rowHovered = ImGui::IsItemHovered();
            ImGui::PopStyleColor( 3 );

            auto* drawList = ImGui::GetWindowDrawList();
            const ImVec2 rowMin = ImGui::GetItemRectMin();
            const ImVec2 rowMax = ImGui::GetItemRectMax();
            const float rowCenterY = 0.5f * ( rowMin.y + rowMax.y );
            const float iconX = rowMin.x + 14.0f;
            const ImU32 iconColor = ImGui::GetColorU32( isDir ? kUiAccent : textMuted );

            if ( isDir )
            {
                const ImVec2 folderMin( iconX, rowCenterY - 6.0f );
                drawList->AddRectFilled( folderMin, ImVec2( folderMin.x + 16.0f, folderMin.y + 12.0f ), iconColor, 2.0f );
                drawList->AddRectFilled( ImVec2( folderMin.x, folderMin.y - 2.0f ), ImVec2( folderMin.x + 8.0f, folderMin.y + 3.0f ), iconColor, 1.0f );
            }
            else
            {
                const ImVec2 fileMin( iconX + 1.0f, rowCenterY - 8.0f );
                drawList->AddRect( fileMin, ImVec2( fileMin.x + 14.0f, fileMin.y + 18.0f ), iconColor, 1.0f );
                drawList->AddLine( ImVec2( fileMin.x + 10.0f, fileMin.y ), ImVec2( fileMin.x + 14.0f, fileMin.y + 4.0f ), iconColor );
            }

            const bool isLas = EndsWith( entry.path(), ".las" );
            const bool isLaz = EndsWith( entry.path(), ".laz" );
            const bool isPly = EndsWith( entry.path(), ".ply" );
            const bool isPcd = EndsWith( entry.path(), ".pcd" );
            const char* badgeText = isDir ? "DIR" : ( isLas ? "LAS" : ( isLaz ? "LAZ" : ( isPly ? "PLY" : ( isPcd ? "PCD" : "OBJ" ) ) ) );
            const ImVec4 badgeColor = isDir
                ? ImVec4( 0.25f, 0.45f, 0.75f, 0.85f )
                : ( isLas || isLaz
                    ? ImVec4( 0.20f, 0.55f, 0.45f, 0.85f )
                    : ( isPly ? ImVec4( 0.28f, 0.46f, 0.78f, 0.85f ) : ( isPcd ? ImVec4( 0.38f, 0.50f, 0.22f, 0.85f ) : ImVec4( 0.65f, 0.45f, 0.20f, 0.85f ) ) ) );
            const ImVec2 badgeMin( rowMax.x - scrollbarWidth - badgeWidth - 12.0f, rowCenterY - badgeHeight * 0.5f );
            const ImVec2 badgeMax( badgeMin.x + badgeWidth, badgeMin.y + badgeHeight );
            drawList->AddRectFilled( badgeMin, badgeMax, ImGui::GetColorU32( badgeColor ), 12.0f );
            const ImVec2 badgeTextSize = ImGui::CalcTextSize( badgeText );
            drawList->AddText(
                ImVec2( badgeMin.x + ( badgeWidth - badgeTextSize.x ) * 0.5f, badgeMin.y + ( badgeHeight - badgeTextSize.y ) * 0.5f - 1.0f ),
                IM_COL32( 255, 255, 255, 242 ),
                badgeText );

            const ImVec2 textMin( iconX + 30.0f, rowMin.y + 9.0f );
            const ImVec2 textMax( badgeMin.x - 10.0f, rowMax.y - 6.0f );
            drawList->PushClipRect( textMin, textMax, true );
            drawList->AddText(
                textMin,
                ImGui::GetColorU32( selected ? ImVec4( 1.0f, 1.0f, 1.0f, 0.96f ) : style.Colors[ImGuiCol_Text] ),
                label.c_str() );
            drawList->PopClipRect();

            ImGui::PopID();

            if ( rowHovered && ImGui::IsMouseDoubleClicked( ImGuiMouseButton_Left ) )
            {
                if ( isDir )
                {
                    if ( IsTerraPlyDirectory( entry.path() ) )
                    {
                        result.pathsToOpen.push_back( entry.path() );
                        state.visible = false;
                    }
                    else
                        NavigateToDirectory( state, entry.path() );
                }
                else
                {
                    state.currentDir = entry.path().parent_path();
                    result.pathsToOpen.push_back( entry.path() );
                    state.visible = false;
                }
            }
        }
        ImGui::EndChild();

        ImGui::Separator();
        ImGui::BeginChild( "OpenDialogFooter", ImVec2( 0.0f, footerHeight - 20.0f ), false, ImGuiWindowFlags_NoScrollbar );
        ImGui::SetCursorPosY( 10.0f );
        const float buttonsWidth = footerButtonWidth * 2.0f + 14.0f;
        ImGui::SetCursorPosX( std::max( 0.0f, ImGui::GetContentRegionAvail().x - buttonsWidth ) );
        
        if ( ImGui::Button( labels.cancelLabel, ImVec2( footerButtonWidth, 34.0f ) ) )
            state.visible = false;
            
        ImGui::SameLine( 0.0f, 14.0f );
        
        ImGui::PushStyleColor( ImGuiCol_Button, kUiAccent );
        ImGui::PushStyleColor( ImGuiCol_ButtonHovered, ImVec4( kUiAccent.x * 1.1f, kUiAccent.y * 1.1f, kUiAccent.z * 1.1f, 1.0f ) );
        if ( ImGui::Button( labels.openLabel, ImVec2( footerButtonWidth, 34.0f ) ) )
        {
            fs::path typedPath( state.pathInput );
            if ( fs::exists( typedPath ) && fs::is_directory( typedPath ) && IsTerraPlyDirectory( typedPath ) )
            {
                result.pathsToOpen.push_back( typedPath );
                state.visible = false;
            }
            else if ( fs::exists( typedPath ) && fs::is_regular_file( typedPath ) )
            {
                state.currentDir = typedPath.parent_path();
                result.pathsToOpen.push_back( typedPath );
                state.visible = false;
            }
            else if ( !state.selectedPath.empty() && fs::is_directory( state.selectedPath ) && IsTerraPlyDirectory( state.selectedPath ) )
            {
                result.pathsToOpen.push_back( state.selectedPath );
                state.visible = false;
            }
            else if ( !state.selectedPath.empty() && fs::is_regular_file( state.selectedPath ) )
            {
                state.currentDir = state.selectedPath.parent_path();
                result.pathsToOpen.push_back( state.selectedPath );
                state.visible = false;
            }
        }
        ImGui::PopStyleColor( 2 );
        ImGui::EndChild();
    }
    ImGui::End();
    ImGui::PopStyleVar( 2 );

    return result;
}

} // namespace ms
