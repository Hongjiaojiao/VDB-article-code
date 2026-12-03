#pragma once

#include "ms/DesktopTypes.h"
#include "ms/LocalVdbService.h"
#include "ms/OrbitCamera.h"
#include "ms/RenderBackend.h"
#include "ms/TerrainMeshBuilder.h"

#include <GLFW/glfw3.h>

#include <array>
#include <cstdint>
#include <future>
#include <memory>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace ms
{

enum class InteractionMode
{
    View,
    Select
};

enum class UiTheme
{
    Dark,
    Light
};

enum class ModelRenderStyle
{
    Flat,
    Shaded,
    ShadedWithEdges,
    Wireframe
};

enum class PointColorMode
{
    SourceRgb,
    Elevation,
    Neutral
};

enum class ViewPreset
{
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    Isometric,
    IsometricOpposite
};

enum class TexturedMeshUploadMode
{
    Immediate,
    Progressive
};

enum class VdbSpatialQueryMode
{
    Global,
    TileList,
    LocalXY
};

struct VdbTileInfo
{
    std::int64_t x{ 0 };
    std::int64_t y{ 0 };
    std::filesystem::path relativePath;
    bool selected{ false };
    bool fileExists{ false };
};

struct VdbMapInfo
{
    std::string mapId;
    std::string versionId{ "v000001_initial" };
    std::filesystem::path databaseRoot;
    std::filesystem::path mapRoot;
    std::filesystem::path versionDir;
    std::filesystem::path metadataPath;
    std::filesystem::path manifestPath;
    std::filesystem::path buildReportPath;
    std::vector<VdbTileInfo> tiles;
    bool valid{ false };
    bool tiled{ false };
    bool hasBounds{ false };
    bool hasTimeRange{ false };
    double minX{ 0.0 };
    double maxX{ 0.0 };
    double minY{ 0.0 };
    double maxY{ 0.0 };
    double tileSizeX{ 100.0 };
    double tileSizeY{ 100.0 };
    double initialTime{ 0.0 };
    double latestTime{ 0.0 };
    std::string error;
    std::string warning;
};

struct VdbQueryResult
{
    bool ok{ false };
    bool canceled{ false };
    std::filesystem::path outputPath;
    std::filesystem::path reportPath;
    std::uint64_t outputPoints{ 0 };
    double elapsedSeconds{ 0.0 };
    std::string message;
    std::string processLog;
};

class MineSceneApp
{
public:
    void setControllerPos( int pixelXoffset = -18, int pixelYoffset = -18 );
    void setControllerSize( int controllerPixSize = 256 );
    void setMaxRenderedPoints( std::size_t maxRenderedPoints );
    void setPointChunkGpuCacheBudgetBytes( std::size_t cacheBudgetBytes );
    void setTheme( UiTheme theme );
    UiTheme theme() const { return theme_; }
    int run();

    struct LoadingProgressState
    {
        mutable std::mutex mutex;
        bool active{ false };
        bool cancelRequested{ false };
        float progress{ 0.0f };
        std::string title;
        std::string detail;
    };

    struct LoadJobResult
    {
        std::vector<SceneObject> objects;
        std::size_t loadedCount{ 0 };
        std::string errorSummary;
        std::string warningSummary;
        bool canceled{ false };
    };

private:

    struct TerrainMeshJobResult
    {
        TerrainMeshBuildResult build;
        std::string sourceName;
        std::filesystem::path sourcePath;
        glm::dvec3 sourceCenterD{ 0.0 };
        glm::vec3 renderTranslation{ 0.0f };
        std::vector<std::uint32_t> meshBvhTriangles;
        std::vector<MeshBvhNode> meshBvhNodes;
        bool outlierFilterEnabled{ false };
        double elapsedSeconds{ 0.0 };
    };

    friend class OpenGLRenderBackend;
    friend int RunMineSceneDesktop( int argc, char** argv );

    void setExecutablePath_( const std::filesystem::path& executablePath );
    bool allowDevelopmentResourceFallback_() const;
    std::vector<std::filesystem::path> resourceRootCandidates_() const;
    std::filesystem::path resolveResourceRoot_() const;
    std::filesystem::path resourcePath_( const std::filesystem::path& relativePath ) const;
    std::filesystem::path settingsFilePath_() const;
    void loadSettings_();
    void saveSettings_() const;
    bool initWindow_();
    bool initOpenGL_();
    void initImGui_();
    bool initResources_();
    void shutdown_();
    void mainLoop_();
    void beginFrame_();
    void endFrame_();
    void updateLayout_();
    void pollLoadingJob_();
    void pollVdbQueryJob_();
    void pollVdbMapCatalog_();
    void pollInitialMapBuildJob_();
    void pollTerrainMeshJob_();
    void processPendingTexturedMeshUploads_();

    void renderScene_();
    void renderCornerController_();

    void handleViewportInteraction_();
    void updateControllerHover_( const ImVec2& mousePos, bool overController );
    void updateControllerArrowHover_( const ImVec2& mousePos );
    glm::vec3 resolveOrbitPivot_() const;
    std::optional<ImVec2> projectToViewport_( const glm::vec3& worldPoint ) const;
    std::optional<int> pickObjectIndexAt_( const ImVec2& mousePos, glm::vec3* hitPoint, bool allowBoundsFallback ) const;
    void rebaseSceneObject_( SceneObject& object );
    void updateSceneOrigin_( bool preserveCamera );
    void invalidateViewProjectionCache_();
    void refreshViewProjectionCache_() const;
    void pickObjectAt_( const ImVec2& mousePos, bool toggleSelection );
    void performBoxSelection_();
    void rotateViewByControllerArrow_( bool clockwise );
    void updatePointCloudRenderBudget_( SceneObject& object ) const;
    void refreshPointCloudRenderBudget_();
    void handleObjectVisibilityChanged_();
    void setObjectVisible_( std::size_t objectIndex, bool visible );
    void setAllObjectsVisible_( bool visible );
    void setOnlyObjectVisible_( std::size_t objectIndex );
    void warmPointChunkGpuCache_();
    void trimPointChunkGpuCache_();
    void updateDynamicPointCloudLod_();
    std::size_t currentPointRenderBudget_() const;
    bool boundsIntersectsView_( const Bounds& bounds ) const;
    bool boundsIntersectsView_( const Bounds& bounds, const glm::vec3& translation ) const;
    bool objectIntersectsView_( const SceneObject& object ) const;
    float pointCloudViewWeight_( const SceneObject& object ) const;

    void openFiles_( const std::vector<std::filesystem::path>& paths );

    void applyStyle_();
    glm::vec4 controllerCubeBaseColor_() const;
    void refreshControllerArrowMeshes_();
    const char* trc( const char* zh, const char* en ) const;
    const char* pointColorModeLabel_() const;
    const char* windowTitle_() const;
    bool loadFonts_( ImGuiIO& io );
    void drawLanguageSelector_();
    bool iconButton_( const std::string& key, const char* tooltip, const ImVec2& size, bool active = false );
    void setViewPreset_( ViewPreset preset );
    void drawUi_();
    void drawRibbon_();
    void drawMainToolbar_();
    void drawRightPanel_();
    void drawGlFilterToolbar_();
    void drawConsolePanel_();
    void drawViewportOverlay_();
    void drawViewportScaleAndAxes_( ImDrawList* drawList );
    void drawSelectedObjectBounds_( ImDrawList* drawList );
    void drawOrbitPivotGizmo_( ImDrawList* drawList );
    void drawViewportContextMenu_();
    void drawSettingsDialog_();
    void drawRenameLayerDialog_();
    void drawVdbQueryDialog_();
    void drawUpdateWindowSettingsDialog_();
    void drawInitialMapBuildDialog_();
    void drawTerrainMeshDialog_();
    void drawInitialMapFileDialog_();
    void drawFileDialog_();
    void drawLoadingOverlay_();

    Bounds combinedBounds_() const;
    Bounds selectedBounds_() const;
    std::size_t selectedCount_() const;
    void clearSelection_();
    void resetView_();
    void startTerrainMeshBuild_();
    bool isTerrainMeshRunning_() const;
    ViewRect controllerWidgetRect_() const;
    int controllerArrowHit_( const ImVec2& mousePos ) const;
    bool isLoading_() const;
    bool isVdbQueryRunning_() const;
    bool isInitialMapBuildRunning_() const;
    void refreshVdbMaps_();
    void refreshUpdateWindowSettings_();
    void applyUpdateWindowSettings_();
    void pollUpdateWindowSettings_();
    void pollBackendStatus_();
    void selectVdbMap_( int index );
    void resetVdbQueryOutputPath_();
    void startVdbQuery_();
    void cancelVdbQuery_();
    void startInitialMapBuild_();
    void cancelInitialMapBuild_();

private:
    static constexpr const char* kProjectRoot_ = MINESCENE_PROJECT_ROOT;
    static constexpr float kRibbonHeight_ = 88.0f;
    static constexpr float kRightPanelWidth_ = 272.0f;
    static constexpr float kMinPanelWidth_ = 208.0f;
    static constexpr float kMaxPanelWidth_ = 520.0f;
    static constexpr float kConsoleHeight_ = 108.0f;
    static constexpr float kGlFilterToolbarWidth_ = 48.0f;
    static constexpr float kControllerCubeSizeLocal_ = 0.8f;
    static constexpr float kControllerArrowSizeLocal_ = 0.4f;
    static constexpr float kControllerContentScale_ = 1.2f;
    static constexpr float kControllerProjLeft_ = -0.95f;
    static constexpr float kControllerProjRight_ = 1.75f;
    static constexpr float kControllerProjBottom_ = -1.10f;
    static constexpr float kControllerProjTop_ = 1.10f;
    static constexpr float kDefaultPointSize_ = 4.5f;
    static constexpr std::size_t kMinRenderedPointsLimit_ = 250'000;
    static constexpr std::size_t kMaxRenderedPointsLimit_ = 100'000'000;
    static constexpr std::size_t kMaxRenderedPointsDefault_ = 8'000'000;
    static constexpr float kDefaultViewportTopR_ = 0.04f;
    static constexpr float kDefaultViewportTopG_ = 0.38f;
    static constexpr float kDefaultViewportTopB_ = 0.52f;
    static constexpr float kDefaultViewportBottomR_ = 0.00f;
    static constexpr float kDefaultViewportBottomG_ = 0.03f;
    static constexpr float kDefaultViewportBottomB_ = 0.04f;
    static constexpr float kDefaultEdlStrength_ = 1.55f;
    static constexpr float kDefaultEdlRadius_ = 1.20f;
    static constexpr std::size_t kMinRenderedPointsPerCloud_ = 12000;
    static constexpr std::size_t kPointChunkGpuCacheBudgetDefault_ = 256u * 1024u * 1024u;
    static constexpr std::size_t kMinPointChunkGpuCacheBudgetBytes_ = 32u * 1024u * 1024u;
    static constexpr std::size_t kMaxPointChunkGpuCacheBudgetBytes_ = std::size_t{ 4096 } * 1024u * 1024u;
    static constexpr float kInteractivePointBudgetFactor_ = 0.25f;
    static constexpr double kInteractivePointBudgetHoldSeconds_ = 0.18;
    static constexpr float kRecoveryPointBudgetFactor_ = 0.60f;
    static constexpr double kRecoveryPointBudgetHoldSeconds_ = 0.48;
    static constexpr float kSettlePointBudgetFactor_ = 0.85f;
    static constexpr double kSettlePointBudgetHoldSeconds_ = 0.85;

    static constexpr const char* sceneVs_ = R"GLSL(
        #version 460 core
        layout(location = 0) in vec3 aPosition;
        layout(location = 1) in vec3 aNormal;
        layout(location = 2) in vec4 aColor;

        uniform mat4 uViewProj;
        uniform mat4 uView;
        uniform mat4 uModel;
        uniform float uPointSize;

        out vec3 vViewNormal;
        out vec3 vViewPos;
        out vec4 vColor;
        out vec3 vWorldPos;

        void main()
        {
            vColor = aColor;
            vWorldPos = vec3(uModel * vec4(aPosition, 1.0));
            vViewPos = vec3(uView * vec4(vWorldPos, 1.0));
            mat3 normalMatrix = mat3(transpose(inverse(uView * uModel)));
            vViewNormal = normalize(normalMatrix * aNormal);
            gl_Position = uViewProj * vec4(vWorldPos, 1.0);
            gl_PointSize = uPointSize;
        }
    )GLSL";

    static constexpr const char* sceneFs_ = R"GLSL(
        #version 460 core
        in vec3 vViewNormal;
        in vec3 vViewPos;
        in vec4 vColor;
        in vec3 vWorldPos;

        uniform vec3 uCameraPos;
        uniform vec3 uLightPosEye;
        uniform vec3 uBackColor;
        uniform float uAmbientStrength;
        uniform float uSpecularStrength;
        uniform float uSpecExp;
        uniform int uUseLighting;
        uniform int uSelected;
        uniform int uFlatShading;
        uniform int uPointColorMode;
        uniform vec3 uPointNeutralColor;
        uniform float uElevationMin;
        uniform float uElevationInvRange;
        uniform int uRoundPoints;

        out vec4 fragColor;

        vec3 elevationRamp(float t)
        {
            t = clamp(t, 0.0, 1.0);
            vec3 c0 = vec3(0.04, 0.22, 0.92);
            vec3 c1 = vec3(0.00, 0.72, 0.92);
            vec3 c2 = vec3(0.12, 0.70, 0.24);
            vec3 c3 = vec3(0.96, 0.83, 0.12);
            vec3 c4 = vec3(0.88, 0.10, 0.06);
            if (t < 0.25)
                return mix(c0, c1, t * 4.0);
            if (t < 0.50)
                return mix(c1, c2, (t - 0.25) * 4.0);
            if (t < 0.75)
                return mix(c2, c3, (t - 0.50) * 4.0);
            return mix(c3, c4, (t - 0.75) * 4.0);
        }

        vec3 displayColor(vec3 sourceColor)
        {
            if (uPointColorMode == 1)
                return uPointNeutralColor;
            if (uPointColorMode == 2)
                return elevationRamp((vWorldPos.z - uElevationMin) * uElevationInvRange);
            return sourceColor;
        }

        void main()
        {
            if (uUseLighting == 0)
            {
                if (uRoundPoints != 0)
                {
                    vec2 pointCoord = gl_PointCoord * 2.0 - 1.0;
                    float radius2 = dot(pointCoord, pointCoord);
                    if (radius2 > 1.0)
                        discard;
                }

                fragColor = vec4(displayColor(vColor.rgb), vColor.a);
                return;
            }

            vec3 n = normalize(vViewNormal);
            if (uFlatShading == 1)
            {
                vec3 dx = dFdx(vViewPos);
                vec3 dy = dFdy(vViewPos);
                n = normalize(cross(dx, dy));
            }

            if (!gl_FrontFacing)
                n = -n;

            vec3 albedo = displayColor(vColor.rgb);
            if (!gl_FrontFacing)
                albedo = uBackColor;

            vec3 directionToLightEye = normalize(uLightPosEye - vViewPos);
            float dotProd = dot(directionToLightEye, normalize(n));
            if (gl_FrontFacing == false)
                dotProd = -dotProd;
            dotProd = max(dotProd, 0.0);

            vec3 reflectionEye = reflect(-directionToLightEye, normalize(n));
            vec3 surfaceToViewerEye = normalize(-vViewPos);
            float dotProdSpecular = max(dot(reflectionEye, surfaceToViewerEye), 0.0);
            float specularFactor = pow(dotProdSpecular, uSpecExp);

            vec3 lightColor = vec3(1.0);
            vec3 ambient = uAmbientStrength * lightColor;
            vec3 diffuse = dotProd * lightColor;
            vec3 specular = specularFactor * uSpecularStrength * lightColor;
            vec3 base = (ambient + diffuse + specular) * albedo;

            fragColor = vec4(base, vColor.a);
        }
    )GLSL";

    static constexpr const char* controllerVs_ = R"GLSL(
        #version 460 core
        layout(location = 0) in vec3 aPosition;
        layout(location = 1) in vec2 aUv;
        layout(location = 2) in int aTextureSlot;

        uniform mat4 uMvp;

        out vec2 vUv;
        flat out int vTextureSlot;

        void main()
        {
            vUv = aUv;
            vTextureSlot = aTextureSlot;
            gl_Position = uMvp * vec4(aPosition, 1.0);
        }
    )GLSL";

    static constexpr const char* controllerFs_ = R"GLSL(
        #version 460 core
        in vec2 vUv;
        flat in int vTextureSlot;

        uniform sampler2D uTex0;
        uniform sampler2D uTex1;
        uniform sampler2D uTex2;
        uniform vec3 uBaseColor;

        out vec4 fragColor;

        void main()
        {
            vec2 uv = vec2(vUv.x, 1.0 - vUv.y);
            vec4 color = texture(uTex0, uv);
            if (vTextureSlot == 1)
                color = texture(uTex1, uv);
            else if (vTextureSlot == 2)
                color = texture(uTex2, uv);

            fragColor = vec4(mix(uBaseColor, color.rgb, color.a), 1.0);
        }
    )GLSL";

    static constexpr const char* texturedSceneVs_ = R"GLSL(
        #version 460 core
        layout(location = 0) in vec3 aPosition;
        layout(location = 1) in vec3 aNormal;
        layout(location = 2) in vec2 aUv;

        uniform mat4 uViewProj;
        uniform mat4 uView;
        uniform mat4 uModel;

        out vec3 vViewNormal;
        out vec3 vViewPos;
        out vec3 vWorldPos;
        out vec2 vUv;

        void main()
        {
            vec3 worldPos = vec3(uModel * vec4(aPosition, 1.0));
            mat3 normalMatrix = mat3(transpose(inverse(uView * uModel)));
            vViewNormal = normalize(normalMatrix * aNormal);
            vWorldPos = worldPos;
            vViewPos = vec3(uView * vec4(worldPos, 1.0));
            vUv = aUv;
            gl_Position = uViewProj * vec4(worldPos, 1.0);
        }
    )GLSL";

    static constexpr const char* texturedSceneFs_ = R"GLSL(
        #version 460 core
        in vec3 vViewNormal;
        in vec3 vViewPos;
        in vec3 vWorldPos;
        in vec2 vUv;

        uniform sampler2D uBaseColorTex;
        uniform vec3 uLightPosEye;
        uniform vec3 uBackfaceColor;
        uniform vec3 uTintColor;
        uniform vec3 uNeutralColor;
        uniform float uElevationMin;
        uniform float uElevationInvRange;
        uniform int uColorMode;
        uniform int uSelected;

        out vec4 fragColor;

        vec3 elevationRamp(float t)
        {
            t = clamp(t, 0.0, 1.0);
            vec3 c0 = vec3(0.04, 0.22, 0.92);
            vec3 c1 = vec3(0.00, 0.72, 0.92);
            vec3 c2 = vec3(0.12, 0.70, 0.24);
            vec3 c3 = vec3(0.96, 0.83, 0.12);
            vec3 c4 = vec3(0.88, 0.10, 0.06);
            if (t < 0.25)
                return mix(c0, c1, t * 4.0);
            if (t < 0.50)
                return mix(c1, c2, (t - 0.25) * 4.0);
            if (t < 0.75)
                return mix(c2, c3, (t - 0.50) * 4.0);
            return mix(c3, c4, (t - 0.75) * 4.0);
        }

        void main()
        {
            vec3 base = gl_FrontFacing
                ? texture(uBaseColorTex, vec2(vUv.x, 1.0 - vUv.y)).rgb
                : uBackfaceColor;
            if (gl_FrontFacing && uColorMode == 1)
                base = uNeutralColor;
            else if (gl_FrontFacing && uColorMode == 2)
                base = elevationRamp((vWorldPos.z - uElevationMin) * uElevationInvRange);

            vec3 normal = normalize(gl_FrontFacing ? vViewNormal : -vViewNormal);
            vec3 lightDir = normalize(uLightPosEye - vViewPos);
            vec3 viewDir = normalize(-vViewPos);
            float ndotl = max(dot(normal, lightDir), 0.0);
            vec3 halfDir = normalize(lightDir + viewDir);
            float specular = pow(max(dot(normal, halfDir), 0.0), 36.0) * 0.22;
            vec3 lit = base * (0.28 + ndotl * 0.72) + vec3(specular);
            fragColor = vec4(lit, 1.0);
        }
    )GLSL";

    static constexpr const char* edlFullscreenVs_ = R"GLSL(
        #version 460 core
        out vec2 vUv;

        void main()
        {
            vec2 pos = vec2((gl_VertexID == 1) ? 3.0 : -1.0,
                            (gl_VertexID == 2) ? 3.0 : -1.0);
            vUv = pos * 0.5 + 0.5;
            gl_Position = vec4(pos, 0.0, 1.0);
        }
    )GLSL";

    static constexpr const char* viewportGradientFs_ = R"GLSL(
        #version 460 core
        in vec2 vUv;

        uniform vec3 uGradientTop;
        uniform vec3 uGradientBottom;

        out vec4 fragColor;

        void main()
        {
            float t = smoothstep(0.0, 1.0, clamp(vUv.y, 0.0, 1.0));
            vec3 color = mix(uGradientBottom, uGradientTop, t);
            fragColor = vec4(color, 1.0);
        }
    )GLSL";

    static constexpr const char* edlShadeFs_ = R"GLSL(
        #version 460 core
        in vec2 vUv;

        uniform sampler2D uColorTex;
        uniform sampler2D uDepthTex;
        uniform vec2 uInvSceneSize;
        uniform float uRadius;
        uniform float uStrength;
        uniform float uDepthScale;
        uniform float uScale;
        uniform int uPerspective;
        uniform float uNearPlane;
        uniform float uFarPlane;

        out vec4 fragColor;

        float linearEyeDepth(float depth)
        {
            depth = clamp(depth, 0.0, 1.0);
            if (uPerspective != 0)
            {
                float z = depth * 2.0 - 1.0;
                return (2.0 * uNearPlane * uFarPlane) /
                    max(uFarPlane + uNearPlane - z * (uFarPlane - uNearPlane), 1e-5);
            }
            return depth * (uFarPlane - uNearPlane);
        }

        float edlResponse(vec2 uv, float centerDepth)
        {
            const vec2 dirs[8] = vec2[8](
                vec2( 1.0,  0.0),
                vec2(-1.0,  0.0),
                vec2( 0.0,  1.0),
                vec2( 0.0, -1.0),
                vec2( 0.70710678,  0.70710678),
                vec2(-0.70710678,  0.70710678),
                vec2( 0.70710678, -0.70710678),
                vec2(-0.70710678, -0.70710678)
            );

            float centerZ = linearEyeDepth(centerDepth);
            float sum = 0.0;
            for (int i = 0; i < 8; ++i)
            {
                vec2 sampleUv = uv + dirs[i] * uInvSceneSize * uRadius * uScale;
                float neighborDepth = texture(uDepthTex, sampleUv).r;
                float neighborZ = neighborDepth >= 0.999999
                    ? centerZ + uDepthScale * 3.0
                    : linearEyeDepth(neighborDepth);
                float dz = (neighborZ - centerZ) / max(uDepthScale, 1e-4);
                float silhouette = max(0.0, dz);
                float relief = max(0.0, abs(dz) - 0.04) * 0.10;
                sum += min(silhouette + relief, 2.0);
            }
            return sum / 8.0;
        }

        void main()
        {
            vec4 color = texture(uColorTex, vUv);
            float depth = texture(uDepthTex, vUv).r;
            if (depth >= 0.999999)
            {
                fragColor = vec4(color.rgb, 1.0);
                return;
            }

            float response = edlResponse(vUv, depth);
            float shade = exp(-uStrength * response);
            vec3 shaded = color.rgb * mix(0.38, 1.0, clamp(shade, 0.0, 1.0));
            fragColor = vec4(shaded, color.a);
        }
    )GLSL";

    static constexpr const char* edlMixFs_ = R"GLSL(
        #version 460 core
        in vec2 vUv;

        uniform sampler2D uShadeTex1;
        uniform sampler2D uShadeTex2;
        uniform sampler2D uShadeTex4;
        uniform sampler2D uDepthTex;

        out vec4 fragColor;

        void main()
        {
            float depth = texture(uDepthTex, vUv).r;
            vec3 c1 = texture(uShadeTex1, vUv).rgb;
            if (depth >= 0.999999)
            {
                fragColor = vec4(c1, 1.0);
                return;
            }

            vec3 c2 = texture(uShadeTex2, vUv).rgb;
            vec3 c4 = texture(uShadeTex4, vUv).rgb;
            vec3 mixed = (c1 + 0.5 * c2 + 0.25 * c4) / 1.75;
            fragColor = vec4(mixed, 1.0);
        }
    )GLSL";

    static constexpr const char* edlBilateralFs_ = R"GLSL(
        #version 460 core
        in vec2 vUv;

        uniform sampler2D uInputTex;
        uniform sampler2D uDepthTex;
        uniform vec2 uInvSceneSize;
        uniform float uScale;
        uniform float uDepthScale;
        uniform float uSigma;
        uniform float uSigmaDepth;
        uniform int uPerspective;
        uniform float uNearPlane;
        uniform float uFarPlane;

        out vec4 fragColor;

        float linearEyeDepth(float depth)
        {
            depth = clamp(depth, 0.0, 1.0);
            if (uPerspective != 0)
            {
                float z = depth * 2.0 - 1.0;
                return (2.0 * uNearPlane * uFarPlane) /
                    max(uFarPlane + uNearPlane - z * (uFarPlane - uNearPlane), 1e-5);
            }
            return depth * (uFarPlane - uNearPlane);
        }

        void main()
        {
            vec3 centerColor = texture(uInputTex, vUv).rgb;
            float centerDepth = texture(uDepthTex, vUv).r;
            if (centerDepth >= 0.999999)
            {
                fragColor = vec4(centerColor, 1.0);
                return;
            }

            float centerZ = linearEyeDepth(centerDepth);
            vec3 sum = vec3(0.0);
            float weightSum = 0.0;
            float sigma2 = max(uSigma * uSigma, 1e-4);
            float sigmaDepth2 = max(uSigmaDepth * uSigmaDepth, 1e-4);

            for (int y = -2; y <= 2; ++y)
            {
                for (int x = -2; x <= 2; ++x)
                {
                    vec2 offset = vec2(float(x), float(y));
                    vec2 sampleUv = vUv + offset * uInvSceneSize * uScale;
                    float sampleDepth = texture(uDepthTex, sampleUv).r;
                    if (sampleDepth >= 0.999999)
                        continue;

                    float sampleZ = linearEyeDepth(sampleDepth);
                    float spatialWeight = exp(-0.5 * dot(offset, offset) / sigma2);
                    float normalizedDepthDelta = abs(sampleZ - centerZ) / max(uDepthScale, 1e-4);
                    float depthWeight = exp(-0.5 * normalizedDepthDelta * normalizedDepthDelta / sigmaDepth2);
                    float weight = spatialWeight * depthWeight;
                    sum += texture(uInputTex, sampleUv).rgb * weight;
                    weightSum += weight;
                }
            }

            vec3 filtered = weightSum > 1e-5 ? sum / weightSum : centerColor;
            fragColor = vec4(filtered, 1.0);
        }
    )GLSL";

    GLFWwindow* window_{ nullptr };
    int windowWidth_{ 1600 };
    int windowHeight_{ 960 };
    int windowPosX_{ 80 };
    int windowPosY_{ 60 };
    bool windowMaximized_{ true };
    int framebufferWidth_{ 1600 };
    int framebufferHeight_{ 960 };
    ImVec2 framebufferScale_{ 1.0f, 1.0f };

    GLuint sceneProgram_{ 0 };
    GLuint controllerProgram_{ 0 };
    GLuint texturedSceneProgram_{ 0 };
    GLuint viewportGradientProgram_{ 0 };
    GLuint edlShadeProgram_{ 0 };
    GLuint edlMixProgram_{ 0 };
    GLuint edlBilateralProgram_{ 0 };

    ImVec4 uiSurface0_{ 0.10f, 0.11f, 0.12f, 1.0f };
    ImVec4 uiSurface1_{ 0.12f, 0.13f, 0.15f, 1.0f };
    ImVec4 uiSurface2_{ 0.16f, 0.18f, 0.21f, 1.0f };
    ImVec4 uiSurface3_{ 0.21f, 0.24f, 0.28f, 1.0f };
    ImVec4 uiAccent_{ 0.23f, 0.55f, 0.90f, 1.0f };
    ImVec4 uiAccentSoft_{ 0.17f, 0.39f, 0.49f, 0.95f };
    ImVec4 uiTextStrong_{ 0.92f, 0.96f, 1.0f, 1.0f };
    ImVec4 uiTextMuted_{ 0.62f, 0.66f, 0.71f, 1.0f };
    ImVec4 uiSeparator_{ 0.24f, 0.27f, 0.31f, 0.95f };
    ImVec4 uiCardHeaderBg_{ 0.22f, 0.24f, 0.27f, 0.98f };
    ImVec4 uiCardBg_{ 0.12f, 0.13f, 0.15f, 1.0f };
    ImVec4 uiDanger_{ 0.79f, 0.22f, 0.18f, 1.0f };
    ImVec4 uiDangerActive_{ 0.64f, 0.16f, 0.13f, 1.0f };

    ImVec4 uiRibbonBg_{ 0.10f, 0.11f, 0.13f, 1.00f };
    ImVec4 uiRibbonTextStrong_{ 0.92f, 0.96f, 1.00f, 1.00f };
    ImVec4 uiRibbonTextMuted_{ 0.62f, 0.66f, 0.71f, 1.00f };
    ImVec4 uiRibbonSurface_{ 0.18f, 0.20f, 0.24f, 1.00f };
    ImVec4 uiRibbonHeaderBg_{ 0.10f, 0.11f, 0.13f, 1.00f };
    ImVec4 uiRibbonHeaderText_{ 0.92f, 0.96f, 1.00f, 1.00f };

    OrbitCamera camera_;
    std::vector<SceneObject> objects_;
    std::unordered_map<std::string, IconTexture> iconTextures_;
    UiLanguage language_{ UiLanguage::SimplifiedChinese };
    UiTheme theme_{ UiTheme::Light };
    std::string fontPath_;

    ViewRect viewportRect_;
    ViewRect controllerRect_;
    int controllerPixelSize_{ 128 };
    int controllerPixelXoffset_{ -18 };
    int controllerPixelYoffset_{ -18 };
    bool cornerViewCubeEnabled_{ false };
    std::size_t maxRenderedPoints_{ kMaxRenderedPointsDefault_ };
    std::size_t pointChunkGpuCacheBudgetBytes_{ kPointChunkGpuCacheBudgetDefault_ };
    std::size_t texturedMeshResidentSubmeshesLastFrame_{ 0 };
    std::size_t texturedMeshResidentBytesLastFrame_{ 0 };
    std::size_t texturedMeshVisibleObjectsLastFrame_{ 0 };
    std::size_t texturedMeshVisibleSubmeshesLastFrame_{ 0 };
    std::size_t texturedMeshDrawnSubmeshesLastFrame_{ 0 };
    std::size_t texturedMeshDrawnTrianglesLastFrame_{ 0 };
    double frameTimeMs_{ 0.0 };
    double smoothedFrameTimeMs_{ 0.0 };
    double lastFrameStartTime_{ -1.0 };
    double renderCpuTimeMsLastFrame_{ 0.0 };
    double texturedMeshDrawCpuTimeMsLastFrame_{ 0.0 };
    std::filesystem::path executablePath_;
    std::filesystem::path executableDir_;
    std::filesystem::path resourceRoot_;
    bool adaptivePointCloudLod_{ true };
    bool smoothPointCloudTransitions_{ true };
    bool roundPointSprites_{ false };
    PointColorMode pointColorMode_{ PointColorMode::SourceRgb };
    float pointCloudPointSize_{ kDefaultPointSize_ };
    bool viewportGradientEnabled_{ true };
    glm::vec3 viewportClearColor_{ kDefaultViewportTopR_, kDefaultViewportTopG_, kDefaultViewportTopB_ };
    glm::vec3 viewportGradientBottomColor_{ kDefaultViewportBottomR_, kDefaultViewportBottomG_, kDefaultViewportBottomB_ };
    bool edlEnabled_{ true };
    bool edlNeutralPointColor_{ true };
    float edlStrength_{ kDefaultEdlStrength_ };
    float edlRadius_{ kDefaultEdlRadius_ };
    bool debugShowActiveChunks_{ false };
    bool pointCloudInteractiveBudgetActive_{ false };
    bool pointCloudRecoveryBudgetActive_{ false };
    bool pointCloudSettleBudgetActive_{ false };
    double lastNavigationInputTime_{ -1.0 };
    std::size_t appliedPointRenderBudget_{ 0 };
    double lastPointBudgetRefreshTime_{ -1.0 };

    ControllerMeshData controllerMesh_;
    ControllerGpu controllerGpu_;
    GpuMesh controllerCubeEdgeGpu_;
    GpuMesh controllerArrowGpus_[2];
    GpuMesh controllerArrowEdgeGpus_[2];
    GpuMesh controllerAxisGpus_[3];
    int controllerHoveredRegion_{ -1 };
    int controllerHoveredArrow_{ -1 };
    glm::dvec3 sceneOrigin_{ 0.0 };
    bool sceneOriginInitialized_{ false };
    mutable bool viewProjectionCacheValid_{ false };
    mutable glm::mat4 cachedViewMatrix_{ 1.0f };
    mutable glm::mat4 cachedProjectionMatrix_{ 1.0f };
    mutable glm::mat4 cachedViewProjectionMatrix_{ 1.0f };

    FileDialogState openDialog_;
    FileDialogState initialMapFileDialog_;
    std::string statusMessage_{ "Ready" };
    InteractionMode interactionMode_{ InteractionMode::View };
    ModelRenderStyle modelRenderStyle_{ ModelRenderStyle::Flat };
    TexturedMeshUploadMode texturedMeshUploadMode_{ TexturedMeshUploadMode::Immediate };
    bool contextMenuRequested_{ false };
    ImVec2 contextMenuPos_{ 0.0f, 0.0f };
    bool infoPanelExpanded_{ true };
    bool performancePanelExpanded_{ true };
    bool sortLayersAscending_{ true };
    bool settingsDialogVisible_{ false };
    int settingsDialogSection_{ 0 };
    bool renameLayerDialogVisible_{ false };
    int renameLayerIndex_{ -1 };
    int lastLayerSelectionIndex_{ -1 };
    std::array<char, 256> renameLayerBuffer_{};
    float panelWidth_{ kRightPanelWidth_ };
    bool panelDockOnRight_{ false };
    bool panelDragActive_{ false };
    ImVec2 panelDragMouseStart_{ 0.0f, 0.0f };
    bool panelResizeActive_{ false };
    bool ribbonDragActive_{ false };
    ImVec2 ribbonDragMouseStart_{ 0.0f, 0.0f };
    int ribbonDragWindowStartX_{ 0 };
    int ribbonDragWindowStartY_{ 0 };

    bool boxSelecting_{ false };
    bool viewOrbiting_{ false };
    bool dragMoved_{ false };
    bool orbitPivotVisible_{ false };
    double orbitPivotVisibleUntil_{ 0.0 };
    glm::vec3 activeOrbitPivot_{ 0.0f };
    ImVec2 selectionStart_{ 0.0f, 0.0f };
    ImVec2 selectionEnd_{ 0.0f, 0.0f };
    ImVec2 clickStart_{ 0.0f, 0.0f };

    std::future<LoadJobResult> loadFuture_;
    std::shared_ptr<LoadingProgressState> loadProgress_;
    std::future<TerrainMeshJobResult> terrainMeshFuture_;
    bool terrainMeshDialogVisible_{ false };
    TerrainMeshOptions terrainMeshOptions_;
    int terrainMeshFilterStrength_{ 1 };
    std::string terrainMeshStatusMessage_;
    std::future<VdbQueryResult> vdbQueryFuture_;
    std::future<LocalMapCatalogResult> vdbMapCatalogFuture_;
    std::future<LocalUpdateWindowSettingsResult> updateWindowSettingsFuture_;
    std::shared_ptr<LoadingProgressState> vdbQueryProgress_;
    bool vdbQueryDialogVisible_{ false };
    bool updateWindowSettingsDialogVisible_{ false };
    bool vdbMapsScanned_{ false };
    std::vector<VdbMapInfo> vdbMaps_;
    int selectedVdbMapIndex_{ -1 };
    VdbSpatialQueryMode vdbSpatialQueryMode_{ VdbSpatialQueryMode::Global };
    std::string vdbQueryDateTimeInput_;
    double vdbQueryMinX_{ 0.0 };
    double vdbQueryMaxX_{ 0.0 };
    double vdbQueryMinY_{ 0.0 };
    double vdbQueryMaxY_{ 0.0 };
    std::string vdbQueryOutputPath_;
    bool vdbQueryOutputPathAuto_{ true };
    bool vdbQueryClearBeforeLoad_{ false };
    VdbQueryResult lastVdbQueryResult_;
    std::filesystem::path lastVdbQueryLoadedPath_;
    std::string vdbQueryStatusMessage_;
    int updateWindowDurationIndex_{ 0 };
    std::uint64_t updateWindowActiveCount_{ 0 };
    std::string updateWindowSettingsStatus_;
    LocalBackendStatusResult backendStatus_;
    double lastBackendStatusPollTime_{ -1.0 };
    bool backendStatusPanelExpanded_{ true };
    std::future<InitialMapBuildResult> initialMapBuildFuture_;
    std::shared_ptr<LoadingProgressState> initialMapBuildProgress_;
    bool initialMapBuildDialogVisible_{ false };
    std::string localVdbRoot_{ "/home/hx/vdb_database" };
    std::string initialMapPointCloudPath_;
    std::string initialMapId_;
    std::string initialMapVersionId_{ "v000001_initial" };
    int initialMapStorageMode_{ 1 };
    double initialMapVoxelSize_{ 0.05 };
    std::array<double, 3> initialMapOrigin_{ 0.0, 0.0, 0.0 };
    std::array<double, 2> initialMapTileSize_{ 100.0, 100.0 };
    std::string initialMapBuildStatusMessage_;
    InitialMapBuildResult lastInitialMapBuildResult_;
    std::unique_ptr<RenderBackend> renderBackend_;
    std::size_t texturedMeshUploadsPerFrame_{ 3 };
};

int RunMineSceneDesktop( int argc, char** argv );

} // namespace ms
