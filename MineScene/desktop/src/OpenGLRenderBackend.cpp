#include "ms/RenderBackend.h"

#include "ms/DesktopSupport.h"
#include "ms/MineSceneApp.h"
#include "ms/ViewportController.h"

#include <glad/gl.h>

#include <GLFW/glfw3.h>

#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <iostream>
#include <memory>
#include <chrono>

namespace fs = std::filesystem;

namespace ms
{

class OpenGLRenderBackend final : public RenderBackend
{
public:
    bool initWindow( MineSceneApp& app ) override
    {
        if ( !glfwInit() )
        {
            std::cerr << "GLFW 初始化失败\n";
            return false;
        }

        glfwWindowHint( GLFW_CONTEXT_VERSION_MAJOR, 4 );
        glfwWindowHint( GLFW_CONTEXT_VERSION_MINOR, 6 );
        glfwWindowHint( GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE );
        glfwWindowHint( GLFW_SAMPLES, 4 );
        glfwWindowHint( GLFW_DECORATED, GLFW_FALSE );

        app.window_ = glfwCreateWindow( app.windowWidth_, app.windowHeight_, app.windowTitle_(), nullptr, nullptr );
        if ( !app.window_ )
        {
            std::cerr << "创建窗口失败\n";
            glfwTerminate();
            return false;
        }

        glfwMakeContextCurrent( app.window_ );
        glfwSwapInterval( 1 );
        glfwSetWindowUserPointer( app.window_, &app );
        glfwSetDropCallback( app.window_, []( GLFWwindow* win, int count, const char** paths )
        {
            auto* droppedApp = static_cast<MineSceneApp*>( glfwGetWindowUserPointer( win ) );
            if ( !droppedApp )
                return;
            std::vector<fs::path> dropped;
            dropped.reserve( std::size_t( std::max( count, 0 ) ) );
            for ( int i = 0; i < count; ++i )
                dropped.emplace_back( paths[i] );
            droppedApp->openFiles_( dropped );
        } );

        if ( app.windowMaximized_ )
            glfwMaximizeWindow( app.window_ );
        else
            glfwSetWindowPos( app.window_, app.windowPosX_, app.windowPosY_ );
        return true;
    }

    bool initRenderer( MineSceneApp& app ) override
    {
        if ( !gladLoadGL( glfwGetProcAddress ) )
        {
            std::cerr << "GLAD 加载失败\n";
            return false;
        }

        glEnable( GL_DEPTH_TEST );
        glEnable( GL_CULL_FACE );
        glEnable( GL_BLEND );
        glBlendFunc( GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA );
        glEnable( GL_PROGRAM_POINT_SIZE );

        std::string error;
        app.sceneProgram_ = LinkProgram( app.sceneVs_, app.sceneFs_, error );
        if ( !app.sceneProgram_ )
        {
            std::cerr << "场景着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.controllerProgram_ = LinkProgram( app.controllerVs_, app.controllerFs_, error );
        if ( !app.controllerProgram_ )
        {
            std::cerr << "控制器着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.texturedSceneProgram_ = LinkProgram( app.texturedSceneVs_, app.texturedSceneFs_, error );
        if ( !app.texturedSceneProgram_ )
        {
            std::cerr << "贴图网格着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.viewportGradientProgram_ = LinkProgram( app.edlFullscreenVs_, app.viewportGradientFs_, error );
        if ( !app.viewportGradientProgram_ )
        {
            std::cerr << "视口渐变着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.edlShadeProgram_ = LinkProgram( app.edlFullscreenVs_, app.edlShadeFs_, error );
        if ( !app.edlShadeProgram_ )
        {
            std::cerr << "EDL shade 着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.edlMixProgram_ = LinkProgram( app.edlFullscreenVs_, app.edlMixFs_, error );
        if ( !app.edlMixProgram_ )
        {
            std::cerr << "EDL mix 着色器编译失败:\n" << error << '\n';
            return false;
        }

        app.edlBilateralProgram_ = LinkProgram( app.edlFullscreenVs_, app.edlBilateralFs_, error );
        if ( !app.edlBilateralProgram_ )
        {
            std::cerr << "EDL bilateral 着色器编译失败:\n" << error << '\n';
            return false;
        }

        sceneUniforms_ = {
            .viewProj = glGetUniformLocation( app.sceneProgram_, "uViewProj" ),
            .view = glGetUniformLocation( app.sceneProgram_, "uView" ),
            .model = glGetUniformLocation( app.sceneProgram_, "uModel" ),
            .cameraPos = glGetUniformLocation( app.sceneProgram_, "uCameraPos" ),
            .lightPosEye = glGetUniformLocation( app.sceneProgram_, "uLightPosEye" ),
            .backColor = glGetUniformLocation( app.sceneProgram_, "uBackColor" ),
            .ambientStrength = glGetUniformLocation( app.sceneProgram_, "uAmbientStrength" ),
            .specularStrength = glGetUniformLocation( app.sceneProgram_, "uSpecularStrength" ),
            .specExp = glGetUniformLocation( app.sceneProgram_, "uSpecExp" ),
            .useLighting = glGetUniformLocation( app.sceneProgram_, "uUseLighting" ),
            .pointSize = glGetUniformLocation( app.sceneProgram_, "uPointSize" ),
            .selected = glGetUniformLocation( app.sceneProgram_, "uSelected" ),
            .flatShading = glGetUniformLocation( app.sceneProgram_, "uFlatShading" ),
            .pointColorMode = glGetUniformLocation( app.sceneProgram_, "uPointColorMode" ),
            .pointNeutralColor = glGetUniformLocation( app.sceneProgram_, "uPointNeutralColor" ),
            .elevationMin = glGetUniformLocation( app.sceneProgram_, "uElevationMin" ),
            .elevationInvRange = glGetUniformLocation( app.sceneProgram_, "uElevationInvRange" ),
            .roundPoints = glGetUniformLocation( app.sceneProgram_, "uRoundPoints" ),
        };
        texturedSceneUniforms_ = {
            .viewProj = glGetUniformLocation( app.texturedSceneProgram_, "uViewProj" ),
            .view = glGetUniformLocation( app.texturedSceneProgram_, "uView" ),
            .model = glGetUniformLocation( app.texturedSceneProgram_, "uModel" ),
            .lightPosEye = glGetUniformLocation( app.texturedSceneProgram_, "uLightPosEye" ),
            .backfaceColor = glGetUniformLocation( app.texturedSceneProgram_, "uBackfaceColor" ),
            .tintColor = glGetUniformLocation( app.texturedSceneProgram_, "uTintColor" ),
            .neutralColor = glGetUniformLocation( app.texturedSceneProgram_, "uNeutralColor" ),
            .elevationMin = glGetUniformLocation( app.texturedSceneProgram_, "uElevationMin" ),
            .elevationInvRange = glGetUniformLocation( app.texturedSceneProgram_, "uElevationInvRange" ),
            .colorMode = glGetUniformLocation( app.texturedSceneProgram_, "uColorMode" ),
            .selected = glGetUniformLocation( app.texturedSceneProgram_, "uSelected" ),
            .baseColorTex = glGetUniformLocation( app.texturedSceneProgram_, "uBaseColorTex" ),
        };
        viewportGradientUniforms_ = {
            .top = glGetUniformLocation( app.viewportGradientProgram_, "uGradientTop" ),
            .bottom = glGetUniformLocation( app.viewportGradientProgram_, "uGradientBottom" ),
        };
        controllerUniforms_ = {
            .mvp = glGetUniformLocation( app.controllerProgram_, "uMvp" ),
            .tex0 = glGetUniformLocation( app.controllerProgram_, "uTex0" ),
            .tex1 = glGetUniformLocation( app.controllerProgram_, "uTex1" ),
            .tex2 = glGetUniformLocation( app.controllerProgram_, "uTex2" ),
            .baseColor = glGetUniformLocation( app.controllerProgram_, "uBaseColor" ),
        };
        edlShadeUniforms_ = {
            .colorTex = glGetUniformLocation( app.edlShadeProgram_, "uColorTex" ),
            .depthTex = glGetUniformLocation( app.edlShadeProgram_, "uDepthTex" ),
            .invSceneSize = glGetUniformLocation( app.edlShadeProgram_, "uInvSceneSize" ),
            .radius = glGetUniformLocation( app.edlShadeProgram_, "uRadius" ),
            .strength = glGetUniformLocation( app.edlShadeProgram_, "uStrength" ),
            .depthScale = glGetUniformLocation( app.edlShadeProgram_, "uDepthScale" ),
            .scale = glGetUniformLocation( app.edlShadeProgram_, "uScale" ),
            .perspective = glGetUniformLocation( app.edlShadeProgram_, "uPerspective" ),
            .nearPlane = glGetUniformLocation( app.edlShadeProgram_, "uNearPlane" ),
            .farPlane = glGetUniformLocation( app.edlShadeProgram_, "uFarPlane" ),
        };
        edlMixUniforms_ = {
            .shadeTex1 = glGetUniformLocation( app.edlMixProgram_, "uShadeTex1" ),
            .shadeTex2 = glGetUniformLocation( app.edlMixProgram_, "uShadeTex2" ),
            .shadeTex4 = glGetUniformLocation( app.edlMixProgram_, "uShadeTex4" ),
            .depthTex = glGetUniformLocation( app.edlMixProgram_, "uDepthTex" ),
        };
        edlBilateralUniforms_ = {
            .inputTex = glGetUniformLocation( app.edlBilateralProgram_, "uInputTex" ),
            .depthTex = glGetUniformLocation( app.edlBilateralProgram_, "uDepthTex" ),
            .invSceneSize = glGetUniformLocation( app.edlBilateralProgram_, "uInvSceneSize" ),
            .scale = glGetUniformLocation( app.edlBilateralProgram_, "uScale" ),
            .depthScale = glGetUniformLocation( app.edlBilateralProgram_, "uDepthScale" ),
            .sigma = glGetUniformLocation( app.edlBilateralProgram_, "uSigma" ),
            .sigmaDepth = glGetUniformLocation( app.edlBilateralProgram_, "uSigmaDepth" ),
            .perspective = glGetUniformLocation( app.edlBilateralProgram_, "uPerspective" ),
            .nearPlane = glGetUniformLocation( app.edlBilateralProgram_, "uNearPlane" ),
            .farPlane = glGetUniformLocation( app.edlBilateralProgram_, "uFarPlane" ),
        };

        glGenVertexArrays( 1, &fullscreenVao_ );

        return true;
    }

    void initImGui( MineSceneApp& app ) override
    {
        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        io.IniFilename = nullptr;
        app.loadFonts_( io );

        ImGui_ImplGlfw_InitForOpenGL( app.window_, true );
        ImGui_ImplOpenGL3_Init( "#version 460 core" );
        app.applyStyle_();
    }

    void shutdown( MineSceneApp& app ) override
    {
        for ( auto& object : app.objects_ )
            deleteSceneObjectGpu( object );

        for ( auto& [_, icon] : app.iconTextures_ )
            if ( icon.texture )
                glDeleteTextures( 1, &icon.texture );

        if ( app.controllerGpu_.vao )
            glDeleteVertexArrays( 1, &app.controllerGpu_.vao );
        if ( app.controllerGpu_.vbo )
            glDeleteBuffers( 1, &app.controllerGpu_.vbo );
        if ( app.controllerGpu_.ebo )
            glDeleteBuffers( 1, &app.controllerGpu_.ebo );
        glDeleteTextures( 3, app.controllerGpu_.textures );
        DeleteGpuMesh( app.controllerCubeEdgeGpu_ );
        DeleteGpuMesh( app.controllerArrowGpus_[0] );
        DeleteGpuMesh( app.controllerArrowGpus_[1] );
        DeleteGpuMesh( app.controllerArrowEdgeGpus_[0] );
        DeleteGpuMesh( app.controllerArrowEdgeGpus_[1] );
        DeleteGpuMesh( app.controllerAxisGpus_[0] );
        DeleteGpuMesh( app.controllerAxisGpus_[1] );
        DeleteGpuMesh( app.controllerAxisGpus_[2] );

        if ( app.sceneProgram_ )
            glDeleteProgram( app.sceneProgram_ );
        if ( app.controllerProgram_ )
            glDeleteProgram( app.controllerProgram_ );
        if ( app.texturedSceneProgram_ )
            glDeleteProgram( app.texturedSceneProgram_ );
        if ( app.viewportGradientProgram_ )
            glDeleteProgram( app.viewportGradientProgram_ );
        if ( app.edlShadeProgram_ )
            glDeleteProgram( app.edlShadeProgram_ );
        if ( app.edlMixProgram_ )
            glDeleteProgram( app.edlMixProgram_ );
        if ( app.edlBilateralProgram_ )
            glDeleteProgram( app.edlBilateralProgram_ );
        if ( fullscreenVao_ )
            glDeleteVertexArrays( 1, &fullscreenVao_ );
        deleteEdlTarget_();

        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow( app.window_ );
        glfwTerminate();
    }

    void beginFrame( MineSceneApp& app ) override
    {
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
        glfwGetWindowSize( app.window_, &app.windowWidth_, &app.windowHeight_ );
        glfwGetFramebufferSize( app.window_, &app.framebufferWidth_, &app.framebufferHeight_ );
        app.framebufferScale_ = ImVec2(
            app.windowWidth_ > 0 ? float( app.framebufferWidth_ ) / float( app.windowWidth_ ) : 1.0f,
            app.windowHeight_ > 0 ? float( app.framebufferHeight_ ) / float( app.windowHeight_ ) : 1.0f );
    }

    void endFrame( MineSceneApp& app ) override
    {
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData( ImGui::GetDrawData() );
        glfwSwapBuffers( app.window_ );
    }

    void renderScene( MineSceneApp& app ) override
    {
        using Clock = std::chrono::steady_clock;
        const auto renderStartTime = Clock::now();
        RenderSceneStats stats;

        app.updateSceneOrigin_( true );
        const FrameViewport viewport = frameViewport_( app );
        const bool edlActive = beginSceneTarget_( app, viewport );

        app.refreshViewProjectionCache_();
        const glm::mat4& view = app.cachedViewMatrix_;
        const glm::mat4& viewProj = app.cachedViewProjectionMatrix_;
        const glm::vec3 sceneLightPosEye( 0.0f, 0.3f, 0.0f );

        bindSceneProgram_( app, view, viewProj, sceneLightPosEye );

        for ( auto& object : app.objects_ )
            renderVisibleObject_<Clock>( app, object, view, viewProj, sceneLightPosEye, stats );

        if ( edlActive )
            compositeEdl_( app, viewport );

        if ( app.cornerViewCubeEnabled_ )
            renderCornerController( app );

        glBindVertexArray( 0 );
        glUseProgram( 0 );
        glDisable( GL_SCISSOR_TEST );

        app.texturedMeshResidentSubmeshesLastFrame_ = stats.texturedResidentSubmeshCount;
        app.texturedMeshResidentBytesLastFrame_ = stats.texturedResidentBytes;
        app.texturedMeshVisibleObjectsLastFrame_ = stats.texturedVisibleObjectCount;
        app.texturedMeshVisibleSubmeshesLastFrame_ = stats.texturedVisibleSubmeshCount;
        app.texturedMeshDrawnSubmeshesLastFrame_ = stats.texturedDrawnSubmeshCount;
        app.texturedMeshDrawnTrianglesLastFrame_ = stats.texturedDrawnTriangleCount;
        app.texturedMeshDrawCpuTimeMsLastFrame_ = stats.texturedDrawCpuTimeMs;
        app.renderCpuTimeMsLastFrame_ = std::chrono::duration<double, std::milli>( Clock::now() - renderStartTime ).count();
    }

    GLuint uploadTexture( const PngImage& image ) override
    {
        return UploadTexture( image );
    }

    bool uploadColoredMesh( const ColoredMeshData& mesh, GpuMesh& gpu ) override
    {
        return UploadColoredMesh( mesh, gpu );
    }

    bool uploadControllerMesh( const ControllerMeshData& mesh, const std::vector<int>& slots, ControllerGpu& gpu ) override
    {
        return UploadControllerMesh( mesh, slots, gpu );
    }

    bool ensurePointChunkGpu( SceneObject& object, std::size_t chunkIndex, std::size_t stride ) override
    {
        return EnsurePointChunkGpu( object, chunkIndex, stride );
    }

    bool uploadSceneObject( SceneObject& object, std::size_t maxTexturedSubmeshes = SIZE_MAX ) override
    {
        return UploadSceneObject( object, maxTexturedSubmeshes );
    }

    void deleteSceneObjectGpu( SceneObject& object ) override
    {
        DeleteSceneObjectGpu( object );
    }

private:
    struct RenderSceneStats
    {
        double texturedDrawCpuTimeMs{ 0.0 };
        std::size_t texturedResidentSubmeshCount{ 0 };
        std::size_t texturedResidentBytes{ 0 };
        std::size_t texturedVisibleObjectCount{ 0 };
        std::size_t texturedVisibleSubmeshCount{ 0 };
        std::size_t texturedDrawnSubmeshCount{ 0 };
        std::size_t texturedDrawnTriangleCount{ 0 };
    };

    struct SceneUniformLocations
    {
        GLint viewProj{ -1 };
        GLint view{ -1 };
        GLint model{ -1 };
        GLint cameraPos{ -1 };
        GLint lightPosEye{ -1 };
        GLint backColor{ -1 };
        GLint ambientStrength{ -1 };
        GLint specularStrength{ -1 };
        GLint specExp{ -1 };
        GLint useLighting{ -1 };
        GLint pointSize{ -1 };
        GLint selected{ -1 };
        GLint flatShading{ -1 };
        GLint pointColorMode{ -1 };
        GLint pointNeutralColor{ -1 };
        GLint elevationMin{ -1 };
        GLint elevationInvRange{ -1 };
        GLint roundPoints{ -1 };
    };

    struct TexturedSceneUniformLocations
    {
        GLint viewProj{ -1 };
        GLint view{ -1 };
        GLint model{ -1 };
        GLint lightPosEye{ -1 };
        GLint backfaceColor{ -1 };
        GLint tintColor{ -1 };
        GLint neutralColor{ -1 };
        GLint elevationMin{ -1 };
        GLint elevationInvRange{ -1 };
        GLint colorMode{ -1 };
        GLint selected{ -1 };
        GLint baseColorTex{ -1 };
    };

    struct ViewportGradientUniformLocations
    {
        GLint top{ -1 };
        GLint bottom{ -1 };
    };

    struct ControllerUniformLocations
    {
        GLint mvp{ -1 };
        GLint tex0{ -1 };
        GLint tex1{ -1 };
        GLint tex2{ -1 };
        GLint baseColor{ -1 };
    };

    struct EdlShadeUniformLocations
    {
        GLint colorTex{ -1 };
        GLint depthTex{ -1 };
        GLint invSceneSize{ -1 };
        GLint radius{ -1 };
        GLint strength{ -1 };
        GLint depthScale{ -1 };
        GLint scale{ -1 };
        GLint perspective{ -1 };
        GLint nearPlane{ -1 };
        GLint farPlane{ -1 };
    };

    struct EdlMixUniformLocations
    {
        GLint shadeTex1{ -1 };
        GLint shadeTex2{ -1 };
        GLint shadeTex4{ -1 };
        GLint depthTex{ -1 };
    };

    struct EdlBilateralUniformLocations
    {
        GLint inputTex{ -1 };
        GLint depthTex{ -1 };
        GLint invSceneSize{ -1 };
        GLint scale{ -1 };
        GLint depthScale{ -1 };
        GLint sigma{ -1 };
        GLint sigmaDepth{ -1 };
        GLint perspective{ -1 };
        GLint nearPlane{ -1 };
        GLint farPlane{ -1 };
    };

    struct FrameViewport
    {
        GLint x{ 0 };
        GLint y{ 0 };
        GLsizei width{ 0 };
        GLsizei height{ 0 };

        bool valid() const
        {
            return width > 0 && height > 0;
        }
    };

    struct EdlTarget
    {
        GLuint fbo{ 0 };
        GLuint color{ 0 };
        GLuint depth{ 0 };
        GLsizei width{ 0 };
        GLsizei height{ 0 };
    };

    struct EdlShadeTarget
    {
        GLuint fbo{ 0 };
        GLuint color{ 0 };
        GLsizei width{ 0 };
        GLsizei height{ 0 };
    };

    SceneUniformLocations sceneUniforms_{};
    TexturedSceneUniformLocations texturedSceneUniforms_{};
    ViewportGradientUniformLocations viewportGradientUniforms_{};
    ControllerUniformLocations controllerUniforms_{};
    EdlShadeUniformLocations edlShadeUniforms_{};
    EdlMixUniformLocations edlMixUniforms_{};
    EdlBilateralUniformLocations edlBilateralUniforms_{};
    EdlTarget edlTarget_{};
    std::array<EdlShadeTarget, 3> edlShadeTargets_{};
    std::array<EdlShadeTarget, 3> edlFilteredTargets_{};
    GLuint fullscreenVao_{ 0 };
    std::uint64_t texturedMeshUseTick_{ 1 };

    FrameViewport frameViewport_( const MineSceneApp& app ) const
    {
        const GLint vpX = GLint( app.viewportRect_.pos.x * app.framebufferScale_.x );
        const GLint vpW = GLint( app.viewportRect_.size.x * app.framebufferScale_.x );
        const GLint vpH = GLint( app.viewportRect_.size.y * app.framebufferScale_.y );
        const GLint vpY = app.framebufferHeight_ - GLint( ( app.viewportRect_.pos.y + app.viewportRect_.size.y ) * app.framebufferScale_.y );
        return { vpX, vpY, std::max( vpW, 0 ), std::max( vpH, 0 ) };
    }

    glm::vec3 frameClearColor_( const MineSceneApp& app ) const
    {
        if ( app.theme_ == UiTheme::Light )
            return { 0.85f, 0.86f, 0.88f };
        return { 0.08f, 0.09f, 0.10f };
    }

    glm::vec3 viewportClearColor_( const MineSceneApp& app, bool edlActive ) const
    {
        (void)edlActive;
        return glm::clamp( app.viewportClearColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
    }

    glm::vec3 viewportGradientBottomColor_( const MineSceneApp& app ) const
    {
        return glm::clamp( app.viewportGradientBottomColor_, glm::vec3( 0.0f ), glm::vec3( 1.0f ) );
    }

    void clearDefaultFrame_( const MineSceneApp& app )
    {
        const glm::vec3 color = frameClearColor_( app );
        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        glViewport( 0, 0, app.framebufferWidth_, app.framebufferHeight_ );
        glEnable( GL_SCISSOR_TEST );
        glScissor( 0, 0, app.framebufferWidth_, app.framebufferHeight_ );
        glClearColor( color.r, color.g, color.b, 1.0f );
        glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
    }

    void drawViewportGradient_( const MineSceneApp& app )
    {
        if ( !app.viewportGradientEnabled_ || !app.viewportGradientProgram_ || !fullscreenVao_ )
            return;

        const GLboolean depthWasEnabled = glIsEnabled( GL_DEPTH_TEST );
        const GLboolean blendWasEnabled = glIsEnabled( GL_BLEND );
        const GLboolean cullWasEnabled = glIsEnabled( GL_CULL_FACE );
        GLboolean depthMask = GL_TRUE;
        glGetBooleanv( GL_DEPTH_WRITEMASK, &depthMask );

        glDisable( GL_DEPTH_TEST );
        glDisable( GL_BLEND );
        glDisable( GL_CULL_FACE );
        glDepthMask( GL_FALSE );

        const glm::vec3 topColor = viewportClearColor_( app, false );
        const glm::vec3 bottomColor = viewportGradientBottomColor_( app );
        glUseProgram( app.viewportGradientProgram_ );
        glUniform3fv( viewportGradientUniforms_.top, 1, &topColor[0] );
        glUniform3fv( viewportGradientUniforms_.bottom, 1, &bottomColor[0] );
        glBindVertexArray( fullscreenVao_ );
        glDrawArrays( GL_TRIANGLES, 0, 3 );
        glBindVertexArray( 0 );
        glUseProgram( 0 );

        glDepthMask( depthMask );
        if ( depthWasEnabled )
            glEnable( GL_DEPTH_TEST );
        if ( blendWasEnabled )
            glEnable( GL_BLEND );
        if ( cullWasEnabled )
            glEnable( GL_CULL_FACE );
    }

    void clearViewport_( const MineSceneApp& app, const FrameViewport&, bool edlActive )
    {
        const glm::vec3 color = app.viewportGradientEnabled_
            ? viewportGradientBottomColor_( app )
            : viewportClearColor_( app, edlActive );
        glClearColor( color.r, color.g, color.b, 1.0f );
        glClear( GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT );
        drawViewportGradient_( app );
    }

    bool beginSceneTarget_( MineSceneApp& app, const FrameViewport& viewport )
    {
        clearDefaultFrame_( app );
        if ( !viewport.valid() )
            return false;

        const bool wantsEdl = app.edlEnabled_
            && app.edlShadeProgram_ != 0
            && app.edlMixProgram_ != 0
            && app.edlBilateralProgram_ != 0;
        if ( wantsEdl && ensureEdlTarget_( viewport.width, viewport.height ) )
        {
            glBindFramebuffer( GL_FRAMEBUFFER, edlTarget_.fbo );
            glViewport( 0, 0, viewport.width, viewport.height );
            glEnable( GL_SCISSOR_TEST );
            glScissor( 0, 0, viewport.width, viewport.height );
            clearViewport_( app, viewport, true );
            return true;
        }

        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        glViewport( viewport.x, viewport.y, viewport.width, viewport.height );
        glEnable( GL_SCISSOR_TEST );
        glScissor( viewport.x, viewport.y, viewport.width, viewport.height );
        clearViewport_( app, viewport, false );
        return false;
    }

    bool ensureEdlTarget_( GLsizei width, GLsizei height )
    {
        if ( width <= 0 || height <= 0 )
            return false;
        if ( edlTarget_.fbo && edlTarget_.width == width && edlTarget_.height == height )
            return true;

        deleteEdlTarget_();

        glGenFramebuffers( 1, &edlTarget_.fbo );
        glBindFramebuffer( GL_FRAMEBUFFER, edlTarget_.fbo );

        glGenTextures( 1, &edlTarget_.color );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.color );
        glTexImage2D( GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE );
        glFramebufferTexture2D( GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, edlTarget_.color, 0 );

        glGenTextures( 1, &edlTarget_.depth );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.depth );
        glTexImage2D( GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, width, height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE );
        glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_NONE );
        glFramebufferTexture2D( GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, edlTarget_.depth, 0 );

        const GLenum drawBuffer = GL_COLOR_ATTACHMENT0;
        glDrawBuffers( 1, &drawBuffer );

        const bool complete = glCheckFramebufferStatus( GL_FRAMEBUFFER ) == GL_FRAMEBUFFER_COMPLETE;
        glBindTexture( GL_TEXTURE_2D, 0 );
        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        if ( !complete )
        {
            deleteEdlTarget_();
            return false;
        }

        edlTarget_.width = width;
        edlTarget_.height = height;

        for ( std::size_t i = 0; i < edlShadeTargets_.size(); ++i )
        {
            const GLsizei scale = GLsizei( 1u << i );
            EdlShadeTarget& shadeTarget = edlShadeTargets_[i];
            shadeTarget.width = std::max<GLsizei>( 1, ( width + scale - 1 ) / scale );
            shadeTarget.height = std::max<GLsizei>( 1, ( height + scale - 1 ) / scale );

            glGenFramebuffers( 1, &shadeTarget.fbo );
            glBindFramebuffer( GL_FRAMEBUFFER, shadeTarget.fbo );

            glGenTextures( 1, &shadeTarget.color );
            glBindTexture( GL_TEXTURE_2D, shadeTarget.color );
            glTexImage2D( GL_TEXTURE_2D, 0, GL_RGBA8, shadeTarget.width, shadeTarget.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr );
            glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
            glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
            glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE );
            glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE );
            glFramebufferTexture2D( GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, shadeTarget.color, 0 );

            glDrawBuffers( 1, &drawBuffer );
            if ( glCheckFramebufferStatus( GL_FRAMEBUFFER ) != GL_FRAMEBUFFER_COMPLETE )
            {
                glBindTexture( GL_TEXTURE_2D, 0 );
                glBindFramebuffer( GL_FRAMEBUFFER, 0 );
                deleteEdlTarget_();
                return false;
            }

            if ( i > 0 )
            {
                EdlShadeTarget& filteredTarget = edlFilteredTargets_[i];
                filteredTarget.width = shadeTarget.width;
                filteredTarget.height = shadeTarget.height;

                glGenFramebuffers( 1, &filteredTarget.fbo );
                glBindFramebuffer( GL_FRAMEBUFFER, filteredTarget.fbo );

                glGenTextures( 1, &filteredTarget.color );
                glBindTexture( GL_TEXTURE_2D, filteredTarget.color );
                glTexImage2D( GL_TEXTURE_2D, 0, GL_RGBA8, filteredTarget.width, filteredTarget.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr );
                glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR );
                glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR );
                glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE );
                glTexParameteri( GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE );
                glFramebufferTexture2D( GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, filteredTarget.color, 0 );

                glDrawBuffers( 1, &drawBuffer );
                if ( glCheckFramebufferStatus( GL_FRAMEBUFFER ) != GL_FRAMEBUFFER_COMPLETE )
                {
                    glBindTexture( GL_TEXTURE_2D, 0 );
                    glBindFramebuffer( GL_FRAMEBUFFER, 0 );
                    deleteEdlTarget_();
                    return false;
                }
            }
        }

        glBindTexture( GL_TEXTURE_2D, 0 );
        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        return true;
    }

    void deleteEdlTarget_()
    {
        for ( EdlShadeTarget& filteredTarget : edlFilteredTargets_ )
        {
            if ( filteredTarget.color )
                glDeleteTextures( 1, &filteredTarget.color );
            if ( filteredTarget.fbo )
                glDeleteFramebuffers( 1, &filteredTarget.fbo );
            filteredTarget = {};
        }
        for ( EdlShadeTarget& shadeTarget : edlShadeTargets_ )
        {
            if ( shadeTarget.color )
                glDeleteTextures( 1, &shadeTarget.color );
            if ( shadeTarget.fbo )
                glDeleteFramebuffers( 1, &shadeTarget.fbo );
            shadeTarget = {};
        }
        if ( edlTarget_.color )
            glDeleteTextures( 1, &edlTarget_.color );
        if ( edlTarget_.depth )
            glDeleteTextures( 1, &edlTarget_.depth );
        if ( edlTarget_.fbo )
            glDeleteFramebuffers( 1, &edlTarget_.fbo );
        edlTarget_ = {};
    }

    float edlDepthScale_( const MineSceneApp& app ) const
    {
        const Bounds bounds = app.combinedBounds_();
        if ( !bounds.valid )
            return 1.0f;
        const glm::vec3 size = bounds.size();
        const float diagonalScale = bounds.radius() * 0.0065f;
        const float heightScale = std::max( size.z * 0.035f, 0.08f );
        return std::clamp( std::min( diagonalScale, heightScale ), 0.05f, 120.0f );
    }

    void compositeEdl_( MineSceneApp& app, const FrameViewport& viewport )
    {
        const GLboolean depthWasEnabled = glIsEnabled( GL_DEPTH_TEST );
        const GLboolean blendWasEnabled = glIsEnabled( GL_BLEND );
        const GLboolean cullWasEnabled = glIsEnabled( GL_CULL_FACE );
        glDisable( GL_DEPTH_TEST );
        glDisable( GL_BLEND );
        glDisable( GL_CULL_FACE );

        glUseProgram( app.edlShadeProgram_ );
        glActiveTexture( GL_TEXTURE0 );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.color );
        glActiveTexture( GL_TEXTURE1 );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.depth );

        glBindVertexArray( fullscreenVao_ );
        const float depthScale = edlDepthScale_( app );
        glUniform1i( edlShadeUniforms_.colorTex, 0 );
        glUniform1i( edlShadeUniforms_.depthTex, 1 );
        glUniform2f( edlShadeUniforms_.invSceneSize, 1.0f / float( edlTarget_.width ), 1.0f / float( edlTarget_.height ) );
        glUniform1f( edlShadeUniforms_.radius, std::max( app.edlRadius_, 0.25f ) );
        glUniform1f( edlShadeUniforms_.strength, std::max( app.edlStrength_, 0.0f ) );
        glUniform1f( edlShadeUniforms_.depthScale, depthScale );
        glUniform1i( edlShadeUniforms_.perspective, app.camera_.perspective() ? 1 : 0 );
        glUniform1f( edlShadeUniforms_.nearPlane, app.camera_.perspective() ? 0.05f : -50000.0f );
        glUniform1f( edlShadeUniforms_.farPlane, 50000.0f );

        for ( std::size_t i = 0; i < edlShadeTargets_.size(); ++i )
        {
            const EdlShadeTarget& shadeTarget = edlShadeTargets_[i];
            if ( !shadeTarget.fbo || !shadeTarget.color )
                continue;

            glBindFramebuffer( GL_FRAMEBUFFER, shadeTarget.fbo );
            glViewport( 0, 0, shadeTarget.width, shadeTarget.height );
            glEnable( GL_SCISSOR_TEST );
            glScissor( 0, 0, shadeTarget.width, shadeTarget.height );
            glClearColor( 0.0f, 0.0f, 0.0f, 1.0f );
            glClear( GL_COLOR_BUFFER_BIT );
            glUniform1f( edlShadeUniforms_.scale, float( 1u << i ) );
            glDrawArrays( GL_TRIANGLES, 0, 3 );
        }

        glUseProgram( app.edlBilateralProgram_ );
        glUniform1i( edlBilateralUniforms_.inputTex, 0 );
        glUniform1i( edlBilateralUniforms_.depthTex, 1 );
        glUniform2f( edlBilateralUniforms_.invSceneSize, 1.0f / float( edlTarget_.width ), 1.0f / float( edlTarget_.height ) );
        glUniform1f( edlBilateralUniforms_.depthScale, depthScale );
        glUniform1f( edlBilateralUniforms_.sigma, 2.0f );
        glUniform1f( edlBilateralUniforms_.sigmaDepth, 0.40f );
        glUniform1i( edlBilateralUniforms_.perspective, app.camera_.perspective() ? 1 : 0 );
        glUniform1f( edlBilateralUniforms_.nearPlane, app.camera_.perspective() ? 0.05f : -50000.0f );
        glUniform1f( edlBilateralUniforms_.farPlane, 50000.0f );

        glActiveTexture( GL_TEXTURE1 );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.depth );
        for ( std::size_t i = 1; i < edlShadeTargets_.size(); ++i )
        {
            const EdlShadeTarget& shadeTarget = edlShadeTargets_[i];
            const EdlShadeTarget& filteredTarget = edlFilteredTargets_[i];
            if ( !shadeTarget.color || !filteredTarget.fbo || !filteredTarget.color )
                continue;

            glBindFramebuffer( GL_FRAMEBUFFER, filteredTarget.fbo );
            glViewport( 0, 0, filteredTarget.width, filteredTarget.height );
            glEnable( GL_SCISSOR_TEST );
            glScissor( 0, 0, filteredTarget.width, filteredTarget.height );
            glClearColor( 0.0f, 0.0f, 0.0f, 1.0f );
            glClear( GL_COLOR_BUFFER_BIT );
            glActiveTexture( GL_TEXTURE0 );
            glBindTexture( GL_TEXTURE_2D, shadeTarget.color );
            glUniform1f( edlBilateralUniforms_.scale, float( 1u << i ) );
            glDrawArrays( GL_TRIANGLES, 0, 3 );
        }

        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        glViewport( viewport.x, viewport.y, viewport.width, viewport.height );
        glEnable( GL_SCISSOR_TEST );
        glScissor( viewport.x, viewport.y, viewport.width, viewport.height );

        glUseProgram( app.edlMixProgram_ );
        glActiveTexture( GL_TEXTURE0 );
        glBindTexture( GL_TEXTURE_2D, edlShadeTargets_[0].color );
        glActiveTexture( GL_TEXTURE1 );
        glBindTexture( GL_TEXTURE_2D, edlFilteredTargets_[1].color ? edlFilteredTargets_[1].color : edlShadeTargets_[1].color );
        glActiveTexture( GL_TEXTURE2 );
        glBindTexture( GL_TEXTURE_2D, edlFilteredTargets_[2].color ? edlFilteredTargets_[2].color : edlShadeTargets_[2].color );
        glActiveTexture( GL_TEXTURE3 );
        glBindTexture( GL_TEXTURE_2D, edlTarget_.depth );
        glUniform1i( edlMixUniforms_.shadeTex1, 0 );
        glUniform1i( edlMixUniforms_.shadeTex2, 1 );
        glUniform1i( edlMixUniforms_.shadeTex4, 2 );
        glUniform1i( edlMixUniforms_.depthTex, 3 );
        glDrawArrays( GL_TRIANGLES, 0, 3 );
        glBindVertexArray( 0 );

        for ( int unit = 3; unit >= 0; --unit )
        {
            glActiveTexture( GLenum( GL_TEXTURE0 + unit ) );
            glBindTexture( GL_TEXTURE_2D, 0 );
        }
        glActiveTexture( GL_TEXTURE0 );
        glUseProgram( 0 );

        if ( depthWasEnabled )
            glEnable( GL_DEPTH_TEST );
        if ( blendWasEnabled )
            glEnable( GL_BLEND );
        if ( cullWasEnabled )
            glEnable( GL_CULL_FACE );
    }

    void bindSceneProgram_( MineSceneApp& app, const glm::mat4& view, const glm::mat4& viewProj, const glm::vec3& sceneLightPosEye )
    {
        glUseProgram( app.sceneProgram_ );
        glUniformMatrix4fv( sceneUniforms_.viewProj, 1, GL_FALSE, &viewProj[0][0] );
        glUniformMatrix4fv( sceneUniforms_.view, 1, GL_FALSE, &view[0][0] );
        glUniform3fv( sceneUniforms_.cameraPos, 1, &app.camera_.position()[0] );
        glUniform3fv( sceneUniforms_.lightPosEye, 1, &sceneLightPosEye[0] );
        glUniform1f( sceneUniforms_.specExp, 35.0f );
        glUniform1f( sceneUniforms_.specularStrength, 0.5f );

        const Bounds elevationBounds = app.combinedBounds_();
        float elevationMin = 0.0f;
        float elevationInvRange = 1.0f;
        if ( elevationBounds.valid )
        {
            elevationMin = elevationBounds.min.z;
            elevationInvRange = 1.0f / std::max( elevationBounds.max.z - elevationBounds.min.z, 1e-4f );
        }
        glUniform1f( sceneUniforms_.elevationMin, elevationMin );
        glUniform1f( sceneUniforms_.elevationInvRange, elevationInvRange );
    }

    void applyBaseObjectUniforms_( MineSceneApp& app, const SceneObject& object, const glm::mat4& model )
    {
        glUniformMatrix4fv( sceneUniforms_.model, 1, GL_FALSE, &model[0][0] );
        const bool pointCloud = object.kind == DataKind::PointCloud;
        glUniform1i( sceneUniforms_.useLighting, object.kind == DataKind::Mesh ? 1 : 0 );
        const float pointSize = std::clamp( app.pointCloudPointSize_, 1.0f, 12.0f );
        glUniform1f( sceneUniforms_.pointSize, pointSize );
        glUniform1i( sceneUniforms_.selected, 0 );
        glUniform1i( sceneUniforms_.flatShading, 0 );
        int colorMode = 0;
        if ( app.pointColorMode_ == PointColorMode::Neutral )
            colorMode = 1;
        else if ( app.pointColorMode_ == PointColorMode::Elevation )
            colorMode = 2;
        glUniform1i( sceneUniforms_.pointColorMode, colorMode );
        glUniform1i( sceneUniforms_.roundPoints, pointCloud && app.roundPointSprites_ ? 1 : 0 );
        const glm::vec3 neutralColor( 0.94f, 0.94f, 0.90f );
        glUniform3fv( sceneUniforms_.pointNeutralColor, 1, &neutralColor[0] );
        const glm::vec3 backColor( 0.18f, 0.32f, 0.92f );
        glUniform3fv( sceneUniforms_.backColor, 1, &backColor[0] );
        glUniform1f( sceneUniforms_.ambientStrength, 0.10f );
    }

    bool objectHasRenderableGpu_( const SceneObject& object ) const
    {
        if ( object.kind == DataKind::PointCloud && !object.pointChunks.empty() )
        {
            for ( const std::size_t chunkIndex : object.activePointChunks )
            {
                if ( chunkIndex >= object.pointChunkGpus.size() )
                    continue;
                const auto& chunkGpu = object.pointChunkGpus[chunkIndex];
                if ( chunkGpu.gpu.vao && chunkGpu.uploadedPointCount > 0 )
                    return true;
            }
            return false;
        }

        if ( object.kind == DataKind::TexturedMesh )
        {
            return std::any_of( object.texturedSubmeshes.begin(), object.texturedSubmeshes.end(), []( const TexturedSubmesh& submesh )
            {
                return submesh.gpu.vao != 0 && submesh.gpu.texture != 0;
            } );
        }

        return object.gpu.vao != 0;
    }

    void collectTexturedMeshStats_( const SceneObject& object, RenderSceneStats& stats ) const
    {
        ++stats.texturedVisibleObjectCount;
        for ( const auto& submesh : object.texturedSubmeshes )
        {
            if ( submesh.gpu.vao != 0 && submesh.gpu.texture != 0 )
            {
                ++stats.texturedResidentSubmeshCount;
                stats.texturedResidentBytes += submesh.gpuBytes;
                ++stats.texturedVisibleSubmeshCount;
            }
        }
    }

    void drawPointCloudObject_( SceneObject& object )
    {
        glDisable( GL_CULL_FACE );
        if ( !object.pointChunks.empty() )
        {
            for ( const std::size_t chunkIndex : object.activePointChunks )
            {
                if ( chunkIndex >= object.pointChunkGpus.size() )
                    continue;
                const auto& chunkGpu = object.pointChunkGpus[chunkIndex];
                if ( !chunkGpu.gpu.vao || chunkGpu.uploadedPointCount == 0 )
                    continue;
                glBindVertexArray( chunkGpu.gpu.vao );
                glDrawArrays( GL_POINTS, 0, chunkGpu.gpu.indexCount );
            }
        }
        else
        {
            glBindVertexArray( object.gpu.vao );
            glDrawArrays( GL_POINTS, 0, object.gpu.indexCount );
        }
        glEnable( GL_CULL_FACE );
    }

    template<typename Clock>
    void drawTexturedMeshObject_( MineSceneApp& app,
                                  SceneObject& object,
                                  const glm::mat4& view,
                                  const glm::mat4& viewProj,
                                  const glm::mat4& model,
                                  const glm::vec3& sceneLightPosEye,
                                  RenderSceneStats& stats )
    {
        glDisable( GL_CULL_FACE );
        glUseProgram( app.texturedSceneProgram_ );
        glUniformMatrix4fv( texturedSceneUniforms_.viewProj, 1, GL_FALSE, &viewProj[0][0] );
        glUniformMatrix4fv( texturedSceneUniforms_.view, 1, GL_FALSE, &view[0][0] );
        glUniformMatrix4fv( texturedSceneUniforms_.model, 1, GL_FALSE, &model[0][0] );
        glUniform3fv( texturedSceneUniforms_.lightPosEye, 1, &sceneLightPosEye[0] );
        const glm::vec3 backfaceColor( 0.54f, 0.58f, 0.62f );
        const glm::vec3 tintColor( 0.16f, 0.56f, 0.92f );
        const glm::vec3 neutralColor( 0.94f, 0.94f, 0.90f );
        glUniform3fv( texturedSceneUniforms_.backfaceColor, 1, &backfaceColor[0] );
        glUniform3fv( texturedSceneUniforms_.tintColor, 1, &tintColor[0] );
        glUniform3fv( texturedSceneUniforms_.neutralColor, 1, &neutralColor[0] );
        int colorMode = 0;
        if ( app.pointColorMode_ == PointColorMode::Neutral )
            colorMode = 1;
        else if ( app.pointColorMode_ == PointColorMode::Elevation )
            colorMode = 2;
        glUniform1i( texturedSceneUniforms_.colorMode, colorMode );
        const Bounds elevationBounds = app.combinedBounds_();
        float elevationMin = 0.0f;
        float elevationInvRange = 1.0f;
        if ( elevationBounds.valid )
        {
            elevationMin = elevationBounds.min.z;
            elevationInvRange = 1.0f / std::max( elevationBounds.max.z - elevationBounds.min.z, 1e-4f );
        }
        glUniform1f( texturedSceneUniforms_.elevationMin, elevationMin );
        glUniform1f( texturedSceneUniforms_.elevationInvRange, elevationInvRange );
        glUniform1i( texturedSceneUniforms_.selected, 0 );
        glActiveTexture( GL_TEXTURE0 );
        glUniform1i( texturedSceneUniforms_.baseColorTex, 0 );

        const auto drawStartTime = Clock::now();
        for ( auto& submesh : object.texturedSubmeshes )
        {
            if ( !submesh.gpu.vao || !submesh.gpu.texture || submesh.gpu.indexCount == 0 )
                continue;
            glBindTexture( GL_TEXTURE_2D, submesh.gpu.texture );
            glBindVertexArray( submesh.gpu.vao );
            glDrawElements( GL_TRIANGLES, submesh.gpu.indexCount, GL_UNSIGNED_INT, nullptr );
            submesh.lastTouchedTick = texturedMeshUseTick_++;
            ++stats.texturedDrawnSubmeshCount;
            stats.texturedDrawnTriangleCount += std::size_t( submesh.gpu.indexCount ) / 3u;
        }
        stats.texturedDrawCpuTimeMs += std::chrono::duration<double, std::milli>( Clock::now() - drawStartTime ).count();

        bindSceneProgram_( app, view, viewProj, sceneLightPosEye );
        glEnable( GL_CULL_FACE );
    }

    void drawMeshObject_( MineSceneApp& app, const SceneObject& object )
    {
        glDisable( GL_CULL_FACE );
        glBindVertexArray( object.gpu.vao );

        const bool drawFlat = app.modelRenderStyle_ == ModelRenderStyle::Flat;
        const bool drawWireframe = app.modelRenderStyle_ == ModelRenderStyle::Wireframe;
        const bool drawEdges = app.modelRenderStyle_ == ModelRenderStyle::ShadedWithEdges;
        glUniform1i( sceneUniforms_.useLighting, drawWireframe ? 0 : 1 );
        glUniform1i( sceneUniforms_.flatShading, drawFlat ? 1 : 0 );

        if ( drawWireframe )
        {
            glPolygonMode( GL_FRONT_AND_BACK, GL_LINE );
            glDrawElements( GL_TRIANGLES, object.gpu.indexCount, GL_UNSIGNED_INT, nullptr );
            glPolygonMode( GL_FRONT_AND_BACK, GL_FILL );
        }
        else
        {
            glDrawElements( GL_TRIANGLES, object.gpu.indexCount, GL_UNSIGNED_INT, nullptr );
        }

        if ( drawEdges )
        {
            glEnable( GL_POLYGON_OFFSET_LINE );
            glPolygonOffset( -1.0f, -1.0f );
            glPolygonMode( GL_FRONT_AND_BACK, GL_LINE );
            glUniform1i( sceneUniforms_.useLighting, 0 );
            glUniform1i( sceneUniforms_.flatShading, 0 );
            glDrawElements( GL_TRIANGLES, object.gpu.indexCount, GL_UNSIGNED_INT, nullptr );
            glPolygonMode( GL_FRONT_AND_BACK, GL_FILL );
            glDisable( GL_POLYGON_OFFSET_LINE );
            glUniform1i( sceneUniforms_.useLighting, drawWireframe ? 0 : 1 );
            glUniform1i( sceneUniforms_.flatShading, drawFlat ? 1 : 0 );
        }

        glEnable( GL_CULL_FACE );
    }

    template<typename Clock>
    void renderVisibleObject_( MineSceneApp& app,
                               SceneObject& object,
                               const glm::mat4& view,
                               const glm::mat4& viewProj,
                               const glm::vec3& sceneLightPosEye,
                               RenderSceneStats& stats )
    {
        const bool intersectsView = app.objectIntersectsView_( object );
        if ( object.kind == DataKind::TexturedMesh && object.visible && intersectsView )
            collectTexturedMeshStats_( object, stats );

        if ( !object.visible || !intersectsView || !objectHasRenderableGpu_( object ) )
            return;

        const glm::mat4 model = glm::translate( glm::mat4( 1.0f ), object.renderTranslation );
        applyBaseObjectUniforms_( app, object, model );

        if ( object.kind == DataKind::PointCloud )
        {
            drawPointCloudObject_( object );
            return;
        }

        if ( object.kind == DataKind::TexturedMesh )
        {
            drawTexturedMeshObject_<Clock>( app, object, view, viewProj, model, sceneLightPosEye, stats );
            return;
        }

        drawMeshObject_( app, object );
    }

    void renderCornerController( MineSceneApp& app )
    {
        glBindFramebuffer( GL_FRAMEBUFFER, 0 );
        const GLint vpX = GLint( app.controllerRect_.pos.x * app.framebufferScale_.x );
        const GLint vpW = GLint( app.controllerRect_.size.x * app.framebufferScale_.x );
        const GLint vpH = GLint( app.controllerRect_.size.y * app.framebufferScale_.y );
        const GLint vpY = app.framebufferHeight_ - GLint( ( app.controllerRect_.pos.y + app.controllerRect_.size.y ) * app.framebufferScale_.y );

        glViewport( vpX, vpY, vpW, vpH );
        glScissor( vpX, vpY, vpW, vpH );
        glClear( GL_DEPTH_BUFFER_BIT );
        const GLboolean blendWasEnabled = glIsEnabled( GL_BLEND );
        if ( blendWasEnabled )
            glDisable( GL_BLEND );

        const glm::mat4 cubeModel = glm::scale( glm::mat4_cast( glm::conjugate( app.camera_.orientation() ) ), glm::vec3( app.kControllerContentScale_ ) );
        const glm::mat4 view = glm::lookAt( glm::vec3( 0.0f, 0.0f, 4.0f ), glm::vec3( 0.0f ), glm::vec3( 0.0f, 1.0f, 0.0f ) );
        const glm::mat4 projection = glm::ortho(
            app.kControllerProjLeft_,
            app.kControllerProjRight_,
            app.kControllerProjBottom_,
            app.kControllerProjTop_,
            0.1f,
            10.0f );
        const glm::mat4 cubeMvp = projection * view * cubeModel;

        glUseProgram( app.controllerProgram_ );
        glUniformMatrix4fv( controllerUniforms_.mvp, 1, GL_FALSE, &cubeMvp[0][0] );
        for ( int i = 0; i < 3; ++i )
        {
            glActiveTexture( GLenum( GL_TEXTURE0 + i ) );
            glBindTexture( GL_TEXTURE_2D, app.controllerGpu_.textures[i] );
        }
        glUniform1i( controllerUniforms_.tex0, 0 );
        glUniform1i( controllerUniforms_.tex1, 1 );
        glUniform1i( controllerUniforms_.tex2, 2 );
        const glm::vec3 baseColor = glm::vec3( app.controllerCubeBaseColor_() );
        glUniform3fv( controllerUniforms_.baseColor, 1, &baseColor[0] );
        glBindVertexArray( app.controllerGpu_.vao );
        glDisable( GL_CULL_FACE );
        glDrawElements( GL_TRIANGLES, app.controllerGpu_.indexCount, GL_UNSIGNED_INT, nullptr );
        glEnable( GL_CULL_FACE );

        const glm::mat4 auxViewProj = projection * view;
        const glm::mat4 arrowModel = glm::scale( glm::mat4( 1.0f ), glm::vec3( app.kControllerContentScale_ ) );
        glUseProgram( app.sceneProgram_ );
        glUniformMatrix4fv( sceneUniforms_.viewProj, 1, GL_FALSE, &auxViewProj[0][0] );
        glUniformMatrix4fv( sceneUniforms_.view, 1, GL_FALSE, &view[0][0] );
        const glm::vec3 controllerCameraPos( 0.0f, 0.0f, 4.0f );
        glUniform3fv( sceneUniforms_.cameraPos, 1, &controllerCameraPos[0] );
        const glm::vec3 controllerLightPosEye( 0.0f, 0.3f, 0.0f );
        const glm::vec3 controllerBackColor( 0.24f, 0.34f, 0.78f );
        glUniform3fv( sceneUniforms_.lightPosEye, 1, &controllerLightPosEye[0] );
        glUniform3fv( sceneUniforms_.backColor, 1, &controllerBackColor[0] );
        glUniform1f( sceneUniforms_.ambientStrength, 0.10f );
        glUniform1f( sceneUniforms_.specularStrength, 0.5f );
        glUniform1f( sceneUniforms_.specExp, 35.0f );
        glUniform1i( sceneUniforms_.useLighting, 0 );
        glUniform1f( sceneUniforms_.pointSize, 1.0f );
        glUniform1i( sceneUniforms_.selected, 0 );
        glUniform1i( sceneUniforms_.flatShading, 0 );
        glUniform1i( sceneUniforms_.pointColorMode, 0 );
        glUniform1i( sceneUniforms_.roundPoints, 0 );
        const glm::vec3 pointNeutralColor( 1.0f );
        glUniform3fv( sceneUniforms_.pointNeutralColor, 1, &pointNeutralColor[0] );
        glDisable( GL_CULL_FACE );
        glLineWidth( 1.2f );
        if ( app.controllerCubeEdgeGpu_.vao )
        {
            glBindVertexArray( app.controllerCubeEdgeGpu_.vao );
            glUniformMatrix4fv( sceneUniforms_.model, 1, GL_FALSE, &cubeModel[0][0] );
            glDrawElements( GL_LINES, app.controllerCubeEdgeGpu_.indexCount, GL_UNSIGNED_INT, nullptr );
        }
        for ( int i = 0; i < 3; ++i )
        {
            if ( !app.controllerAxisGpus_[i].vao )
                continue;
            glBindVertexArray( app.controllerAxisGpus_[i].vao );
            glUniformMatrix4fv( sceneUniforms_.model, 1, GL_FALSE, &cubeModel[0][0] );
            glDrawElements( GL_TRIANGLES, app.controllerAxisGpus_[i].indexCount, GL_UNSIGNED_INT, nullptr );
        }

        glLineWidth( 1.8f );
        for ( int i = 0; i < 2; ++i )
        {
            if ( app.controllerArrowGpus_[i].vao )
            {
                glBindVertexArray( app.controllerArrowGpus_[i].vao );
                glUniformMatrix4fv( sceneUniforms_.model, 1, GL_FALSE, &arrowModel[0][0] );
                glDrawElements( GL_TRIANGLES, app.controllerArrowGpus_[i].indexCount, GL_UNSIGNED_INT, nullptr );
            }
            if ( app.controllerArrowEdgeGpus_[i].vao )
            {
                glBindVertexArray( app.controllerArrowEdgeGpus_[i].vao );
                glUniformMatrix4fv( sceneUniforms_.model, 1, GL_FALSE, &arrowModel[0][0] );
                glDrawElements( GL_LINES, app.controllerArrowEdgeGpus_[i].indexCount, GL_UNSIGNED_INT, nullptr );
            }
        }

        glEnable( GL_CULL_FACE );
        glEnable( GL_DEPTH_TEST );
        if ( blendWasEnabled )
            glEnable( GL_BLEND );
    }
};

std::unique_ptr<RenderBackend> CreateOpenGLRenderBackend()
{
    return std::make_unique<OpenGLRenderBackend>();
}

} // namespace ms
