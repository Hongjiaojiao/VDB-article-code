include(CheckIPOSupported)
include(ExternalProject)
include(GNUInstallDirs)

find_package(OpenGL REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

find_path(LASZIP_INCLUDE_DIR
    NAMES laszip/laszip_api.h
)
find_library(LASZIP_LIBRARY
    NAMES laszip_api laszip
)
if (NOT LASZIP_INCLUDE_DIR OR NOT LASZIP_LIBRARY)
    message(FATAL_ERROR "LASzip development files are required (Ubuntu/Debian: liblaszip-dev)")
endif ()

add_library(LASzip::LASzip UNKNOWN IMPORTED)
set_target_properties(LASzip::LASzip PROPERTIES
    IMPORTED_LOCATION "${LASZIP_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${LASZIP_INCLUDE_DIR}"
)

set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

set(SKIP_INSTALL_ALL ON CACHE BOOL "" FORCE)
set(ZLIB_BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(ZLIB_BUILD_STATIC ON CACHE BOOL "" FORCE)
set(ZLIB_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
add_subdirectory("${CMAKE_SOURCE_DIR}/third_party/zlib" "${CMAKE_BINARY_DIR}/third_party/zlib" EXCLUDE_FROM_ALL)

if (TARGET zlibstatic AND NOT TARGET ZLIB::ZLIB)
    add_library(ZLIB::ZLIB ALIAS zlibstatic)
endif ()

set(PNG_SHARED OFF CACHE BOOL "" FORCE)
set(PNG_STATIC ON CACHE BOOL "" FORCE)
set(PNG_FRAMEWORK OFF CACHE BOOL "" FORCE)
set(PNG_TESTS OFF CACHE BOOL "" FORCE)
set(PNG_TOOLS OFF CACHE BOOL "" FORCE)
set(PNG_LIBCONF_HEADER "${CMAKE_SOURCE_DIR}/third_party/libpng/pnglibconf.h.prebuilt" CACHE FILEPATH "" FORCE)
add_subdirectory("${CMAKE_SOURCE_DIR}/third_party/libpng" "${CMAKE_BINARY_DIR}/third_party/libpng" EXCLUDE_FROM_ALL)

if (TARGET png_static AND NOT TARGET PNG::PNG)
    add_library(PNG::PNG ALIAS png_static)
endif ()

set(MINESCENE_TURBOJPEG_INSTALL_DIR "${CMAKE_BINARY_DIR}/third_party/libjpeg-turbo-install")
set(MINESCENE_TURBOJPEG_BINARY_DIR "${CMAKE_BINARY_DIR}/third_party/libjpeg-turbo-build")
set(MINESCENE_TURBOJPEG_LIBRARY "${MINESCENE_TURBOJPEG_INSTALL_DIR}/lib/${CMAKE_STATIC_LIBRARY_PREFIX}turbojpeg${CMAKE_STATIC_LIBRARY_SUFFIX}")

ExternalProject_Add(minescene_turbojpeg
    SOURCE_DIR "${CMAKE_SOURCE_DIR}/third_party/libjpeg-turbo"
    BINARY_DIR "${MINESCENE_TURBOJPEG_BINARY_DIR}"
    INSTALL_DIR "${MINESCENE_TURBOJPEG_INSTALL_DIR}"
    CMAKE_ARGS
        -DCMAKE_INSTALL_PREFIX=<INSTALL_DIR>
        -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON
        -DENABLE_SHARED=OFF
        -DENABLE_STATIC=ON
        -DWITH_TURBOJPEG=ON
        -DWITH_JPEG8=0
        -DWITH_SIMD=1
        -DREQUIRE_SIMD=0
        -DWITH_TOOLS=0
        -DWITH_TESTS=0
    BUILD_BYPRODUCTS "${MINESCENE_TURBOJPEG_LIBRARY}"
    EXCLUDE_FROM_ALL TRUE
)

add_library(TurboJPEG::TurboJPEG STATIC IMPORTED GLOBAL)
set_target_properties(TurboJPEG::TurboJPEG PROPERTIES
    IMPORTED_LOCATION "${MINESCENE_TURBOJPEG_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_SOURCE_DIR}/third_party/libjpeg-turbo/src"
)
add_dependencies(TurboJPEG::TurboJPEG minescene_turbojpeg)

set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_X11 ON CACHE BOOL "" FORCE)
add_subdirectory("${CMAKE_SOURCE_DIR}/third_party/glfw" "${CMAKE_BINARY_DIR}/third_party/glfw" EXCLUDE_FROM_ALL)

set(MINESCENE_GLFW_TARGET glfw)

set(MINESCENE_DESKTOP_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneApp.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppConfig.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppLifecycle.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppPointCloud.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppRender.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/OpenGLRenderBackend.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppInteraction.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppUi.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppDialogs.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppVdbQuery.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppBackendStatus.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppInitialMap.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppTerrainMesh.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/LocalVdbService.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/MineSceneAppPanels.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/FileDialog.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/DesktopSupport.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SceneGeometryQueries.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/TerrainMeshBuilder.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/OrbitCamera.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/SceneLoaders.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/TerraSceneLoaders.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/ViewportController.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/imgui_backends.cpp
    ${CMAKE_SOURCE_DIR}/third_party/glad/src/gl.c
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_draw.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_tables.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/imgui_widgets.cpp
    ${CMAKE_SOURCE_DIR}/third_party/imgui/misc/cpp/imgui_stdlib.cpp
)

add_executable(MineSceneDesktop ${MINESCENE_DESKTOP_SOURCES})
add_custom_target(ms_desktop DEPENDS MineSceneDesktop)

target_include_directories(MineSceneDesktop PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${JSONCPP_INCLUDE_DIRS}
    ${CMAKE_SOURCE_DIR}/third_party/glad/include
    ${CMAKE_SOURCE_DIR}/third_party/imgui
    ${CMAKE_SOURCE_DIR}/third_party/imgui/backends
    ${CMAKE_SOURCE_DIR}/third_party/imgui/misc/cpp
)

target_include_directories(MineSceneDesktop SYSTEM PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/glm
    ${CMAKE_SOURCE_DIR}/third_party/tinyobjloader
)

target_compile_definitions(MineSceneDesktop PRIVATE
    GLM_ENABLE_EXPERIMENTAL
    IMGUI_IMPL_OPENGL_LOADER_CUSTOM
    MINESCENE_PROJECT_ROOT="${CMAKE_SOURCE_DIR}"
    MINESCENE_HAS_TURBOJPEG=1
)

target_link_libraries(MineSceneDesktop PRIVATE
    OpenGL::GL
    PNG::PNG
    TurboJPEG::TurboJPEG
    LASzip::LASzip
    glfw
    ${JSONCPP_LIBRARIES}
    Threads::Threads
)

add_dependencies(MineSceneDesktop minescene_turbojpeg)

if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(MineSceneDesktop PRIVATE -Wall -Wextra -Wpedantic)
endif ()

check_ipo_supported(RESULT ipo_supported)
if (ipo_supported AND CMAKE_BUILD_TYPE STREQUAL "Release")
    set_property(TARGET MineSceneDesktop PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)
endif ()

set_target_properties(MineSceneDesktop PROPERTIES
    OUTPUT_NAME "ms_desktop"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

install(TARGETS MineSceneDesktop
    RUNTIME DESTINATION bin
    BUNDLE DESTINATION .
)

install(DIRECTORY "${CMAKE_SOURCE_DIR}/resource"
    DESTINATION .
)

install(FILES "${CMAKE_SOURCE_DIR}/README.md"
    DESTINATION .
)
