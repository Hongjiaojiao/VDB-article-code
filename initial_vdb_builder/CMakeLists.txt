cmake_minimum_required(VERSION 3.16)
project(initial_vdb_builder LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenVDB QUIET)
find_package(TBB REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PDAL QUIET CONFIG)
find_package(PkgConfig QUIET)

if(NOT OpenVDB_FOUND)
    find_path(OPENVDB_INCLUDE_DIR openvdb/openvdb.h PATHS /usr/include /usr/local/include)
    find_library(OPENVDB_LIBRARY openvdb PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib)
    if(NOT OPENVDB_INCLUDE_DIR OR NOT OPENVDB_LIBRARY)
        message(FATAL_ERROR "OpenVDB headers/library not found")
    endif()
    add_library(OpenVDB::openvdb UNKNOWN IMPORTED)
    set_target_properties(OpenVDB::openvdb PROPERTIES
        IMPORTED_LOCATION "${OPENVDB_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${OPENVDB_INCLUDE_DIR}")
    message(STATUS "OpenVDB found by fallback: ${OPENVDB_LIBRARY}")
endif()

if(NOT PDAL_FOUND AND PkgConfig_FOUND)
    pkg_check_modules(PDAL QUIET pdal)
endif()

if(NOT PDAL_FOUND)
    find_path(PDAL_INCLUDE_DIRS pdal/PointTable.hpp PATHS /usr/include /usr/local/include)
    find_library(PDAL_BASE_LIBRARY pdal_base PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib)
    find_library(PDAL_UTIL_LIBRARY pdal_util PATHS /usr/lib /usr/lib/x86_64-linux-gnu /usr/local/lib)
    if(PDAL_INCLUDE_DIRS AND PDAL_BASE_LIBRARY)
        set(PDAL_FOUND TRUE)
        set(PDAL_LIBRARIES "${PDAL_BASE_LIBRARY}")
        if(PDAL_UTIL_LIBRARY)
            list(APPEND PDAL_LIBRARIES "${PDAL_UTIL_LIBRARY}")
        endif()
        message(STATUS "PDAL found by fallback: ${PDAL_LIBRARIES}")
    endif()
endif()

file(GLOB_RECURSE INITIAL_VDB_BUILDER_SOURCES CONFIGURE_DEPENDS src/*.cpp)

add_library(initial_vdb_builder_lib ${INITIAL_VDB_BUILDER_SOURCES})
target_include_directories(initial_vdb_builder_lib PUBLIC include)
target_link_libraries(initial_vdb_builder_lib
    PUBLIC
        OpenVDB::openvdb
        TBB::tbb
        yaml-cpp
)

if(PDAL_FOUND)
    target_compile_definitions(initial_vdb_builder_lib PUBLIC INITIAL_VDB_BUILDER_WITH_PDAL)
    target_link_libraries(initial_vdb_builder_lib PUBLIC ${PDAL_LIBRARIES})
    target_include_directories(initial_vdb_builder_lib PUBLIC ${PDAL_INCLUDE_DIRS})
    message(STATUS "PDAL found: point cloud readers enabled")
else()
    message(WARNING "PDAL not found: readers will report a clear runtime error")
endif()

add_executable(build_initial_vdb tools/build_initial_vdb.cpp)
target_link_libraries(build_initial_vdb PRIVATE initial_vdb_builder_lib)

add_executable(inspect_vdb tools/inspect_vdb.cpp)
target_link_libraries(inspect_vdb PRIVATE initial_vdb_builder_lib)

add_executable(validate_initial_vdb tools/validate_initial_vdb.cpp)
target_link_libraries(validate_initial_vdb PRIVATE initial_vdb_builder_lib)

enable_testing()
foreach(test_name
    test_coordinate_transform
    test_tile_partitioner_2d
    test_config_loader
    test_vdb_inspector
    test_initial_build_failure_sidecars)
    add_executable(${test_name} tests/${test_name}.cpp)
    target_compile_options(${test_name} PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
    target_link_libraries(${test_name} PRIVATE initial_vdb_builder_lib)
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()
