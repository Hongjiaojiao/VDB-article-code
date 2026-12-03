cmake_minimum_required(VERSION 3.16)
project(map_update LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT TARGET initial_vdb_builder_lib)
    add_subdirectory(
        ${CMAKE_CURRENT_SOURCE_DIR}/../initial_vdb_builder
        ${CMAKE_CURRENT_BINARY_DIR}/initial_vdb_builder)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

file(GLOB_RECURSE MAP_UPDATE_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(map_update_lib ${MAP_UPDATE_SOURCES})
target_include_directories(map_update_lib PUBLIC include ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(map_update_lib PUBLIC initial_vdb_builder_lib ${JSONCPP_LIBRARIES})

add_executable(update_vdb_map tools/update_vdb_map.cpp)
target_link_libraries(update_vdb_map PRIVATE map_update_lib)

add_executable(inspect_update_result tools/inspect_update_result.cpp)
target_link_libraries(inspect_update_result PRIVATE map_update_lib)

add_executable(validate_voxel_history tools/validate_voxel_history.cpp)
target_link_libraries(validate_voxel_history PRIVATE map_update_lib)

add_executable(validate_map_state tools/validate_map_state.cpp)
target_link_libraries(validate_map_state PRIVATE map_update_lib)

enable_testing()
foreach(test_name
    test_update_voxel_collector
    test_map_extent_validator
    test_tile_update_queue_builder
    test_voxel_history_sorter
    test_voxel_history_validator
    test_tile_state_updater_removed
    test_tile_state_updater_added
    test_same_voxel_removed_added
    test_safe_vdb_overwrite
    test_update_end_to_end
    test_multi_file_update
    test_removed_only_fast_path
    test_point_leaf_replacement_feasibility
    test_report_write_failure_rollback
    test_tiled_update_rollback)
    add_executable(${test_name} tests/${test_name}.cpp)
    target_compile_options(${test_name} PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
    target_link_libraries(${test_name} PRIVATE map_update_lib)
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()
