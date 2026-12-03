cmake_minimum_required(VERSION 3.16)
project(vdb_query LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT TARGET map_update_lib)
    add_subdirectory(
        ${CMAKE_CURRENT_SOURCE_DIR}/../map_update
        ${CMAKE_CURRENT_BINARY_DIR}/map_update)
endif()

find_package(yaml-cpp REQUIRED)

file(GLOB_RECURSE VDB_QUERY_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(vdb_query_lib ${VDB_QUERY_SOURCES})
target_include_directories(vdb_query_lib PUBLIC include)
target_link_libraries(vdb_query_lib PUBLIC map_update_lib yaml-cpp)

add_executable(query_vdb_map tools/query_vdb_map.cpp)
target_link_libraries(query_vdb_map PRIVATE vdb_query_lib)

enable_testing()
foreach(test_name
    test_query_time
    test_range_filters
    test_vehicle_pose_provider
    test_query_planners
    test_binary_ply_writer
    test_query_report_writer
    test_native_point_query_reader
    test_query_end_to_end)
    add_executable(${test_name} tests/${test_name}.cpp)
    target_compile_options(${test_name} PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
    target_link_libraries(${test_name} PRIVATE vdb_query_lib)
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()

add_executable(benchmark_query_optimizations tests/benchmark_query_optimizations.cpp)
target_compile_options(benchmark_query_optimizations PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
target_link_libraries(benchmark_query_optimizations PRIVATE vdb_query_lib)
