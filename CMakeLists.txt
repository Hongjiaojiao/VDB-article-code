cmake_minimum_required(VERSION 3.16)
project(open_pit_map_construct_system LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()

enable_testing()
add_subdirectory(mqtt_transport)
add_subdirectory(initial_vdb_builder)
add_subdirectory(map_update)
add_subdirectory(vdb_query)
add_subdirectory(multi_source_fusion)
add_subdirectory(car_detection)
add_subdirectory(backend_comm_exec)
