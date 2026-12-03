cmake_minimum_required(VERSION 3.16)
project(backend_comm_exec LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

file(GLOB_RECURSE BACKEND_COMM_EXEC_SOURCES CONFIGURE_DEPENDS src/*.cpp)

add_library(backend_comm_exec_lib ${BACKEND_COMM_EXEC_SOURCES})
target_include_directories(backend_comm_exec_lib PUBLIC include ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(backend_comm_exec_lib PUBLIC
    mqtt_transport_lib
    Threads::Threads
    yaml-cpp
    ${JSONCPP_LIBRARIES})

add_executable(backend_server tools/backend_server.cpp)
target_link_libraries(backend_server PRIVATE backend_comm_exec_lib)

enable_testing()
add_executable(test_backend_comm_exec_interfaces tests/test_backend_comm_exec_interfaces.cpp)
target_compile_options(test_backend_comm_exec_interfaces PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
target_link_libraries(test_backend_comm_exec_interfaces PRIVATE backend_comm_exec_lib)
add_test(NAME test_backend_comm_exec_interfaces COMMAND test_backend_comm_exec_interfaces)

add_executable(test_backend_comm_exec_api tests/test_backend_comm_exec_api.cpp)
target_compile_options(test_backend_comm_exec_api PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
target_link_libraries(test_backend_comm_exec_api PRIVATE backend_comm_exec_lib)
add_test(NAME test_backend_comm_exec_api COMMAND test_backend_comm_exec_api)
