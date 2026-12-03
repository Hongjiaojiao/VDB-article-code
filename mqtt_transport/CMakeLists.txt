cmake_minimum_required(VERSION 3.16)
project(mqtt_transport LANGUAGES CXX)

find_package(Threads REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

find_path(MOSQUITTO_INCLUDE_DIR mosquitto.h
    HINTS ${MOSQUITTO_ROOT}/usr/include)
find_library(MOSQUITTO_LIBRARY mosquitto
    HINTS ${MOSQUITTO_ROOT}/usr/lib/x86_64-linux-gnu ${MOSQUITTO_ROOT}/usr/lib)
if(NOT MOSQUITTO_INCLUDE_DIR OR NOT MOSQUITTO_LIBRARY)
    message(FATAL_ERROR "libmosquitto development files are required")
endif()

add_library(mqtt_transport_lib src/MqttRpcClient.cpp src/Codec.cpp)
set_target_properties(mqtt_transport_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mqtt_transport_lib PUBLIC
    include ${JSONCPP_INCLUDE_DIRS} ${MOSQUITTO_INCLUDE_DIR})
target_link_libraries(mqtt_transport_lib PUBLIC
    ${MOSQUITTO_LIBRARY} ${JSONCPP_LIBRARIES} OpenSSL::Crypto Threads::Threads)
target_compile_options(mqtt_transport_lib PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)

add_executable(test_mqtt_transport tests/test_mqtt_transport.cpp)
target_compile_options(test_mqtt_transport PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG;-Wall;-Wextra;-Wpedantic>)
target_link_libraries(test_mqtt_transport PRIVATE mqtt_transport_lib)
add_test(NAME test_mqtt_transport COMMAND test_mqtt_transport)
