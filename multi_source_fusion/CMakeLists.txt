cmake_minimum_required(VERSION 3.16)
project(multi_source_fusion LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT TARGET map_update_lib)
    add_subdirectory(
        ${CMAKE_CURRENT_SOURCE_DIR}/../map_update
        ${CMAKE_CURRENT_BINARY_DIR}/map_update)
endif()

find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

add_library(multi_source_fusion_lib
    src/AtomicOutputPublisher.cpp
    src/Config.cpp
    src/FusionEngine.cpp
    src/MultiSourceFusion.cpp
    src/PcdIO.cpp
    src/SourceConfidenceBuilder.cpp)
target_include_directories(multi_source_fusion_lib PUBLIC include ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(multi_source_fusion_lib
    PUBLIC
        map_update_lib
        yaml-cpp
        OpenSSL::Crypto
        ${JSONCPP_LIBRARIES})

add_executable(run_multi_source_fusion tools/run_multi_source_fusion.cpp)
target_link_libraries(run_multi_source_fusion PRIVATE multi_source_fusion_lib)

add_executable(generate_source_confidence_metadata tools/generate_source_confidence_metadata.cpp)
target_link_libraries(generate_source_confidence_metadata PRIVATE multi_source_fusion_lib)

add_executable(test_multi_source_fusion tests/test_multi_source_fusion.cpp)
target_compile_options(test_multi_source_fusion PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG>)
target_link_libraries(test_multi_source_fusion PRIVATE multi_source_fusion_lib)

foreach(test_name
    test_coordinate_contract_hash
    test_pcd_metadata_match
    test_fusion_decision
    test_atomic_output_publisher
    test_report_accounting_validation
    test_time_reference_validation
    test_missing_removed_support_policy
    test_deprecated_absolute_remove_threshold_config_rejected
    test_fusion_thresholds_and_internal_conflict
    test_global_time_alignment_metadata
    test_source_metadata_example_time_math
    test_time_alignment_config_validation)
    add_test(NAME ${test_name} COMMAND test_multi_source_fusion ${test_name})
endforeach()
