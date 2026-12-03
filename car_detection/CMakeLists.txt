cmake_minimum_required(VERSION 3.16)
project(car_detection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

add_library(car_detection_lib
    src/CarTerrainChangeDetector.cpp
    src/ObservedAddPostProcessor.cpp)
target_include_directories(car_detection_lib PUBLIC include)
target_compile_options(car_detection_lib PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)

add_library(car_detection_backend_client src/BackendMapClient.cpp)
target_include_directories(car_detection_backend_client PUBLIC
    include
    ${JSONCPP_INCLUDE_DIRS})
target_link_libraries(car_detection_backend_client PUBLIC
    mqtt_transport_lib
    ${JSONCPP_LIBRARIES}
)
target_compile_options(car_detection_backend_client PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)

add_executable(run_car_backend_cycle tools/run_car_backend_cycle.cpp)
target_link_libraries(run_car_backend_cycle PRIVATE car_detection_backend_client)

find_package(catkin QUIET COMPONENTS
    nav_msgs
    rosbag
    roscpp
    sensor_msgs
    tf2_msgs)

if(catkin_FOUND)
    if(NOT TARGET initial_vdb_builder_lib)
        add_subdirectory(
            ${CMAKE_CURRENT_SOURCE_DIR}/../initial_vdb_builder
            ${CMAKE_CURRENT_BINARY_DIR}/initial_vdb_builder)
    endif()
    find_package(Eigen3 REQUIRED)
    add_executable(run_car_detection_bag tools/run_car_detection_bag.cpp)
    target_include_directories(run_car_detection_bag PRIVATE
        ${catkin_INCLUDE_DIRS}
        ${JSONCPP_INCLUDE_DIRS})
    target_link_libraries(run_car_detection_bag PRIVATE
        car_detection_lib
        car_detection_backend_client
        initial_vdb_builder_lib
        Eigen3::Eigen
        ${catkin_LIBRARIES}
        ${JSONCPP_LIBRARIES})
    target_compile_options(run_car_detection_bag PRIVATE
        $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall;-Wextra;-Wpedantic>)
    add_dependencies(run_car_detection_bag ${catkin_EXPORTED_TARGETS})
else()
    message(STATUS "catkin/ROS bag dependencies not found; run_car_detection_bag will not be built")
endif()

add_executable(test_car_detection tests/test_car_detection.cpp)
target_compile_options(test_car_detection PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-UNDEBUG;-Wall;-Wextra;-Wpedantic>)
target_link_libraries(test_car_detection PRIVATE car_detection_lib)

foreach(test_name
    pseudocode_old_high_new_low_outputs_remove
    observed_add_postprocess_preserves_coordinates
    observed_add_postprocess_rejects_synthetic_or_unsupported
    observed_add_consolidation_keeps_observed_lower_surface
    observed_add_dedupe_matches_float_pcd_coordinates
    observed_add_rejects_upper_layer_and_preserves_actual_points
    observed_add_neighbor_filter_rejects_floating_cell_but_keeps_slope
    observed_add_temporal_anchor_rejects_single_batch_plateau_but_keeps_repeated_slope
    observed_add_protects_direct_single_batch_point_on_stable_slope
    dense_add_observation_cache_does_not_alter_remove_detection
    add_output_uses_current_vehicle_lower_layer_only
    add_output_rejects_floating_high_residue
    add_output_excludes_historical_vehicle_layer_outside_recent_window
    add_settings_do_not_alter_remove_detection
    remove_ratio_uses_old_reference_points_only
    residual_cleanup_recovers_nearby_remove_and_observed_add
    boundary_refine_recovers_sparse_prior_and_observed_add
    neighbor_current_surface_supports_remove_and_observed_add
    observed_enclosed_hole_fill_uses_vehicle_points
    observed_weak_hole_replaces_sparse_prior
    dense_add_cache_does_not_create_additional_weak_hole_remove
    pseudocode_new_high_is_ignored
    vehicle_keyframe_can_be_removed
    pseudocode_removes_prior_and_historical_vehicle_high_layers
    prior_only_output_excludes_historical_vehicle_high_layers
    add_waits_for_export_qualified_remove_support
    add_expands_into_remove_supported_b_only_neighbor_cells
    no_repeated_confirmation_without_new_keyframe
    threshold_crossing_output_only
    loose_output_threshold_keeps_required_confirmations
    final_incomplete_export_requires_force
    runtime_export_interval_update
    invalid_initial_points_are_skipped
    world_point_aligner_applied_to_snapshot_and_remove_output
    map_frame_vehicle_cloud_is_not_double_transformed
    stationary_keyframe_time_fallback)
    add_test(NAME car_detection_${test_name} COMMAND test_car_detection ${test_name})
endforeach()
