cmake_minimum_required(VERSION 3.8)
project(ridgeback_autonomy)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_get_python_install_dir(python_install_dir)

install(DIRECTORY
  ridgeback_autonomy/
  DESTINATION ${python_install_dir}/${PROJECT_NAME}
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)





install(PROGRAMS
  ridgeback_autonomy/mission/depth_obstacle_filter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME depth_obstacle_filter
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_distance_benchmark_runner_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_distance_benchmark_runner
)


install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_benchmark_sweep.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_benchmark_sweep
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_offline_replay_benchmark.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_offline_replay_benchmark
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_replay_describe.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_replay_describe
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_hardware_bag_validation.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_hardware_bag_validation
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_replay_materialize_masks.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_replay_materialize_masks
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/target_replay_benchmark.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_replay_benchmark
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/scene_audit_cli.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scene_audit
)

install(PROGRAMS
  ridgeback_autonomy/benchmarking/configurator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME target_benchmark_configurator
)

install(PROGRAMS
  ridgeback_autonomy/frontier_explorer/frontier_explorer_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME frontier_explorer_node.py
)

install(PROGRAMS
  ridgeback_autonomy/mission/mission_manager_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mission_manager_node.py
)

install(PROGRAMS
  ridgeback_autonomy/mission/stationary_mission_guard_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME stationary_mission_guard
)

install(PROGRAMS
  ridgeback_autonomy/mission/simulation_startup.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME parking_simulation_startup
)

install(PROGRAMS
  ridgeback_autonomy/diagnostics/velocity_overlay_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME velocity_overlay_node
)

install(PROGRAMS
  ridgeback_autonomy/common/launch_wait.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME launch_wait
)

install(PROGRAMS
  ridgeback_autonomy/common/scan_merger_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scan_merger_node
)

install(PROGRAMS
  ridgeback_autonomy/diagnostics/hud_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME hud_node
)

install(PROGRAMS
  ridgeback_autonomy/diagnostics/coverage_overlay_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME coverage_overlay_node
)

install(PROGRAMS
  ridgeback_autonomy/diagnostics/localization_overlay_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME localization_overlay_node
)

install(DIRECTORY
  launch
  config
  sim
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY
  ridgeback_autonomy/benchmarking/configurator_assets
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_pytest_test(test_doc_links test/test_doc_links.py)

  ament_add_pytest_test(test_camera_description test/test_camera_description.py)
  ament_add_pytest_test(test_lidar_description test/test_lidar_description.py)
  ament_add_pytest_test(test_camera_profiles test/test_camera_profiles.py)
  ament_add_pytest_test(test_isaac_camera_spec test/test_isaac_camera_spec.py)
  ament_add_pytest_test(test_isaac_6_1_migration test/test_isaac_6_1_migration.py)
  ament_add_pytest_test(test_isaac_world_geometry test/test_isaac_world_geometry.py)
  ament_add_pytest_test(test_isaac_collider_validation test/test_isaac_collider_validation.py)
  ament_add_pytest_test(test_nav2_footprint test/test_nav2_footprint.py)
  ament_add_pytest_test(test_parking_geometry test/test_parking_geometry.py)
  ament_add_pytest_test(test_parking_simulation_startup test/test_parking_simulation_startup.py)
  ament_add_pytest_test(test_parking_planner test/test_parking_planner.py)
  # The one-degree donut-ray cases take about 80 s, beyond ament's 60 s default.
  set_tests_properties(test_parking_planner PROPERTIES TIMEOUT 300)
  ament_add_pytest_test(test_parking_clearance test/test_parking_clearance.py)
  ament_add_pytest_test(test_parking_legend test/test_parking_legend.py)
  ament_add_pytest_test(test_mission_state_diagram test/test_mission_state_diagram.py)
  ament_add_pytest_test(test_parking_feasibility test/test_parking_feasibility.py)
  ament_add_pytest_test(test_parking_execution test/test_parking_execution.py)
  ament_add_pytest_test(test_parking_safety test/test_parking_safety.py)
  ament_add_pytest_test(test_parking_stage_paths test/test_parking_stage_paths.py)
  ament_add_pytest_test(test_parking_mission_navigation test/test_parking_mission_navigation.py)
  ament_add_pytest_test(test_g1_exploration test/test_g1_exploration.py)
  ament_add_pytest_test(test_target_detection_adapter test/test_target_detection_adapter.py)
  ament_add_pytest_test(test_target_localization_adapter test/test_target_localization_adapter.py)
  ament_add_pytest_test(test_target_orientation test/test_target_orientation.py)
  ament_add_pytest_test(test_g1_position_check test/test_g1_position_check.py)
  ament_add_pytest_test(test_g1_reobservation test/test_g1_reobservation.py)
  ament_add_pytest_test(test_parking_departure test/test_parking_departure.py)
  ament_add_pytest_test(test_parking_timeout_recovery test/test_parking_timeout_recovery.py)
  ament_add_pytest_test(test_motion_evidence_diagnostics test/test_motion_evidence_diagnostics.py)
  ament_add_pytest_test(test_mission_phase_clock test/test_mission_phase_clock.py)
  ament_add_pytest_test(test_lidar_freshness_race test/test_lidar_freshness_race.py)
  ament_add_pytest_test(test_route_check_cache test/test_route_check_cache.py)
  ament_add_pytest_test(test_camera_coverage test/test_camera_coverage.py)
  ament_add_pytest_test(test_camera_observation test/test_camera_observation.py)
  ament_add_pytest_test(test_search_completion test/test_search_completion.py)
  ament_add_pytest_test(test_failed_parking_returns test/test_failed_parking_returns.py)
  ament_add_pytest_test(test_relocalization test/test_relocalization.py)
  ament_add_pytest_test(test_narrow_passage test/test_narrow_passage.py)
  ament_add_pytest_test(test_passage_navigation test/test_passage_navigation.py)
  ament_add_pytest_test(test_overhead_obstacles test/test_overhead_obstacles.py)
  ament_add_pytest_test(test_mission_passages test/test_mission_passages.py)
  ament_add_pytest_test(test_localization_service test/test_localization_service.py)
  ament_add_pytest_test(test_perception_environment test/test_perception_environment.py)
  ament_add_pytest_test(test_cleanup_ownership test/test_cleanup_ownership.py)
  ament_add_pytest_test(test_boot_clock_step test/test_boot_clock_step.py)
  ament_add_pytest_test(test_camera_lidar_overlay test/test_camera_lidar_overlay.py)
  ament_add_pytest_test(test_nav2_odometry test/test_nav2_odometry.py)
  ament_add_pytest_test(test_lidar_qualification_contract test/test_lidar_qualification_contract.py)
  ament_add_pytest_test(test_camera_inputs test/test_camera_inputs.py)
  ament_add_pytest_test(test_coverage_utils test/test_coverage_utils.py)
  ament_add_pytest_test(test_artifacts test/test_artifacts.py)
  ament_add_pytest_test(test_git_hooks test/test_git_hooks.py)
  ament_add_pytest_test(test_depth_common test/test_depth_common.py)
  ament_add_pytest_test(test_depth_sources test/test_depth_sources.py)
  ament_add_pytest_test(test_detection test/test_detection.py)
  ament_add_pytest_test(test_detector_node test/test_detector_node.py)
  ament_add_pytest_test(test_frontier_explorer test/test_frontier_explorer.py)
  ament_add_pytest_test(test_mission_handoff test/test_mission_handoff.py)
  ament_add_pytest_test(test_mission_manager test/test_mission_manager.py)
  ament_add_pytest_test(test_image_utils test/test_image_utils.py)
  ament_add_pytest_test(test_imports test/test_imports.py)
  ament_add_pytest_test(test_package_split test/test_package_split.py)
  ament_add_pytest_test(test_intel_thor_tools test/test_intel_thor_tools.py)
  ament_add_pytest_test(test_camera_service test/test_camera_service.py)
  ament_add_pytest_test(test_camera_contract_check test/test_camera_contract_check.py)
  ament_add_pytest_test(test_time_sync test/test_time_sync.py)
  ament_add_pytest_test(test_ptp_sync test/test_ptp_sync.py)
  ament_add_pytest_test(test_host_performance test/test_host_performance.py)
  ament_add_pytest_test(test_check_perception_env test/test_check_perception_env.py)
  ament_add_pytest_test(test_record_localization_run test/test_record_localization_run.py)
  ament_add_pytest_test(test_thor_lan_route test/test_thor_lan_route.py)
  ament_add_pytest_test(test_latency_clock test/test_latency_clock.py)
  ament_add_pytest_test(test_sensor_latency_run test/test_sensor_latency_run.py)
  ament_add_pytest_test(test_thor_decoder test/test_thor_decoder.py)
  ament_add_pytest_test(test_localization_health test/test_localization_health.py)
  ament_add_pytest_test(test_deployment_launch test/test_deployment_launch.py)
  ament_add_pytest_test(test_intrinsics test/test_intrinsics.py)
  ament_add_pytest_test(test_isolation_2d test/test_isolation_2d.py)
  ament_add_pytest_test(test_isolation_3d test/test_isolation_3d.py)
  ament_add_pytest_test(test_mask test/test_mask.py)
  ament_add_pytest_test(test_mask_region test/test_mask_region.py)
  ament_add_pytest_test(test_mask_region_allocation test/test_mask_region_allocation.py)
  ament_add_pytest_test(test_mask_region_parity test/test_mask_region_parity.py)
  ament_add_pytest_test(test_mask_measurement_node test/test_mask_measurement_node.py)
  ament_add_pytest_test(test_overlay_node test/test_overlay_node.py)
  ament_add_pytest_test(test_rviz_layouts test/test_rviz_layouts.py)
  ament_add_pytest_test(test_shared_defaults test/test_shared_defaults.py)
  ament_add_pytest_test(test_tf_utils test/test_tf_utils.py)
  ament_add_pytest_test(test_miss_reason test/test_miss_reason.py)
  ament_add_pytest_test(test_launch_layout test/test_launch_layout.py)
  ament_add_pytest_test(test_single_run test/test_single_run.py)
  ament_add_pytest_test(test_markers test/test_markers.py)
  ament_add_pytest_test(test_messages test/test_messages.py)
  ament_add_pytest_test(test_interface_serialization test/test_interface_serialization.py)
  ament_add_pytest_test(test_projective_ranging test/test_projective_ranging.py)
  ament_add_pytest_test(test_rendering test/test_rendering.py)
  ament_add_pytest_test(test_robot_config test/test_robot_config.py)
  ament_add_pytest_test(test_segmentation test/test_segmentation.py)
  ament_add_pytest_test(test_status_attribution test/test_status_attribution.py)
  ament_add_pytest_test(test_euclidean_reconstruction test/test_euclidean_reconstruction.py)
  ament_add_pytest_test(test_polar_profiling test/test_polar_profiling.py)
  ament_add_pytest_test(test_pointcloud_ranging test/test_pointcloud_ranging.py)
  ament_add_pytest_test(test_vehicle_frame test/test_vehicle_frame.py)
  ament_add_pytest_test(test_benchmark_runner test/test_benchmark_runner.py)
  ament_add_pytest_test(test_benchmark_scene_control test/test_benchmark_scene_control.py)
  ament_add_pytest_test(test_benchmark_backends test/test_benchmark_backends.py)
  ament_add_pytest_test(test_scene_control test/test_scene_control.py)
  ament_add_pytest_test(test_asset_catalog test/test_asset_catalog.py)
  ament_add_pytest_test(test_benchmark_background test/test_benchmark_background.py)
  ament_add_pytest_test(test_background_session test/test_background_session.py)
  ament_add_pytest_test(test_scene_state test/test_scene_state.py)
  ament_add_pytest_test(test_sdf2usd_parse test/test_sdf2usd_parse.py)
  ament_add_pytest_test(test_scenarios test/test_scenarios.py)
  ament_add_pytest_test(test_scene_audit test/test_scene_audit.py)
  ament_add_pytest_test(test_association test/test_association.py)
  ament_add_pytest_test(test_scoring test/test_scoring.py)
  ament_add_pytest_test(test_report test/test_report.py)
  ament_add_pytest_test(test_target_visualization test/test_target_visualization.py)
  ament_add_pytest_test(test_recording test/test_recording.py)
  ament_add_pytest_test(test_replay test/test_replay.py)
  ament_add_pytest_test(test_layered_replay test/test_layered_replay.py)
  ament_add_pytest_test(test_hardware_bag_validation test/test_hardware_bag_validation.py)
  ament_add_pytest_test(test_lidar_scan_assembler test/test_lidar_scan_assembler.py)
  ament_add_pytest_test(test_benchmark_configurator test/test_benchmark_configurator.py)
  ament_add_pytest_test(test_sweep test/test_sweep.py)
  ament_add_pytest_test(test_sweep_report test/test_sweep_report.py)
  ament_add_pytest_test(test_hud_node test/test_hud_node.py)
  ament_add_pytest_test(test_node_shutdown test/test_node_shutdown.py)
  ament_add_pytest_test(test_overlay_shutdown test/test_overlay_shutdown.py)
  ament_add_pytest_test(test_ros_signals test/test_ros_signals.py)
  ament_add_pytest_test(test_scene_rollback_signals test/test_scene_rollback_signals.py)
  ament_add_pytest_test(test_localization_node_shutdown test/test_localization_node_shutdown.py)
  ament_add_pytest_test(test_check_dependencies test/test_check_dependencies.py)
  # 2026-12-10 development corrections (C1, C2-C7, C11-C14, elevated-obstacle source)
  ament_add_pytest_test(test_front_offset_contract test/test_front_offset_contract.py)
  ament_add_pytest_test(test_parking_direction_ranking test/test_parking_direction_ranking.py)
  ament_add_pytest_test(test_dev_corrections test/test_dev_corrections.py)
  ament_add_pytest_test(test_depth_obstacle_filter test/test_depth_obstacle_filter.py)
  ament_add_pytest_test(test_validation_stage test/test_validation_stage.py)
  ament_add_pytest_test(test_post_meeting test/test_post_meeting.py)
endif()

install(PROGRAMS ridgeback_autonomy/diagnostics/localization_status_node.py
  DESTINATION lib/${PROJECT_NAME} RENAME localization_status)
ament_package()
