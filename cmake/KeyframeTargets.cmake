add_executable(vslam_keyframe_localization src/app/keyframe_vslam.cpp)
target_link_libraries(vslam_keyframe_localization PRIVATE vslam_geometry_viewer vslam_ceres)
set_target_properties(vslam_keyframe_localization PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/extras")

add_library(keyframe_stereo STATIC
  src/local_mapping/local_ba_scheduler.cpp
  include/extras/vslam_keyframe_localization/local_ba_scheduler.h
  src/local_mapping/local_ba_controller.cpp
  include/extras/vslam_keyframe_localization/local_ba_controller.h
  src/local_mapping/keyframe_lifecycle.cpp
  include/extras/vslam_keyframe_localization/keyframe_lifecycle.h
  src/map/long_term_map.cpp
  src/map/long_term_map_runtime.cpp
  include/extras/vslam_keyframe_localization/long_term_map.h
  src/local_mapping/keyframe_neighborhood.cpp
  src/local_mapping/local_ba_neighborhood.cpp
  src/local_mapping/local_bundle_budget.cpp
  include/extras/vslam_keyframe_localization/local_ba_neighborhood.h
  include/extras/vslam_keyframe_localization/local_bundle_budget.h
  src/local_mapping/local_mapping_feedback.cpp
  src/local_mapping/local_projection.cpp
  src/frontend/snapshot_relocalization.cpp
  src/local_mapping/local_map_snapshot.cpp
  src/local_mapping/local_map_selector.cpp
  include/extras/vslam_keyframe_localization/local_map_snapshot.h
  include/extras/vslam_keyframe_localization/tracking_budget.h
  src/local_mapping/keyframe_event_stream.cpp
  include/extras/vslam_keyframe_localization/keyframe_event_stream.h
  src/pipeline/euroc_keyframe_mapping.cpp
  include/extras/vslam_keyframe_localization/euroc_keyframe_mapping.h
  src/pipeline/euroc_pipeline_updates.cpp
  include/extras/vslam_keyframe_localization/euroc_pipeline_updates.h
  src/local_mapping/keyframe_observation_archive.cpp
  src/local_mapping/local_mapping_backend.cpp
  include/extras/vslam_keyframe_localization/local_mapping_backend.h
  src/local_mapping/local_mapping_lifecycle.cpp
  src/local_mapping/local_mapping_observations.cpp
  src/frontend/keyframe_policy.cpp
  include/extras/vslam_keyframe_localization/keyframe_policy.h
  include/extras/vslam_keyframe_localization/local_mapping_types.h
  src/frontend/frame_tracker.cpp
  src/frontend/tracking_result.cpp
  src/camera/observation_noise.cpp
  src/camera/image_geometry.cpp
  src/camera/observation_contract.cpp
  src/camera/camera_projection_cost.cpp
  src/camera/stereo_factor_factory.cpp
  src/local_mapping/landmark_manager.cpp
  src/local_mapping/landmark_quality_report.cpp
  src/local_mapping/landmark_quality_output.cpp
  src/local_mapping/landmark_quality.cpp
  src/frontend/stereo_model_tracking.cpp
  src/io/sha256.cpp
  src/camera/stereo_model_context.cpp
  src/camera/stereo_camera_rig.cpp
  src/camera/camera_model.cpp
  src/camera/pinhole_camera.cpp
  src/camera/fisheye/camera_model.cpp
  src/io/euroc_reader.cpp
  src/io/stereo_image_prefetch.cpp
  src/io/image_input_log.cpp
  src/frontend/stereo_temporal_cycle.cpp
  src/io/raw_stereo_input.cpp
  src/frontend/raw_stereo_frontend.cpp
  src/frontend/exposure_temporal_flow.cpp
  src/frontend/stereo_frontend.cpp
  src/io/map_export.cpp
  src/frontend/feature_parallel.cpp
  src/local_mapping/bundle_solver.cpp
  src/local_mapping/bundle_worker.cpp
  src/frontend/stereo_optimizer.cpp
  src/optimization/stereo_joint.cpp
  src/loop/stereo_loop.cpp
  src/local_mapping/stereo_local_map.cpp
  src/loop/stereo_map_fusion.cpp
  src/loop/aliases.cpp
  src/loop/alias_sparse.cpp
  src/loop/indexed_fusion.cpp
  src/loop/indexed_fusion_observers.cpp
  src/loop/stereo_pose_graph.cpp
  src/loop/stereo_graph_correction.cpp
  src/map/map_coordinates.cpp
  src/map/geometry_correction.cpp
  src/map/geometry_cache.cpp
  src/map/geometry_records.cpp
  src/map/geometry_store.cpp
  src/map/geometry_overlay.cpp
  src/map/prepared_map_write.cpp
  src/map/prepared_map_write_geometry.cpp
  src/map/prepared_map_write_observations.cpp
  src/map/geometry_base_view.cpp
  src/map/geometry_source.cpp
  src/map/geometry_pending_view.cpp
  src/map/geometry_materialization.cpp
  src/frontend/stereo_tracking_adapter.cpp
  src/map/tail_anchor_index.cpp
  src/map/observation_store.cpp
  src/map/observation_overlay.cpp
  src/map/observation_write_state.cpp
  src/map/prepared_observation_write.cpp
  src/map/observation_read_view.cpp
  src/map/canonical_observations.cpp
  src/loop/loop_fusion_matches.cpp
  src/loop/async_loop_worker.cpp
  src/loop/async_loop_correction.cpp
  src/loop/async_loop_graph.cpp
  src/loop/async_loop_backend.cpp
  src/loop/async_loop_session.cpp
  src/loop/async_loop_metrics.cpp
  src/io/stereo_archive.cpp
  src/local_mapping/stereo_anchor.cpp
  src/local_mapping/cross_keyframe_landmarks.cpp
  src/local_mapping/local_mapping_cross_keyframe.cpp
  src/local_mapping/local_landmark_fusion.cpp
  src/local_mapping/local_multiview_refinement.cpp
  src/local_mapping/local_mapping_worker.cpp
  src/local_mapping/local_mapping_messages.cpp
  src/local_mapping/stereo_triangulation.cpp
  src/local_mapping/stereo_keyframe.cpp
  src/local_mapping/stereo_support.cpp
  src/optimization/stereo_photometric.cpp
  src/optimization/stereo_direct.cpp
  src/io/imu_reader.cpp
  src/optimization/imu_preintegration.cpp
  src/optimization/imu_stationary.cpp
  src/optimization/inertial_initializer.cpp
  src/optimization/stereo_inertial.cpp
  src/optimization/inertial_propagation.cpp
  src/frontend/stereo_relocalization.cpp
  src/loop/loop_bow.cpp
  src/loop/loop_place_index.cpp
  src/loop/loop_features.cpp
  src/loop/global_loop_detector.cpp
  src/loop/stereo_loop_geometry.cpp
  src/loop/stereo_loop_geometry_refinement.cpp
  src/pipeline/frontend_telemetry.cpp
  src/io/online_odometry.cpp
  src/pipeline/stereo_run_summary.cpp
  src/pipeline/stereo_pipeline_config.cpp
  src/pipeline/pipeline_diagnostics.cpp
  src/io/trajectory_output.cpp
  src/pipeline/euroc_long_term_pipeline.cpp
  src/loop/final_loop_detection.cpp
  src/loop/final_loop_optimization.cpp
  src/loop/final_loop_refinement.cpp
  src/pipeline/euroc_pipeline_finish.cpp
  src/pipeline/euroc_pipeline.cpp)
target_link_libraries(keyframe_stereo PUBLIC vslam_demo_options vslam_ceres Threads::Threads ${OpenCV_LIBS})
target_include_directories(keyframe_stereo SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})
if(fbow_FOUND AND TARGET fbow::fbow)
  target_link_libraries(keyframe_stereo PRIVATE fbow::fbow)
  target_compile_definitions(keyframe_stereo PRIVATE KEYFRAME_WITH_FBOW=1)
  message(STATUS "FBoW ${fbow_VERSION} enabled for global loop vocabulary support")
else()
  message(STATUS "FBoW not found; global loop vocabulary support is unavailable")
endif()
add_library(keyframe_runtime STATIC
  src/visualization/runtime_resources.cpp
  src/visualization/runtime_data.cpp
  src/visualization/runtime_associations.cpp
  src/visualization/runtime_metrics.cpp
  src/visualization/runtime_controller.cpp
  src/visualization/runtime_feature_view.cpp
  src/visualization/runtime_trajectory_view.cpp
  src/visualization/runtime_metric_plot.cpp
  src/visualization/runtime_metric_bar.cpp
  src/visualization/runtime_loop_view.cpp
  src/visualization/runtime_loop_match_view.cpp
  src/visualization/runtime_window_refresh.cpp
  src/visualization/runtime_window_export.cpp
  src/visualization/runtime_window.cpp)
target_link_libraries(keyframe_runtime PUBLIC keyframe_stereo Qt5::Widgets Threads::Threads)
target_link_libraries(vslam_keyframe_localization PRIVATE keyframe_runtime)
target_sources(vslam_keyframe_localization PRIVATE
  src/app/euroc_cli.cpp)
target_sources(vslam_keyframe_localization PRIVATE
  src/legacy/legacy_initialization.cpp
  src/legacy/legacy_tracking.cpp
  src/legacy/legacy_mapping.cpp
  src/legacy/legacy_bundle.cpp
  src/legacy/legacy_output.cpp
  src/legacy/legacy_geometry.cpp
  src/legacy/legacy_input.cpp
  src/legacy/legacy_viewer.cpp
  src/legacy/legacy_ros.cpp)
