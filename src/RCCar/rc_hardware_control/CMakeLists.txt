cmake_minimum_required(VERSION 3.16)
project(rc_hardware_control LANGUAGES CXX)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
  pca9685_hardware_interface
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()


install(
  DIRECTORY launch config description scripts behavior_trees
  DESTINATION share/rc_hardware_control
)

# Pure Python shared by the scripts and the tests (rc_hardware_control/)
ament_python_install_package(${PROJECT_NAME})

# Install Python scripts as executables so `ros2 run` and the launch find them
install(
  PROGRAMS
    scripts/camera_depth.py
    scripts/camera_preview.py
    scripts/cloud_accumulator.py
    scripts/cmd_vel_logger.py
    scripts/depth_vs_l2.py
    scripts/goal_pose_relay.py
    scripts/kill_after.sh
    scripts/l2_imu_leveler.py
    scripts/lio_odometry.py
    scripts/perception_watchdog.py
    scripts/send_goal.py
    scripts/session_bag.py
    scripts/soak_recorder.py
    scripts/test_bicycle.py
    scripts/tracking_recorder.py
    scripts/velocity_mux.py
  DESTINATION lib/rc_hardware_control
)


if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Perception launch interface; needs launch and launch_ros, no hardware.
  ament_add_pytest_test(test_perception_launch test/test_perception_launch.py)
  # Velocity mux selection policy; pure Python.
  ament_add_pytest_test(test_velocity_mux_policy test/test_velocity_mux_policy.py)
  # Every value derived from the xacro's vehicle geometry; pure Python plus PyYAML.
  ament_add_pytest_test(test_vehicle_geometry test/test_vehicle_geometry.py)
  # The car-like behaviour tree: reverse and pause only, three Recoveries.
  ament_add_pytest_test(test_behavior_tree test/test_behavior_tree.py)
  ament_add_pytest_test(test_perception_watchdog_policy test/test_perception_watchdog_policy.py)
  ament_add_pytest_test(test_pose_monitor test/test_pose_monitor.py)
  ament_add_pytest_test(test_supervised_process test/test_supervised_process.py)
  ament_add_pytest_test(test_perception_watchdog_node test/test_perception_watchdog_node.py TIMEOUT 120)
  ament_add_pytest_test(test_goal_relay_policy test/test_goal_relay_policy.py)
  ament_add_pytest_test(test_goal_relay_node test/test_goal_relay_node.py TIMEOUT 240)
  # Preemption against the real bt_navigator.
  ament_add_pytest_test(test_goal_relay_real_nav2 test/test_goal_relay_real_nav2.py TIMEOUT 240)
  ament_add_pytest_test(test_tracking_error test/test_tracking_error.py)
  ament_add_pytest_test(test_tracking_recorder_node test/test_tracking_recorder_node.py TIMEOUT 120)
  ament_add_pytest_test(test_jetson_health test/test_jetson_health.py)
  ament_add_pytest_test(test_camera_preview test/test_camera_preview.py)
  ament_add_pytest_test(test_camera_preview_node test/test_camera_preview_node.py TIMEOUT 120)
  ament_add_pytest_test(test_session_bag_node test/test_session_bag_node.py TIMEOUT 120)
  ament_add_pytest_test(test_full_launch test/test_full_launch.py)
  ament_add_pytest_test(test_ui_launch test/test_ui_launch.py)
  # The L2 bench launch: transport settings, mount TF, unbuilt driver.
  ament_add_pytest_test(test_l2_test_launch test/test_l2_test_launch.py)
  # The L2 recording launch (#54): recorded topics, colour-only camera.
  ament_add_pytest_test(test_l2_record_launch test/test_l2_record_launch.py)
  # Low battery (#64): when to announce it; pure Python.
  ament_add_pytest_test(test_low_battery_policy test/test_low_battery_policy.py)
  # odom -> base_footprint from Point-LIO's IMU pose; pure numpy.
  ament_add_pytest_test(test_lio_odometry test/test_lio_odometry.py)
  # The L2 IMU's startup offset from the floor; pure numpy.
  ament_add_pytest_test(test_imu_leveling test/test_imu_leveling.py)
  ament_add_pytest_test(test_l2_imu_leveler_node test/test_l2_imu_leveler_node.py TIMEOUT 120)
  # The decayed L2 cloud for Vizanti; pure numpy.
  ament_add_pytest_test(test_cloud_accumulator test/test_cloud_accumulator.py)
  # Without motor control: the L2 bring-up under the watchdog, camera, UI, Nav2.
  ament_add_pytest_test(test_sensors_launch test/test_sensors_launch.py)
  ament_add_pytest_test(test_dds_profile test/test_dds_profile.py)
  # Depth from the camera against the L2: the arithmetic, the launch, both nodes.
  ament_add_pytest_test(test_camera_depth test/test_camera_depth.py)
  ament_add_pytest_test(test_camera_depth_nodes test/test_camera_depth_nodes.py TIMEOUT 600)
endif()

## EXPORTS
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
