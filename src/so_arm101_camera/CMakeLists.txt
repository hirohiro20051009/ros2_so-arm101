cmake_minimum_required(VERSION 3.10...3.27)
project(so_arm101_camera)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Pure Python library (no ROS node is started from it).
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Do not autoload third-party pytest plugins (see so_arm101_ik/CMakeLists.txt).
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} 1)
  ament_add_pytest_test(test_camera_config test/test_camera_config.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_tag_mount test/test_tag_mount.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_tags test/test_tags.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_tag_node test/test_tag_node.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_record test/test_record.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_record_static test/test_record_static.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_camera_record_static test/test_camera_record_static.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_extrinsics test/test_extrinsics.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_camera_extrinsics_tool test/test_camera_extrinsics_tool.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_extrinsics_offsets test/test_extrinsics_offsets.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_joint_offsets test/test_joint_offsets.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_pose_selection test/test_pose_selection.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_t_move test/test_t_move.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_joint_offsets_static test/test_joint_offsets_static.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_auto_session test/test_auto_session.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 TIMEOUT 300)
  ament_add_pytest_test(test_auto_session_static test/test_auto_session_static.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_id1_placement test/test_id1_placement.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 TIMEOUT 120)
  ament_add_pytest_test(test_camera_exposure test/test_camera_exposure.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_last_look test/test_last_look.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(test_route_checks test/test_route_checks.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 TIMEOUT 1500)
  ament_add_pytest_test(test_r_candidates_cameras test/test_r_candidates_cameras.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 TIMEOUT 90)
  ament_add_pytest_test(test_r_drift_joint_tolerance test/test_r_drift_joint_tolerance.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 TIMEOUT 300)
endif()

ament_package()
