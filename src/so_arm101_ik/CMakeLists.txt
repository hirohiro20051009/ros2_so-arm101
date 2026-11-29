cmake_minimum_required(VERSION 3.10...3.27)
project(so_arm101_ik)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# The library (follow_calc, follow_machine and the IK modules) is numpy only, with no ROS; only
# vr_follow_node.py (the VR follow node, P6) uses ROS.
ament_python_install_package(${PROJECT_NAME})

# The gripper monitor node (docs/manual/gripper_monitor.md) is installed in the same way.
# The VR follow node, its launch file and parameters (P6; docs/design/p6_plan.md).
install(PROGRAMS scripts/vr_follow DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/gripper_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # A pytest plugin installed in the user site (e.g. anyio in ~/.local) can be incompatible with the
  # system pytest and make "python3 -m pytest" fail; ament_add_pytest_test() then silently skips the
  # test. Do not autoload third-party pytest plugins (at configure time and when the test runs).
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} 1)
  foreach(test_name
          test_constants test_fk_chain test_ik_roundtrip test_ik_roll test_ik_limits
          test_model_check test_moveit_fixture test_ik_model_check_static
          test_diff_mode test_diff_mode_safety
          test_step_runner test_step_loop test_diff_mode_run_static
          test_ik_move test_ik_move_loop test_ik_move_run_static
          test_follow_calc test_follow_machine test_follow_static test_vr_fake_input
          test_gripper_calc)
    ament_add_pytest_test(${test_name} test/${test_name}.py
                          ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  endforeach()
endif()

ament_package()
