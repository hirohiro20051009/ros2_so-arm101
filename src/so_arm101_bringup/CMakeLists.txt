cmake_minimum_required(VERSION 3.10...3.27)
project(so_arm101_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in further dependencies
# manually. find_package(<dependency> REQUIRED)

# Install other directories
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}
        # FILES_MATCHING PATTERN "*.launch.py"
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # the following line skips the linter which checks for copyrights comment the
  # line when a copyright and license is added to all source files
  # set(ament_cmake_copyright_FOUND TRUE) the following line skips cpplint (only
  # works in a git repo) comment the line when this package is in a git repo and
  # when a copyright and license is added to all source files
  # set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # flake8 and pep257 for the Python in <repo>/scripts (outside this package, so ament_lint_auto
  # does not see it). copyright is not added. ament_flake8() / ament_pep257() are defined through
  # ament_lint_common (test_depend), which find_package()s ament_cmake_flake8 / ament_cmake_pep257.
  get_filename_component(SO_ARM101_SCRIPTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts" ABSOLUTE)
  if(EXISTS "${SO_ARM101_SCRIPTS_DIR}")
    ament_flake8(TESTNAME flake8_scripts "${SO_ARM101_SCRIPTS_DIR}")
    ament_pep257(TESTNAME pep257_scripts "${SO_ARM101_SCRIPTS_DIR}")
  else()
    message(WARNING "so_arm101_bringup: ${SO_ARM101_SCRIPTS_DIR} not found; "
                    "flake8_scripts and pep257_scripts are not added")
  endif()

  # check of undeclared launch arguments (no node is started).
  # A pytest plugin installed in the user site (e.g. anyio in ~/.local) can be incompatible with the
  # system pytest and make "python3 -m pytest" fail; ament_add_pytest_test() then silently skips the
  # test. Do not autoload third-party pytest plugins (at configure time and when the test runs).
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} 1)
  ament_add_pytest_test(test_launch_arg_check test/test_launch_arg_check.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)

  # judgments of scripts/so_arm101_preflight.py (fake inputs; reads no device, writes no file)
  ament_add_pytest_test(test_preflight test/test_preflight.py
                        ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
endif()

ament_package()
