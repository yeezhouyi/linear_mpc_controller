cmake_minimum_required(VERSION 3.16)
project(linear_mpc_controller VERSION 0.3.0 LANGUAGES CXX)

# ROS-free core library.  Buildable standalone (WSL2 or any Linux) with only
# Eigen:  cmake -S . -B build && cmake --build build
# Under ROS2: colcon build --packages-select linear_mpc_controller
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(Eigen3 3.4 REQUIRED NO_MODULE)

# OSQP is optional for the core (model/fallback tests do not need it).
# The realtime solver gate requires OSQP (plan KTD12, frozen in deps.repos).
# OSQP backend uses the 0.6.x classic C API (osqp_setup/osqp_solve/
# info->status_val).  Validated against ros-jazzy-osqp-vendor 0.2.0
# (OSQP 0.6.2); newer 1.x has an incompatible API.  Golden cross-check
# against the Python AdmmQp reference: test/test_qp_golden.cpp.
# The controller node and the realtime solver gate REQUIRE the OSQP
# backend: with it OFF the core links the stub QpSolver, whose solve()
# returns kFailed at 0 iterations on every cycle -- the controller then
# sits in FALLBACK_ACTIVE forever (TB3 smoke, 2026-09-09).  Default ON;
# set OFF only for OSQP-free python-core builds.
option(LINEAR_MPC_WITH_OSQP "Enable OSQP-backed QP solver" ON)
if(LINEAR_MPC_WITH_OSQP)
  # Prefer the ROS vendor package (ros-<distro>-osqp-vendor provides osqp::osqp).
  # If it is absent, an OSQP 0.6.x installed by hand still works as long as its
  # CMake config directory is passed explicitly with -Dosqp_DIR=...
  find_package(osqp QUIET)
  if(NOT osqp_FOUND)
    message(FATAL_ERROR
      "\n"
      "  OSQP was not found, but LINEAR_MPC_WITH_OSQP is ON.\n"
      "  The C++ solver backend needs the OSQP 0.6.x classic C API.\n"
      "\n"
      "  Fix with one of:\n"
      "    A) ROS vendor package (recommended):\n"
      "         sudo apt install ros-$ENV{ROS_DISTRO}-osqp-vendor\n"
      "    B) An existing local OSQP build:\n"
      "         colcon build --packages-select linear_mpc_controller \\\n"
      "           --cmake-args -DCMAKE_BUILD_TYPE=Release \\\n"
      "                        -Dosqp_DIR=/path/to/osqp_install/lib/cmake/osqp\n"
      "    C) OSQP-free core only (controller falls back to a stub solver\n"
      "       that never solves, so this is for model/unit tests only):\n"
      "         -DLINEAR_MPC_WITH_OSQP=OFF\n")
  endif()
  add_definitions(-DLINEAR_MPC_HAVE_OSQP=1)
endif()

add_library(linear_mpc_core
  src/model/differential_drive_model.cpp
  src/mpc/fallback_policy.cpp
  src/mpc/qp_problem.cpp
  src/mpc/linear_mpc.cpp
  src/control/delay_predictor.cpp
  src/control/yaw_dob.cpp
  src/control/terminal_docking.cpp
  src/control/frenet_corridor.cpp
)
# B6B: a static core linked into a SHARED pluginlib needs PIC, otherwise the
# linker fails with "relocation R_X86_64_PC32 ... recompile with -fPIC".
set_target_properties(linear_mpc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(LINEAR_MPC_WITH_OSQP)
  target_sources(linear_mpc_core PRIVATE src/mpc/osqp_solver.cpp)
endif()
target_include_directories(linear_mpc_core PUBLIC include)
target_link_libraries(linear_mpc_core PUBLIC Eigen3::Eigen)
if(LINEAR_MPC_WITH_OSQP)
  target_link_libraries(linear_mpc_core PUBLIC osqp::osqp)
endif()

find_package(Python3 COMPONENTS Interpreter)
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_linear_mpc_core test/test_core.cpp)
  target_link_libraries(test_linear_mpc_core PRIVATE linear_mpc_core)
  add_test(NAME core COMMAND test_linear_mpc_core)
  add_executable(test_projection_gate test/test_projection_gate.cpp)
  add_executable(projection_parity_dump tools/projection_parity_dump.cpp)
  add_test(NAME projection_parity
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/benchmark_tools/scripts/projection_parity.py
      $<TARGET_FILE:projection_parity_dump>)
  target_link_libraries(projection_parity_dump PRIVATE linear_mpc_core)
  add_executable(test_controller_gate test/test_controller_gate.cpp)
  target_link_libraries(test_controller_gate PRIVATE linear_mpc_core)
  add_test(NAME controller_gate COMMAND test_controller_gate)
  add_executable(test_reacquire test/test_reacquire.cpp)
  target_link_libraries(test_reacquire PRIVATE linear_mpc_core)
  add_test(NAME reacquire COMMAND test_reacquire)
  # ---- review-fix gates (2026-09-09) ---------------------------------
  add_executable(test_odom_staleness test/test_odom_staleness.cpp)
  target_link_libraries(test_odom_staleness PRIVATE linear_mpc_core)
  add_test(NAME odom_staleness COMMAND test_odom_staleness)
  add_executable(test_window_end test/test_window_end.cpp)
  target_link_libraries(test_window_end PRIVATE linear_mpc_core)
  add_test(NAME window_end COMMAND test_window_end)
  # ---- P1 review gates (2026-09-09): ROS-free safety seams -------------
  add_executable(test_qp_fail_monitor test/test_qp_fail_monitor.cpp)
  target_link_libraries(test_qp_fail_monitor PRIVATE linear_mpc_core)
  add_test(NAME qp_fail_monitor COMMAND test_qp_fail_monitor)
  add_executable(test_reacquire_command test/test_reacquire_command.cpp)
  target_link_libraries(test_reacquire_command PRIVATE linear_mpc_core)
  add_test(NAME reacquire_command COMMAND test_reacquire_command)
  # Cross-language LTV-window-tail parity (python reference).
  add_executable(window_tail_dump tools/window_tail_dump.cpp)
  target_link_libraries(window_tail_dump PRIVATE linear_mpc_core)
  add_test(NAME window_tail_parity
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_window_tail_parity.py
      $<TARGET_FILE:window_tail_dump>)
  # A5B.4: C++ consumer of the signed-in projection golden (A7.2 #5).
  add_executable(projection_golden_dump tools/projection_golden_dump.cpp)
  target_link_libraries(projection_golden_dump PRIVATE linear_mpc_core)
  add_test(NAME projection_golden
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_projection_golden.py
      $<TARGET_FILE:projection_golden_dump>)
  add_executable(test_projection_search test/test_projection_search.cpp)
  target_link_libraries(test_projection_search PRIVATE linear_mpc_core)
  add_test(NAME projection_search COMMAND test_projection_search)
  target_link_libraries(test_projection_gate PRIVATE linear_mpc_core)
  add_test(NAME projection_gate COMMAND test_projection_gate)
  if(LINEAR_MPC_WITH_OSQP)
    add_executable(test_qp_cycle test/test_qp_cycle.cpp)
    target_link_libraries(test_qp_cycle PRIVATE linear_mpc_core)
    add_test(NAME qp_cycle COMMAND test_qp_cycle)
    add_executable(test_qp_timeout test/test_qp_timeout.cpp)
    target_link_libraries(test_qp_timeout PRIVATE linear_mpc_core)
    add_test(NAME qp_timeout COMMAND test_qp_timeout)
    add_executable(controller_parity_dump tools/controller_parity_dump.cpp)
    target_link_libraries(controller_parity_dump PRIVATE linear_mpc_core)
    add_test(NAME controller_parity
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_controller_parity.py
        $<TARGET_FILE:controller_parity_dump>)
    add_executable(test_qp_golden test/test_qp_golden.cpp)
    target_compile_definitions(test_qp_golden PRIVATE
      GOLDEN_FILE="${CMAKE_CURRENT_SOURCE_DIR}/test/golden_qp_vectors.txt")
    target_link_libraries(test_qp_golden PRIVATE linear_mpc_core)
    add_test(NAME qp_golden COMMAND test_qp_golden)
    # P1-1: A4.2 reacquire behavior through REAL OSQP solves (the probation
    # assertions need a solver that actually returns kSolved).
    add_executable(test_reacquire_behavior test/test_reacquire_behavior.cpp)
    target_link_libraries(test_reacquire_behavior PRIVATE linear_mpc_core)
    add_test(NAME reacquire_behavior COMMAND test_reacquire_behavior)
    add_executable(test_frenet_corridor test/test_frenet_corridor.cpp)
    target_link_libraries(test_frenet_corridor PRIVATE linear_mpc_core)
    add_test(NAME frenet_corridor COMMAND test_frenet_corridor)
    add_executable(v2_ablation_sim tools/v2_ablation_sim.cpp)
    target_link_libraries(v2_ablation_sim PRIVATE linear_mpc_core)
  endif()
  add_executable(test_firmware_v2 firmware/leap_e8_v2/tests/test_firmware_v2.cpp)
  target_include_directories(test_firmware_v2 PRIVATE firmware/leap_e8_v2/include)
  add_test(NAME firmware_v2_math COMMAND test_firmware_v2)

  add_executable(test_v2_control_modules test/test_v2_control_modules.cpp)
  target_link_libraries(test_v2_control_modules PRIVATE linear_mpc_core)
  add_test(NAME v2_control_modules COMMAND test_v2_control_modules)
endif()

# ---- ROS2 nodes (only under colcon/ament) ----
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_lifecycle REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)

  add_executable(linear_mpc_node ros2/linear_mpc_node.cpp ros2/trajectory_adapter.cpp)
  target_include_directories(linear_mpc_node PRIVATE include ros2)
  ament_target_dependencies(linear_mpc_node rclcpp rclcpp_lifecycle std_msgs nav_msgs geometry_msgs)
  target_link_libraries(linear_mpc_node linear_mpc_core)
  install(TARGETS linear_mpc_node DESTINATION lib/${PROJECT_NAME})

  # Day 4-5 cross-language parity: C++ completion vs python reference guard.
  add_executable(adapter_speed_dump tools/adapter_speed_dump.cpp ros2/trajectory_adapter.cpp)
  target_include_directories(adapter_speed_dump PRIVATE include ros2)
  ament_target_dependencies(adapter_speed_dump rclcpp nav_msgs geometry_msgs)
  target_link_libraries(adapter_speed_dump linear_mpc_core)
  if(BUILD_TESTING)
    add_test(NAME adapter_speed_parity
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_adapter_parity.py
        $<TARGET_FILE:adapter_speed_dump>)
  endif()

  add_executable(velocity_arbiter_node ros2/velocity_arbiter.cpp)
  target_include_directories(velocity_arbiter_node PRIVATE include ros2)
  ament_target_dependencies(velocity_arbiter_node rclcpp geometry_msgs)
  install(TARGETS velocity_arbiter_node DESTINATION lib/${PROJECT_NAME})

  add_executable(imu_bias_node ros2/imu_bias_node.cpp)
  ament_target_dependencies(imu_bias_node rclcpp sensor_msgs)
  install(TARGETS imu_bias_node DESTINATION lib/${PROJECT_NAME})

  add_executable(safety_mux_node ros2/safety_mux_node.cpp)
  ament_target_dependencies(safety_mux_node rclcpp geometry_msgs nav_msgs sensor_msgs)
  install(TARGETS safety_mux_node DESTINATION lib/${PROJECT_NAME})

  # ---- B6B: Nav2 controller_server plugin -----------------------------
  find_package(nav2_core REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(nav2_util REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(nav2_costmap_2d REQUIRED)
  find_package(nav_msgs REQUIRED)

  add_library(linear_mpc_nav2_controller SHARED
    ros2/nav2_mpc_controller.cpp
    ros2/trajectory_adapter.cpp)
  target_include_directories(linear_mpc_nav2_controller PRIVATE include ros2)
  target_link_libraries(linear_mpc_nav2_controller linear_mpc_core)
  ament_target_dependencies(linear_mpc_nav2_controller
    rclcpp nav2_core nav2_util nav2_costmap_2d pluginlib tf2_ros geometry_msgs nav_msgs visualization_msgs)
  pluginlib_export_plugin_description_file(nav2_core linear_mpc_nav2_controller.xml)
  install(TARGETS linear_mpc_nav2_controller
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)

  find_package(ament_cmake_python QUIET)
  if(ament_cmake_python_FOUND)
    install(PROGRAMS ros2/trajectory_server.py
      DESTINATION lib/${PROJECT_NAME})
    ament_python_install_package(mpc_core)
    ament_python_install_package(trajectory_tools)
  endif()

  install(DIRECTORY launch config worlds maps
    DESTINATION share/${PROJECT_NAME})
  ament_package()
endif()
