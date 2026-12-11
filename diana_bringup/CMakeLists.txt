cmake_minimum_required(VERSION 3.22)

# Suppress CMP0002 warning
option(CHECK_TIDY "Enable clang-tidy checks" OFF)
option(CMAKE_EXPORT_COMPILE_COMMANDS "Enable compile commands export" OFF)

project(diana_bringup)

option(ENABLE_REAL_HARDWARE_TESTS
  "Enable integration tests requiring a real Diana robot"
  OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config launch urdf rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_lint_auto_find_test_dependencies()



  function(add_ros_isolated_launch_test path)
    set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
    if(ARGN)
      add_launch_test("${path}" RUNNER "${RUNNER}" ARGS ${ARGN} TIMEOUT 500)
    else()
      add_launch_test("${path}" RUNNER "${RUNNER}" TIMEOUT 500)
    endif()

    get_filename_component(test_file "${path}" NAME)
    set_tests_properties("test_${test_file}" PROPERTIES
      ENVIRONMENT_MODIFICATION
        "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
    )
  endfunction()

  if(ENABLE_REAL_HARDWARE_TESTS)
    if(NOT ROBOT_IP)
      message(FATAL_ERROR
        "ROBOT_IP must be specified for real hardware tests.")
    endif()
    if(NOT ROBOT_TYPE MATCHES "^(diana3|diana7|diana7g2)$")
      message(FATAL_ERROR
        "ROBOT_TYPE must be diana3, diana7 or diana7g2 for real hardware tests.")
    endif()
    add_ros_isolated_launch_test(
      test/test_hardware_example_controllers.py
      "robot_ip:=${ROBOT_IP}"
      "robot_type:=${ROBOT_TYPE}"
    )
    add_ros_isolated_launch_test(
      test/test_hardware_generic_controller.py
      "robot_ip:=${ROBOT_IP}"
      "robot_type:=${ROBOT_TYPE}"
    )
  endif()
  add_ros_isolated_launch_test(test/test_controller_activation_order.py)
  add_ros_isolated_launch_test(test/test_deactivate_write_hardware.py)
  add_ros_isolated_launch_test(test/test_fake_hardware_controllers.py)
   # Test every ordered pair, including identical and mixed models.
  foreach(left IN ITEMS diana3 diana7 diana7g2)
    foreach(right IN ITEMS diana3 diana7 diana7g2)
      set(target test_fake_hardware_diana_duo_${left}_${right})
      add_launch_test(test/test_fake_hardware_diana_duo.py
        RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
        TARGET ${target}
        TIMEOUT 500
        ARGS
          test_robot_type:=${left}
          test_right_robot_type:=${right}
      )
      set_tests_properties(${target} PROPERTIES
        RUN_SERIAL TRUE
        ENVIRONMENT_MODIFICATION
          "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
      )
    endforeach()
  endforeach()
  add_ros_isolated_launch_test(test/test_teleop_plumbing.py)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_diana_arm_interfaces test/test_diana_arm_interfaces.py)
  ament_add_pytest_test(test_diana_duo_interfaces test/test_diana_duo_interfaces.py)
  ament_add_pytest_test(test_gazebo_wrapper_expansion test/test_gazebo_wrapper_expansion.py)
  ament_add_pytest_test(test_launch_file_parsing test/test_launch_file_parsing.py)

  install(
    DIRECTORY test
    DESTINATION share/${PROJECT_NAME}
  )
endif()

ament_package()
