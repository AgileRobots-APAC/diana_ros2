cmake_minimum_required(VERSION 3.22)

# Suppress CMP0002 warning
option(CHECK_TIDY "Enable clang-tidy checks" OFF)
option(CMAKE_EXPORT_COMPILE_COMMANDS "Enable compile commands export" OFF)

project(diana_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/wait_for_gazebo_planning_scene.py
  scripts/wait_for_gazebo_duo_planning_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

option(ENABLE_GAZEBO_TESTS "Enable headless Gazebo integration tests" OFF)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_moveit_launch_logic
    test/test_moveit_launch_logic.py
  )

  # Run the launch test under an isolated ROS_DOMAIN_ID so its move_group,
  # controller_manager and topic graph cannot collide with other packages'
  # ROS graph integration tests running in parallel.
  function(add_ros_isolated_launch_test path)
    set(RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
    add_launch_test("${path}" RUNNER "${RUNNER}" ${ARGN})

    set_tests_properties(moveit_${case}_${model} PROPERTIES
      ENVIRONMENT_MODIFICATION
        "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
    )
  endfunction()

  if(ENABLE_GAZEBO_TESTS)
    find_package(diana_gazebo_bringup REQUIRED)
    get_filename_component(GAZEBO_TEST_RUNNER
      "${diana_gazebo_bringup_DIR}/../test/run_gazebo_test_isolated.py" ABSOLUTE)
    if(NOT EXISTS "${GAZEBO_TEST_RUNNER}")
      message(FATAL_ERROR "Missing Gazebo integration test runner: ${GAZEBO_TEST_RUNNER}")
    endif()
  endif()

  foreach(model IN ITEMS diana3 diana7 diana7g2)
    foreach(case IN ITEMS arm_fake duo_fake)
      add_ros_isolated_launch_test(test/test_moveit_integration.py
        TARGET moveit_${case}_${model} TIMEOUT 300
        ARGS test_model:=${model} test_case:=${case})
    endforeach()
    if(ENABLE_GAZEBO_TESTS)
      foreach(case IN ITEMS arm_gazebo duo_gazebo)
        set(target moveit_${case}_${model})
        add_launch_test(test/test_moveit_integration.py
          RUNNER "${GAZEBO_TEST_RUNNER}"
          TARGET ${target} TIMEOUT 480
          ARGS test_model:=${model} test_case:=${case})
        set_tests_properties(${target} PROPERTIES
          RUN_SERIAL TRUE
          ENVIRONMENT_MODIFICATION
            "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
        )
      endforeach()
    endif()
  endforeach()

  # Cover all six ordered mixed-model Duo combinations.
  foreach(left_model IN ITEMS diana3 diana7 diana7g2)
    foreach(right_model IN ITEMS diana3 diana7 diana7g2)
      if("${left_model}" STREQUAL "${right_model}")
        continue()
      endif()

      set(target moveit_duo_fake_${left_model}_${right_model})
      add_launch_test(test/test_moveit_integration.py
        RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py"
        TARGET ${target} TIMEOUT 420
        ARGS
          test_model:=${left_model}
          test_right_model:=${right_model}
          test_case:=duo_fake)
      set_tests_properties(${target} PROPERTIES
        ENVIRONMENT_MODIFICATION
          "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
      )

      if(ENABLE_GAZEBO_TESTS)
        set(target moveit_duo_gazebo_${left_model}_${right_model})
        add_launch_test(test/test_moveit_integration.py
          RUNNER "${GAZEBO_TEST_RUNNER}"
          TARGET ${target} TIMEOUT 480
          ARGS
            test_model:=${left_model}
            test_right_model:=${right_model}
            test_case:=duo_gazebo)
        set_tests_properties(${target} PROPERTIES
          RUN_SERIAL TRUE
          ENVIRONMENT_MODIFICATION
            "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
        )
      endif()
    endforeach()
  endforeach()
  
endif()

ament_package()
