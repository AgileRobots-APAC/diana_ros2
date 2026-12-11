cmake_minimum_required(VERSION 3.22)

project(diana_gazebo_bringup NONE)

find_package(ament_cmake REQUIRED)

# Install project launch files and supporting assets
install(
  DIRECTORY
    launch config worlds urdf rviz
  DESTINATION share/${PROJECT_NAME}
)

# Shared runner used by the standalone and MoveIt Gazebo integration tests.
install(FILES test/run_gazebo_test_isolated.py
  DESTINATION share/${PROJECT_NAME}/test)

option(ENABLE_GAZEBO_TESTS "Enable headless Gazebo integration tests" OFF)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  function(add_ros_isolated_launch_test path)
    set(RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/test/run_gazebo_test_isolated.py")
    add_launch_test("${path}" RUNNER "${RUNNER}" ${ARGN})
  endfunction()
  if(ENABLE_GAZEBO_TESTS)
    function(add_diana_gazebo_test target left mode)
      add_ros_isolated_launch_test(test/test_gazebo_launch.py
        TARGET ${target} TIMEOUT 240
        ARGS test_left:=${left} test_mode:=${mode} ${ARGN})
      set_tests_properties(${target} PROPERTIES
        RUN_SERIAL TRUE
        ENVIRONMENT_MODIFICATION
          "ROS_DOMAIN_ID=unset:;DISABLE_ROS_ISOLATION=unset:"
      )
    endfunction()
    foreach(model IN ITEMS diana3 diana7 diana7g2)
      foreach(mode IN ITEMS impedance velocity gravity)
        add_diana_gazebo_test(gazebo_arm_${model}_${mode} ${model} ${mode})
      endforeach()
      foreach(mode IN ITEMS impedance trajectory)
        add_diana_gazebo_test(gazebo_duo_${model}_${mode} ${model} ${mode}
          test_right:=${model})
      endforeach()
    endforeach()
    # Test all ordered mixed-model pairs in both controller modes.
    foreach(left IN ITEMS diana3 diana7 diana7g2)
      foreach(right IN ITEMS diana3 diana7 diana7g2)
        if(NOT left STREQUAL right)
          # Keep the existing impedance test names.
          add_diana_gazebo_test(
            gazebo_duo_${left}_${right}
            ${left}
            impedance
            test_right:=${right}
          )
          add_diana_gazebo_test(
            gazebo_duo_${left}_${right}_trajectory
            ${left}
            trajectory
            test_right:=${right}
          )
        endif()
      endforeach()
    endforeach()
  endif()
endif()

ament_package()
