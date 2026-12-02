cmake_minimum_required(VERSION 3.5)
project(diana_example_controllers)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(CHECK_TIDY "Adds clang-tidy tests" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(diana_msgs REQUIRED)
find_package(diana_semantic_components REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(
        ${PROJECT_NAME}
        SHARED
        src/diana/cartesian_elbow_example_controller.cpp
        src/diana/cartesian_orientation_example_controller.cpp
        src/diana/cartesian_pose_example_controller.cpp
        src/diana/cartesian_velocity_example_controller.cpp
        src/diana/elbow_example_controller.cpp
        src/diana/gravity_compensation_example_controller.cpp
        src/diana/joint_impedance_example_controller.cpp
        src/diana/joint_impedance_with_ik_example_controller.cpp
        src/diana/joint_position_example_controller.cpp
        src/diana/joint_velocity_example_controller.cpp
        src/diana/model_example_controller.cpp
        src/diana/cartesian_impedance_example_controller.cpp
        src/diana/move_to_start_example_controller.cpp
        src/diana_duo/diana_duo_joint_impedance_example_controller.cpp
        src/motion_generator.cpp
)

target_include_directories( ${PROJECT_NAME}
    PUBLIC
        include
)


target_link_libraries(${PROJECT_NAME} Eigen3::Eigen tinyxml2::tinyxml2)

ament_target_dependencies(
        ${PROJECT_NAME}
        controller_interface
        diana_msgs
        diana_semantic_components
        hardware_interface
        geometry_msgs
        sensor_msgs
        std_msgs
        moveit_msgs
        pluginlib
        rclcpp
        rclcpp_lifecycle
        realtime_tools
        std_srvs
)

pluginlib_export_plugin_description_file(
        controller_interface diana_example_controllers.xml)

install(
        TARGETS
        ${PROJECT_NAME}
        RUNTIME DESTINATION bin
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
)

install(
        DIRECTORY include/
        DESTINATION include
)

if(BUILD_TESTING)
    find_package(ament_cmake_clang_format REQUIRED)
    find_package(ament_cmake_copyright REQUIRED)
    find_package(ament_cmake_cppcheck REQUIRED)
    find_package(ament_cmake_flake8 REQUIRED)
    find_package(ament_cmake_lint_cmake REQUIRED)
    find_package(ament_cmake_pep257 REQUIRED)
    find_package(ament_cmake_xmllint REQUIRED)
    find_package(ament_cmake_gmock REQUIRED)
    find_package(controller_manager REQUIRED)
    find_package(diana_hardware REQUIRED)
    find_package(ros2_control_test_assets REQUIRED)

    set(CPP_DIRECTORIES src include)
    ament_clang_format(CONFIG_FILE ../.clang-format ${CPP_DIRECTORIES})
    ament_copyright(src ${CPP_DIRECTORIES} package.xml)
    ament_cppcheck(${CPP_DIRECTORIES})
    ament_lint_cmake(CMakeLists.txt)
    ament_flake8()
    ament_pep257()
    ament_xmllint()
    ament_add_gmock(${PROJECT_NAME}_gravity_test test/test_gravity_compensation_example.cpp)
    target_include_directories(${PROJECT_NAME}_gravity_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_gravity_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_gravity_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_move_to_start_test test/test_move_to_start_example_controller.cpp)
    target_include_directories(${PROJECT_NAME}_move_to_start_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_move_to_start_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_move_to_start_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_load_all_test
        test/test_load_all_example_controllers.cpp)
    target_include_directories(${PROJECT_NAME}_load_all_test PRIVATE include)
    target_link_libraries(${PROJECT_NAME}_load_all_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_load_all_test
        controller_manager
        ros2_control_test_assets
    )

    ament_add_gmock(${PROJECT_NAME}_cartesian_impedance_test
        test/test_cartesian_impedance_example_controller.cpp)
    target_link_libraries(${PROJECT_NAME}_cartesian_impedance_test ${PROJECT_NAME})
    ament_target_dependencies(${PROJECT_NAME}_cartesian_impedance_test
        controller_interface
        hardware_interface
        diana_hardware
        rclcpp
        rclcpp_lifecycle
        realtime_tools
        geometry_msgs
        ros2_control_test_assets)

    if(CHECK_TIDY)
            find_package(ament_cmake_clang_tidy REQUIRED)
            set(ament_cmake_clang_tidy_CONFIG_FILE
                    "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-tidy")
            ament_clang_tidy(${CMAKE_BINARY_DIR} --jobs 6)
            set_tests_properties(clang_tidy PROPERTIES TIMEOUT 600)
    endif()

endif()

ament_export_include_directories(
        include
)
ament_export_libraries(
        ${PROJECT_NAME}
)
ament_export_dependencies(
        controller_interface
        pluginlib
        rclcpp
        rclcpp_lifecycle
        hardware_interface
        diana_semantic_components
        diana_msgs
        moveit_msgs
        geometry_msgs
        sensor_msgs
        std_msgs
        std_srvs
        realtime_tools
        Eigen3
        tinyxml2
)
ament_package()
