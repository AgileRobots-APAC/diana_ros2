cmake_minimum_required(VERSION 3.5)
project(diana_hardware)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(CHECK_TIDY "Adds clang-tidy tests" OFF)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(diana_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Diana 1.0.0 REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(tinyxml2 REQUIRED)

add_library(diana_hardware SHARED
        src/diana_action_server.cpp
        src/diana_executor.cpp
        src/diana_hardware_interface.cpp
        src/diana_param_service_server.cpp
        src/robot.cpp
        src/ros_libfranka_logger.cpp
)

target_include_directories(
        diana_hardware
        PRIVATE
        include
)

target_compile_definitions(diana_hardware PRIVATE NON_POLLING)

ament_target_dependencies(
        diana_hardware
        hardware_interface
        Diana
        pluginlib
        rclcpp
        rclcpp_action
        diana_msgs
        std_srvs
        realtime_tools
)

target_link_libraries(diana_hardware
        tinyxml2::tinyxml2
)

pluginlib_export_plugin_description_file(hardware_interface diana_hardware.xml)


install(
        TARGETS diana_hardware
        DESTINATION lib
)
install(
        DIRECTORY include/
        DESTINATION include
)
install(
        DIRECTORY ros2_control/
        DESTINATION share/${PROJECT_NAME}/ros2_control
)

if(BUILD_TESTING)
    find_package(ament_cmake_clang_format REQUIRED)
    find_package(ament_cmake_copyright REQUIRED)
    find_package(ament_cmake_cppcheck REQUIRED)
    find_package(ament_cmake_flake8 REQUIRED)
    find_package(ament_cmake_lint_cmake REQUIRED)
    find_package(ament_cmake_pep257 REQUIRED)
    find_package(ament_cmake_xmllint REQUIRED)

    set(CPP_DIRECTORIES src include)
    ament_clang_format(CONFIG_FILE ../.clang-format ${CPP_DIRECTORIES})
    ament_copyright(${CPP_DIRECTORIES} package.xml)
    ament_cppcheck(${CPP_DIRECTORIES})
    ament_lint_cmake(CMakeLists.txt)
    ament_flake8()
    ament_pep257()
    ament_xmllint()

    add_subdirectory(test)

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
        diana_hardware
)
ament_export_dependencies(
        hardware_interface
        pluginlib
        rclcpp
        std_srvs
        realtime_tools
        Diana
)
ament_package()
