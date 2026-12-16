cmake_minimum_required(VERSION 3.5)
project(snp_reachability)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(ROS2_DEPS
    geometry_msgs
    rclcpp
    snp_msgs
    tesseract_monitoring
    tf2_eigen
    tf2_ros)

find_package(ament_cmake REQUIRED)
foreach(dep ${ROS2_DEPS})
  find_package(${dep} REQUIRED)
endforeach()

find_package(tesseract_common REQUIRED)
find_package(tesseract_environment REQUIRED)
find_package(tesseract_kinematics REQUIRED)
find_package(tesseract_motion_planners REQUIRED COMPONENTS descartes)

# Checker library: Tesseract only, no ROS
add_library(${PROJECT_NAME} SHARED src/reachability_checker.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME} PUBLIC tesseract::tesseract_common tesseract::tesseract_environment
                                             tesseract::tesseract_kinematics_core
                                             tesseract::tesseract_motion_planners_descartes)

add_executable(${PROJECT_NAME}_node src/reachability_node.cpp)
ament_target_dependencies(${PROJECT_NAME}_node ${ROS2_DEPS})
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME}_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(tesseract_rosutils REQUIRED)
  ament_add_gtest(${PROJECT_NAME}_test test/reachability_checker_test.cpp)
  ament_target_dependencies(${PROJECT_NAME}_test tesseract_rosutils)
  target_link_libraries(${PROJECT_NAME}_test ${PROJECT_NAME})
endif()

ament_package()
