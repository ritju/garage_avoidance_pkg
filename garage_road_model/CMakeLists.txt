cmake_minimum_required(VERSION 3.8)
project(garage_road_model)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(garage_utils_msgs QUIET)

add_library(road_model_core SHARED
  src/polygon_processor.cpp
  src/road_end_edges_from_centerlines.cpp
  src/road_model_query.cpp
)
target_include_directories(road_model_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(road_model_core PUBLIC Eigen3::Eigen)

if(garage_utils_msgs_FOUND)
  find_package(capella_ros_msg REQUIRED)
  find_package(Boost REQUIRED)
  add_library(road_centerlines SHARED src/centerlines.cpp)
  target_include_directories(road_centerlines PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(road_centerlines Eigen3::Eigen Boost::boost)
  ament_target_dependencies(road_centerlines capella_ros_msg)
  install(TARGETS road_centerlines EXPORT export_road_model_core LIBRARY DESTINATION lib)
  ament_export_dependencies(capella_ros_msg Boost)
  find_package(ament_cmake_python REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
  find_package(pybind11 REQUIRED)
  ament_python_install_module(src/garage_centerline_fit.py)
  add_executable(road_model_node
    src/main.cpp
    src/fit_centerlines.cpp
    src/road_model_node.cpp
    src/visualization.cpp
  )
  target_link_libraries(road_model_node road_model_core road_centerlines pybind11::embed Python3::Python)
  ament_target_dependencies(road_model_node
    rclcpp
    geometry_msgs
    nav_msgs
    visualization_msgs
    garage_utils_msgs
    capella_ros_msg
  )
  install(TARGETS road_model_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "未找到 garage_utils_msgs，本次只编译算法库和测试")
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_road_end_edges_from_centerlines test/test_road_end_edges_from_centerlines.cpp)
  target_link_libraries(test_road_end_edges_from_centerlines road_model_core)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_road_model.cpp")
    ament_add_gtest(test_road_model test/test_road_model.cpp)
    target_link_libraries(test_road_model road_model_core)
  endif()
  if(garage_utils_msgs_FOUND)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_centerline_refresh test/test_centerline_refresh.py
      ENV "ROAD_MODEL_NODE=$<TARGET_FILE:road_model_node>" "PYTHONDONTWRITEBYTECODE=1"
      APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/src")
    ament_add_gtest(test_centerline_routes test/test_centerline_routes.cpp)
    target_link_libraries(test_centerline_routes road_centerlines)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_centerlines.cpp")
      ament_add_gtest(test_centerlines test/test_centerlines.cpp)
      target_link_libraries(test_centerlines road_centerlines)
    endif()
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_node_io.cpp")
      ament_add_gtest(test_node_io test/test_node_io.cpp)
      ament_target_dependencies(test_node_io rclcpp geometry_msgs garage_utils_msgs capella_ros_msg)
      set_tests_properties(test_node_io PROPERTIES
        ENVIRONMENT "ROAD_MODEL_NODE=$<TARGET_FILE:road_model_node>")
    endif()
  endif()
endif()

install(TARGETS road_model_core
  EXPORT export_road_model_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_road_model_core HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
