cmake_minimum_required(VERSION 3.16)
project(mpc_project)

# -------------------------
# General settings
# -------------------------
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
elseif (MSVC)
  add_compile_options(/W4)
endif()

# -------------------------
# Dependencies (ROS 2 + third-party)
# -------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(osqp REQUIRED CONFIG)

set(ROS2_PACKAGES
  rclcpp
  geometry_msgs
  visualization_msgs
  ament_index_cpp
)

# -------------------------
# Targets
# -------------------------
add_executable(agent_node
  src/agent_node.cpp
  src/model_predictive_controller.cpp
)

ament_target_dependencies(agent_node ${ROS2_PACKAGES})


target_include_directories(agent_node PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
)

# 링크: 우선 임포트 타깃 우선 사용
target_link_libraries(agent_node
  Eigen3::Eigen
  osqp::osqp               # 필요 시 osqp::osqpstatic 으로 교체
)

# yaml-cpp는 배포 방식마다 타깃 이름이 다를 수 있으므로 방어적으로 처리
if (TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(agent_node yaml-cpp::yaml-cpp)
elseif (TARGET yaml-cpp)
  target_link_libraries(agent_node yaml-cpp)
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(YAMLCPP REQUIRED yaml-cpp)
  target_include_directories(agent_node SYSTEM BEFORE PUBLIC ${YAMLCPP_INCLUDE_DIRS})
  target_link_libraries(agent_node ${YAMLCPP_LIBRARIES})
endif()

# -------------------------
# Install
# -------------------------
install(TARGETS agent_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# -------------------------
# ament
# -------------------------
ament_package()
