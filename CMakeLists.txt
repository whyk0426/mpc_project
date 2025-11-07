cmake_minimum_required(VERSION 3.16)
project(mpc_project)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -------------------------
# ROS2 & 기타 의존성
# -------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)

set(ROS2_PACKAGES
  rclcpp
  geometry_msgs
  visualization_msgs
  ament_index_cpp
  # Eigen3는 아래 target_link_libraries에서 처리
)

# -------------------------
# CPLEX 경로 설정
# -------------------------
if(DEFINED ENV{CPLEX_STUDIO_DIR})
  set(CPLEX_ROOT $ENV{CPLEX_STUDIO_DIR})
else()
  # 이 경로를 실제 설치 경로로 확인/수정해주세요!
  set(CPLEX_ROOT /opt/ibm/ILOG/CPLEX_Studio_Community2212) 
endif()

# 라이브러리 경로 탐색 (기존 로직 유지)
macro(_pick_first_existing_dir outvar)
  set(${outvar} "")
  foreach(_cand ${ARGN})
    if(EXISTS "${_cand}")
      set(${outvar} "${_cand}")
      break()
    endif()
  endforeach()
endmacro()

_pick_first_existing_dir(CPLEX_LIBDIR_CPLEX
  ${CPLEX_ROOT}/cplex/lib/x86-64_linux/static_pic
  ${CPLEX_ROOT}/cplex/lib/x86-64_linux/static_pic_mt
  ${CPLEX_ROOT}/cplex/lib/x86-64_linux/static
  ${CPLEX_ROOT}/cplex/lib/x86-64_linux
)

_pick_first_existing_dir(CPLEX_LIBDIR_CONCERT
  ${CPLEX_ROOT}/concert/lib/x86-64_linux/static_pic
  ${CPLEX_ROOT}/concert/lib/x86-64_linux/static_pic_mt
  ${CPLEX_ROOT}/concert/lib/x86-64_linux/static
  ${CPLEX_ROOT}/concert/lib/x86-64_linux
)

if(NOT CPLEX_LIBDIR_CPLEX OR NOT CPLEX_LIBDIR_CONCERT)
  message(FATAL_ERROR "CPLEX libraries not found. Checked under: ${CPLEX_ROOT}")
endif()

link_directories(
  ${CPLEX_LIBDIR_CPLEX}
  ${CPLEX_LIBDIR_CONCERT}
)

# -------------------------
# 실행파일
# -------------------------
add_executable(agent_node
  src/agent_node.cpp
  src/model_predictive_controller.cpp
)

ament_target_dependencies(agent_node ${ROS2_PACKAGES})

# Eigen, CPLEX 헤더 경로를 'agent_node' 타겟에 명시적으로 추가 ⭐수정 부분⭐
target_include_directories(agent_node PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${EIGEN3_INCLUDE_DIRS}>
  $<BUILD_INTERFACE:${CPLEX_ROOT}/cplex/include>
  $<BUILD_INTERFACE:${CPLEX_ROOT}/concert/include>
)

# yaml-cpp 링크 (기존 로직 유지)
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
# CPLEX/Concert 링크 (순서 재조정) ⭐수정 부분⭐
# -------------------------
# 일반적인 권장 순서: ilocplex -> concert -> cplex -> pthread
target_link_libraries(agent_node
  ilocplex
  concert # cplex보다 앞에 위치하도록 재배치
  cplex
  pthread
)

# 런타임 rpath 설정 (기존 로직 유지)
set(RPATH_DIRS
  ${CPLEX_LIBDIR_CPLEX}
  ${CPLEX_LIBDIR_CONCERT}
)
set_target_properties(agent_node PROPERTIES
  BUILD_RPATH "${RPATH_DIRS}"
  INSTALL_RPATH "${RPATH_DIRS}"
)

# -------------------------
# 설치
# -------------------------
install(TARGETS agent_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()