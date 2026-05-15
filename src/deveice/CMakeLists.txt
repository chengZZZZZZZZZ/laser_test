cmake_minimum_required(VERSION 3.10)
project(deveice LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(utils REQUIRED)
find_package(serial REQUIRED)
find_package(yaml-cpp REQUIRED)


# ====================================================================================
# deveice_old_gimbal
# ====================================================================================
add_library(deveice_old_gimbal STATIC
  old_gimbal/src/old_gimbal.cpp
)
add_library(deveice::old_gimbal ALIAS deveice_old_gimbal)
set_target_properties(deveice_old_gimbal PROPERTIES EXPORT_NAME old_gimbal)

target_include_directories(deveice_old_gimbal
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/old_gimbal/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(deveice_old_gimbal
  PUBLIC
    yaml-cpp
    utils::utils
    serial
)

ament_target_dependencies(deveice_old_gimbal
  PUBLIC
    rclcpp
    utils
    serial
)

# ====================================================================================
# 集成共享库
# ====================================================================================
set(deveice_PUBLIC_INCLUDE_DIRS
  ${CMAKE_CURRENT_SOURCE_DIR}/old_gimbal/include
)

set(deveice_DUMMY_SRC ${CMAKE_CURRENT_BINARY_DIR}/deveice_force_link.cpp)
if(NOT EXISTS ${deveice_DUMMY_SRC})
  file(WRITE ${deveice_DUMMY_SRC}
    "namespace deveice {\n"
    "void force_link_symbols() {}\n"
    "}\n")
endif()
set_source_files_properties(${deveice_DUMMY_SRC} PROPERTIES GENERATED TRUE)

add_library(deveice SHARED ${deveice_DUMMY_SRC})
add_library(deveice::deveice ALIAS deveice)

set(deveice_MODULE_LIBS
  deveice_old_gimbal
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  target_link_libraries(deveice
    PUBLIC
      -Wl,--whole-archive
      ${deveice_MODULE_LIBS}
      -Wl,--no-whole-archive
  )
else()
  target_link_libraries(deveice
    PUBLIC
      ${deveice_MODULE_LIBS}
  )
endif()

target_include_directories(deveice
  PUBLIC
    $<BUILD_INTERFACE:${deveice_PUBLIC_INCLUDE_DIRS}>
    $<INSTALL_INTERFACE:include>
)

# ====================================================================================
# 安装与导出
# ====================================================================================
install(
  TARGETS
    deveice
    deveice_old_gimbal
  EXPORT deveiceTargets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

foreach(dir IN ITEMS old_gimbal/include)
  install(
    DIRECTORY ${dir}/
    DESTINATION include
  )
endforeach()

install(
  EXPORT deveiceTargets
  FILE deveiceTargets.cmake
  NAMESPACE deveice::
  DESTINATION share/${PROJECT_NAME}/cmake
)

ament_export_include_directories(include)
ament_export_targets(deveiceTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  utils
  serial
  yaml-cpp
)

install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
