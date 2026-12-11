cmake_minimum_required(VERSION 3.16)
project(caddy_ai2_ros2_plc_schneider_tm241ce40t LANGUAGES CXX)

find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
export_windows_symbols()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(controller_manager 4.0.0)
if(NOT controller_manager_FOUND)
  message(FATAL_ERROR "ros2_control version 4.0.0 or higher is required.")
endif()

find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBMODBUS REQUIRED libmodbus)

add_library(${PROJECT_NAME} SHARED
  hardware/plc_schneider_hardware.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${LIBMODBUS_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${LIBMODBUS_LIBRARIES}
)

ament_target_dependencies(${PROJECT_NAME} PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

pluginlib_export_plugin_description_file(hardware_interface caddy_ai2_ros2_plc_schneider_tm241ce40t.xml)

install(
  DIRECTORY hardware/include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  DIRECTORY description/ros2_control description/urdf
  DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY bringup/launch bringup/config
  DESTINATION share/${PROJECT_NAME}
)
# Test guiado de la secuencia del PLC: ros2 run <pkg> plc_sequence_test.py
install(
  PROGRAMS scripts/plc_sequence_test.py
  DESTINATION lib/${PROJECT_NAME}
)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  # Pure logic (no PLC/Modbus/controller_manager involved), see
  # hardware/include/.../modbus_conversions.hpp and HOW_IT_WORKS.md.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_modbus_conversions test/test_modbus_conversions.cpp)
  target_include_directories(test_modbus_conversions PRIVATE
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  )

  # xacro/URDF sanity, see TODOs.md "Step 1 -- xacro sanity".
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_plc_schneider_urdf_xacro test/test_urdf_xacro.py)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
