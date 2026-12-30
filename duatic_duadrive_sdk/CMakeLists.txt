cmake_minimum_required(VERSION 3.22)
project(duatic_duadrive_sdk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(duatic_ecat_interface REQUIRED)
find_package(duatic_message_logger REQUIRED)

# Library for old duadrive hardware (v1)
add_library(duatic_duadrive_sdk_v1
  src/v1/detail/duadrive_real.cpp
  src/v1/detail/duadrive_mock.cpp
  src/v1/statusword.cpp
  src/v1/detail/duadrive_configuration_interface_real.cpp
  src/v1/detail/duadrive_configuration_interface_mock.cpp
  src/v1/duadrive_configuration.cpp
)
add_library(duatic_duadrive_sdk::duatic_duadrive_sdk_v1 ALIAS duatic_duadrive_sdk_v1)
target_compile_features(duatic_duadrive_sdk_v1 PUBLIC c_std_99 cxx_std_20)  # Require C99 and C++20
target_include_directories(duatic_duadrive_sdk_v1 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_definitions(duatic_duadrive_sdk_v1 PRIVATE "DUATIC_DUADRIVE_SDK_BUILDING_LIBRARY")
target_link_libraries(duatic_duadrive_sdk_v1 PUBLIC
  duatic_ecat_interface::duatic_ecat_interface
  duatic_message_logger::duatic_message_logger
)
# enable additional warnings
target_compile_options(duatic_duadrive_sdk_v1 PRIVATE
  -Wall
  -Wextra
  -Wpedantic
  -Wshadow
  -Wnon-virtual-dtor
  -Woverloaded-virtual
  -Wimplicit-fallthrough
  -Wduplicated-cond
  -Wconversion
  -Wundef
  -Wformat=2
  -Wsign-conversion
  -Wnull-dereference
  -Werror=return-type
  -Wswitch-enum
  -Wlogical-op
)

# Create an interface / wrapper target for both v1 and v2 libraries
add_library(duatic_duadrive_sdk INTERFACE)
add_library(duatic_duadrive_sdk::duatic_duadrive_sdk ALIAS duatic_duadrive_sdk)
target_include_directories(duatic_duadrive_sdk INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(duatic_duadrive_sdk INTERFACE
  duatic_duadrive_sdk_v1
)
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS duatic_duadrive_sdk duatic_duadrive_sdk_v1
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_configuration_comparison test/v1/configuration_comparison_test.cpp)
  target_link_libraries(test_configuration_comparison duatic_duadrive_sdk_v1)
  ament_add_gtest(test_units test/v1/units_test.cpp)
  target_link_libraries(test_units duatic_duadrive_sdk_v1)
  ament_add_gtest(test_version test/v1/version_test.cpp)
  target_link_libraries(test_version duatic_duadrive_sdk_v1)
  ament_add_gtest(test_statusword test/v1/statusword_test.cpp)
  target_link_libraries(test_statusword duatic_duadrive_sdk_v1)

  ament_add_gtest(test_command_visit test/v1/command_visit_test.cpp)
  target_link_libraries(test_command_visit duatic_duadrive_sdk_v1)

  ament_add_gtest(test_statemachine test/v1/statemachine_test.cpp)
  target_link_libraries(test_statemachine duatic_duadrive_sdk_v1)

  ament_add_gtest(test_sdo_compat test/v1/sdo_compat_test.cpp)
  target_link_libraries(test_sdo_compat duatic_duadrive_sdk_v1)

  ament_add_gtest(test_duadrive_mock test/v1/detail/duadrive_mock_test.cpp)
  target_link_libraries(test_duadrive_mock duatic_duadrive_sdk_v1)

  ament_add_gtest(test_duadrive_real test/v1/detail/duadrive_real_test.cpp)
  target_link_libraries(test_duadrive_real duatic_duadrive_sdk_v1)

  ament_add_gtest(test_duadrive_configuration_interface_mock
    test/v1/detail/duadrive_configuration_interface_mock_test.cpp)
  target_link_libraries(test_duadrive_configuration_interface_mock duatic_duadrive_sdk_v1)
endif()

ament_export_include_directories(
  "include/${PROJECT_NAME}"
)
ament_export_libraries(
  duatic_duadrive_sdk_v1
)
ament_export_targets(
  export_${PROJECT_NAME} HAS_LIBRARY_TARGET
)
ament_export_dependencies(
  duatic_ecat_interface
  duatic_message_logger
)

ament_package()
