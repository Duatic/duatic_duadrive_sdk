cmake_minimum_required(VERSION 3.22)
project(duatic_duadrive_sdk_example)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(duatic_duadrive_sdk REQUIRED)


add_executable(example src/example.cpp)
target_compile_features(example PUBLIC c_std_99 cxx_std_20)
target_link_libraries(example duatic_duadrive_sdk::duatic_duadrive_sdk_v1)


install(TARGETS example
  DESTINATION lib/${PROJECT_NAME})

ament_package()
