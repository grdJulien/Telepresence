cmake_minimum_required(VERSION 3.8)
project(main)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# The Dynamixel SDK must be installed on the system.
# Override these cache variables if automatic discovery does not find it.
find_path(DYNAMIXEL_INCLUDE_DIR
  NAMES dynamixel_sdk/dynamixel_sdk.h
  HINTS /usr/include /usr/local/include
)

find_library(DYNAMIXEL_SDK_LIBRARY
  NAMES dxl_x64_cpp dxl_sbc_cpp dxl_x86_cpp
  HINTS /usr/lib /usr/local/lib /usr/lib/x86_64-linux-gnu
)

if(NOT DYNAMIXEL_INCLUDE_DIR)
  message(FATAL_ERROR
    "Dynamixel SDK headers not found. Set DYNAMIXEL_INCLUDE_DIR to the directory "
    "containing dynamixel_sdk/dynamixel_sdk.h.")
endif()

if(NOT DYNAMIXEL_SDK_LIBRARY)
  message(FATAL_ERROR
    "Dynamixel SDK library not found. Set DYNAMIXEL_SDK_LIBRARY to the full path "
    "of your SDK library (for example libdxl_x64_cpp.so).")
endif()

if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/httplib.h")
  message(FATAL_ERROR
    "httplib.h was not found in the package root. Place it next to CMakeLists.txt.")
endif()

add_executable(main_node src/server.cpp)

target_include_directories(main_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/main
  ${DYNAMIXEL_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

target_compile_features(main_node PUBLIC cxx_std_17)
target_compile_definitions(main_node PRIVATE CPPHTTPLIB_OPENSSL_SUPPORT)

ament_target_dependencies(main_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
)

target_link_libraries(main_node
  ${DYNAMIXEL_SDK_LIBRARY}
  ${OpenCV_LIBS}
  OpenSSL::SSL
  OpenSSL::Crypto
  Threads::Threads
)

install(TARGETS main_node
  DESTINATION lib/${PROJECT_NAME}
)

# Certificates are runtime files. Copy them to the package root or run the
# server from a directory containing cert.pem and key.pem.
install(FILES cert.pem key.pem
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
