cmake_minimum_required(VERSION 3.8)
project(lidar_pen)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SDL2 REQUIRED sdl2)

# Override with: colcon build --cmake-args -DRPLIDAR_SDK_DIR=/your/path
set(RPLIDAR_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/install/rplidar_sdk-master"
    CACHE PATH "Path to the Slamtec rplidar_sdk-master folder")

if(NOT EXISTS "${RPLIDAR_SDK_DIR}/sdk/include/sl_lidar.h")
  message(FATAL_ERROR "sl_lidar.h not found under ${RPLIDAR_SDK_DIR}/sdk/include")
endif()

# Build the SDK from source (Linux files only), no Makefile needed
file(GLOB RPLIDAR_SDK_SRC
  "${RPLIDAR_SDK_DIR}/sdk/src/*.cpp"
  "${RPLIDAR_SDK_DIR}/sdk/src/arch/linux/*.cpp"
  "${RPLIDAR_SDK_DIR}/sdk/src/hal/*.cpp"
  "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/*.cpp"
  "${RPLIDAR_SDK_DIR}/sdk/src/dataunpacker/unpacker/*.cpp"
)

add_library(rplidar_sdk STATIC ${RPLIDAR_SDK_SRC})
target_include_directories(rplidar_sdk PUBLIC
  ${RPLIDAR_SDK_DIR}/sdk/include
  ${RPLIDAR_SDK_DIR}/sdk/src
)
target_link_libraries(rplidar_sdk PUBLIC Threads::Threads rt)

add_executable(lidar_pen_node src/lidar_pen_node.cpp)
target_include_directories(lidar_pen_node PRIVATE include ${SDL2_INCLUDE_DIRS})
target_link_libraries(lidar_pen_node rplidar_sdk ${SDL2_LIBRARIES})
target_compile_options(lidar_pen_node PRIVATE -Wall -Wextra)
ament_target_dependencies(lidar_pen_node rclcpp sensor_msgs)

install(TARGETS lidar_pen_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
