cmake_minimum_required(VERSION 3.10)
project(Tutorial1 VERSION 1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED)

include_directories(./include ${OpenCV_INCLUDE_DIRS})

# stereo anaglyph viewer
add_executable(launch3DMovie src/launch3DMovie.cpp)
target_link_libraries(launch3DMovie PUBLIC ${OpenCV_LIBS})

# lidar executable
# add_executable(mainLidar_dynamic src/mainLidar_dynamic.cpp)
# target_link_libraries(mainLidar_dynamic PUBLIC ${OpenCV_LIBS})