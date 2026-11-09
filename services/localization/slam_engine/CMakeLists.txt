cmake_minimum_required(VERSION 3.10)
project(dogistics_slam_server CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(stella_vslam REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

add_executable(dogistics_slam_server src/main.cc)
target_link_libraries(dogistics_slam_server PRIVATE
    stella_vslam::stella_vslam ${OpenCV_LIBS} yaml-cpp Threads::Threads)
