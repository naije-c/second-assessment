cmake_minimum_required(VERSION 3.16)
project(SecondAssessment LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV 4 REQUIRED COMPONENTS core imgcodecs imgproc calib3d videoio objdetect)

foreach(target IN ITEMS camera calibrate qr_pose armor_pose)
    add_executable(${target} src/${target}.cpp)
    target_include_directories(${target} PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${target} PRIVATE ${OpenCV_LIBS})
endforeach()
