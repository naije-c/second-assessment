cmake_minimum_required(VERSION 3.16)
project(SecondAssessment LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV 4 REQUIRED COMPONENTS core imgcodecs imgproc calib3d videoio objdetect video)

foreach(target IN ITEMS camera calibrate qr_pose armor_pose)
    add_executable(${target} src/${target}.cpp)
    target_include_directories(${target} PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(${target} PRIVATE ${OpenCV_LIBS})
endforeach()

add_executable(armor_track
    src/armor_track.cpp
    src/armor_detector.cpp
    src/armor_tracker.cpp
)
target_include_directories(armor_track PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(armor_track PRIVATE ${OpenCV_LIBS})

add_executable(vision_main
    src/vision_main.cpp
    src/qr_detector.cpp
    src/armor_detector.cpp
    src/armor_tracker.cpp
    src/serial_port.cpp
)
target_include_directories(vision_main PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_main PRIVATE ${OpenCV_LIBS})

add_executable(serial_b1
    src/serial_b1.cpp
    src/serial_port.cpp
)
target_include_directories(serial_b1 PRIVATE include)
