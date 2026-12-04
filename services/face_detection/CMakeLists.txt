
cmake_minimum_required(VERSION 3.16)

project(SmartHomeFaceDetection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV 5 CONFIG REQUIRED)

find_library(MOSQUITTO_LIB mosquitto REQUIRED)

add_executable(face_detection main.cpp)

target_include_directories(face_detection PRIVATE
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(face_detection PRIVATE
    ${OpenCV_LIBS}
    ${MOSQUITTO_LIB}
)
