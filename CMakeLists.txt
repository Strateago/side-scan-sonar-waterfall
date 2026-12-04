cmake_minimum_required(VERSION 3.10)
project(tp5 LANGUAGES CXX)

find_package(OpenCV REQUIRED)

file(
    GLOB_RECURSE
    source_files
    src/main.cpp
)

add_executable( ${PROJECT_NAME} ${source_files})

target_link_libraries(${PROJECT_NAME} PUBLIC ${OpenCV_LIBS})