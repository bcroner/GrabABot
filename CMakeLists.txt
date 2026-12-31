cmake_minimum_required(VERSION 3.20)
project(GrabABot VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(grababot_kernel STATIC core/grababot_kernel.cpp)
target_include_directories(grababot_kernel PUBLIC include)
target_compile_options(grababot_kernel PRIVATE -Wall -Wextra -Wpedantic)

add_executable(grababot_cli core/main.cpp)
target_link_libraries(grababot_cli PRIVATE grababot_kernel)

enable_testing()
add_test(NAME KernelSmokeTest COMMAND grababot_cli)
