cmake_minimum_required(VERSION 3.20)
project(GrabABot VERSION 0.3.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()
option(GRABABOT_SANITIZE "Build with address and undefined-behaviour checks" OFF)

add_compile_options(-Wall -Wextra -Wpedantic -Werror)
if(GRABABOT_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -g)
    add_link_options(-fsanitize=address,undefined)
endif()

# Actuator node code: portable, also meant for the motor boards
add_library(grababot_firmware STATIC firmware/actuator_node.cpp)
target_include_directories(grababot_firmware PUBLIC firmware)

add_library(grababot_kernel STATIC
    core/grababot_kernel.cpp
    core/grababot_nodes.cpp
    core/grababot_controller.cpp
    core/grababot_bridge.cpp
)
target_include_directories(grababot_kernel PUBLIC include)
target_link_libraries(grababot_kernel PUBLIC grababot_firmware)

add_executable(grababot_daemon core/main.cpp)
target_link_libraries(grababot_daemon PRIVATE grababot_kernel)
add_executable(grababot_nodes firmware/host_nodes.cpp)
target_link_libraries(grababot_nodes PRIVATE grababot_kernel)

enable_testing()
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
add_executable(test_kernel tests/test_kernel.cpp)
target_link_libraries(test_kernel PRIVATE grababot_kernel)
add_test(NAME kernel COMMAND test_kernel)
add_test(NAME brain_end_to_end
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/test_brain.py $<TARGET_FILE:grababot_daemon> $<TARGET_FILE:grababot_nodes>)
set_tests_properties(brain_end_to_end PROPERTIES TIMEOUT 400)
