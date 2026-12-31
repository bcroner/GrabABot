cmake_minimum_required(VERSION 3.20)
project(GrabABot VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(grababot_kernel STATIC
    core/grababot_kernel.cpp
    core/grababot_bridge.cpp
)
target_include_directories(grababot_kernel PUBLIC include)
target_compile_options(grababot_kernel PRIVATE -Wall -Wextra -Wpedantic)

add_executable(grababot_daemon core/main.cpp)
target_link_libraries(grababot_daemon PRIVATE grababot_kernel)

enable_testing()
add_test(
    NAME UdpBinaryTelemetryLoopTest
    COMMAND python3 -c "import subprocess, sys, time; p = subprocess.Popen([sys.argv[1], '15570']); time.sleep(0.2); import brain.orchestrator as o; c = o.FleetOrchestrator(target_port=15570); r = c.dispatch(o.WorkOrder(42, 'test', 'verify', [0.75, 0.35, 0.60], 12.0)); assert r.status_flags == 0 and abs(r.fk_xyz[0] - 0.75) < 1e-4; c.send_command(o.CommandOp.SHUTDOWN); p.wait(timeout=2)" $<TARGET_FILE:grababot_daemon>
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
)
