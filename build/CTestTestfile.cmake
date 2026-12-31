# CMake generated Testfile for 
# Source directory: /Users/briancroner/Documents/GitHub/GrabABot
# Build directory: /Users/briancroner/Documents/GitHub/GrabABot/build
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test("UdpBinaryTelemetryLoopTest" "python3" "-c" "import subprocess, sys, time; p = subprocess.Popen([sys.argv[1], '15570']); time.sleep(0.2); import brain.orchestrator as o; c = o.FleetOrchestrator(target_port=15570); r = c.dispatch(o.WorkOrder(42, 'test', 'verify', [0.75, 0.35, 0.60], 12.0)); assert r.status_flags == 0 and abs(r.fk_xyz[0] - 0.75) < 1e-4; c.send_command(o.CommandOp.SHUTDOWN); p.wait(timeout=2)" "/Users/briancroner/Documents/GitHub/GrabABot/build/grababot_daemon")
set_tests_properties("UdpBinaryTelemetryLoopTest" PROPERTIES  WORKING_DIRECTORY "/Users/briancroner/Documents/GitHub/GrabABot" _CMAKE_TEST_BUILD_DEPENDS "/Users/briancroner/Documents/GitHub/GrabABot/build/grababot_daemon" _BACKTRACE_TRIPLES "/Users/briancroner/Documents/GitHub/GrabABot/CMakeLists.txt;19;add_test;/Users/briancroner/Documents/GitHub/GrabABot/CMakeLists.txt;0;")
