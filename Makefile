CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror

all: grababot test platform

# Arm kernel, motor nodes and planner (CMake). Everything else below is the cabin robot.
platform:
	cmake -B build
	cmake --build build -j
	ctest --test-dir build --output-on-failure

grababot: main.cpp GrababotController.cpp GrababotController.h HAL.h
	$(CXX) $(CXXFLAGS) main.cpp GrababotController.cpp -o $@

test_cabin: tests/test_cabin.cpp aircrew/CabinSupervisor.cpp aircrew/CabinSupervisor.h HAL.h
	$(CXX) $(CXXFLAGS) tests/test_cabin.cpp aircrew/CabinSupervisor.cpp -o $@

shift: sim/shift.cpp aircrew/CabinSupervisor.cpp aircrew/CabinSupervisor.h HAL.h
	$(CXX) $(CXXFLAGS) -O3 sim/shift.cpp aircrew/CabinSupervisor.cpp -o $@

# shared library used by the Stretch bridge
UNAME := $(shell uname)
LIB := $(if $(filter Darwin,$(UNAME)),libcabin.dylib,libcabin.so)
lib: $(LIB)
$(LIB): aircrew/capi.cpp aircrew/CabinSupervisor.cpp aircrew/CabinSupervisor.h HAL.h
	$(CXX) $(CXXFLAGS) -shared -fPIC aircrew/capi.cpp aircrew/CabinSupervisor.cpp -o $@

test: test_cabin shift lib
	python3 tests/test_gate.py
	./test_cabin
	./shift 2 > /dev/null && echo "shift simulation: no collisions, no motion in severe turbulence"

sim: shift
	./shift 200 > sim/results.json
	./shift --trace > sim/trace.csv
	./shift --stretch 200 > sim/stretch.json

clean:
	rm -rf build
	rm -f grababot test_cabin shift libcabin.so libcabin.dylib
.PHONY: all platform test sim lib clean
