CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror

all: grababot test

grababot: main.cpp GrababotController.cpp GrababotController.h HAL.h
	$(CXX) $(CXXFLAGS) main.cpp GrababotController.cpp -o $@

test_cabin: tests/test_cabin.cpp aircrew/CabinSupervisor.cpp aircrew/CabinSupervisor.h HAL.h
	$(CXX) $(CXXFLAGS) tests/test_cabin.cpp aircrew/CabinSupervisor.cpp -o $@

test: test_cabin
	./test_cabin

clean:
	rm -f grababot test_cabin
.PHONY: all test clean
