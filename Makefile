CXX ?= g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Werror -O2 -Iinclude

.PHONY: all test clean

all: build/planner_demo

build/planner_demo: src/planners.cpp src/demo_main.cpp include/planners/planners.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/planners.cpp src/demo_main.cpp -o $@

build/test_planners: src/planners.cpp tests/test_planners.cpp include/planners/planners.hpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) src/planners.cpp tests/test_planners.cpp -o $@

test: build/test_planners
	./build/test_planners

clean:
	rm -rf build
