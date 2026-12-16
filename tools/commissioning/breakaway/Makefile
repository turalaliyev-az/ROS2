# Standalone (not a colcon package): make && make test
CXX ?= g++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wpedantic -Wconversion

all: breakaway test_breakaway

breakaway: breakaway.cpp breakaway.hpp
	$(CXX) $(CXXFLAGS) -o $@ breakaway.cpp -lyaml-cpp

test_breakaway: test_breakaway.cpp breakaway.hpp
	$(CXX) $(CXXFLAGS) -g -fsanitize=address,undefined -o $@ test_breakaway.cpp

test: test_breakaway
	./test_breakaway

clean:
	rm -f breakaway test_breakaway

.PHONY: all test clean
