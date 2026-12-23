CXX ?= g++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Wpedantic
PREFIX ?= /usr/local
LIB = src/planner.cpp src/planner.hpp

all: route bench
route: src/route.cpp $(LIB)
	$(CXX) $(CXXFLAGS) src/route.cpp src/planner.cpp -o $@
bench: src/bench.cpp $(LIB)
	$(CXX) $(CXXFLAGS) src/bench.cpp src/planner.cpp -o $@
test_planner: tests/test_planner.cpp $(LIB)
	$(CXX) $(CXXFLAGS) -fsanitize=address,undefined tests/test_planner.cpp src/planner.cpp -o $@
test: test_planner
	./test_planner
install: route
	install -m 755 route $(PREFIX)/bin/route
clean:
	rm -f route bench test_planner
.PHONY: all test install clean
