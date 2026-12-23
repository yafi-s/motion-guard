CXX ?= c++
CXXFLAGS ?= -O3 -std=c++20 -Wall -Wextra -Wpedantic -Werror
CPPFLAGS := -Iinclude
.PHONY: all test sanitize double mutation clean
HEADERS := $(wildcard include/motion_guard/*.hpp)
all: build/experiment build/scenario_eval build/rect_experiment
build:
	mkdir -p build
build/experiment: src/experiment.cpp $(HEADERS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
build/test: tests/test.cpp $(HEADERS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
build/scenario_eval: src/scenario_eval.cpp $(HEADERS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
build/rect_experiment: src/rect_experiment.cpp $(HEADERS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
build/rect_test: tests/rect_test.cpp tests/oracle.hpp $(HEADERS) | build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@
# Oracle cases for the rectangle test; each one also scales the parity and hostile-input runs.
CASES ?= 4000
test: build/test build/rect_test build/experiment
	./build/test
	./build/rect_test $(CASES)
	./build/experiment --scenario
sanitize:
	$(MAKE) clean
	$(MAKE) test CASES=1000 CXXFLAGS='-O1 -g -std=c++20 -Wall -Wextra -Wpedantic -Werror -fsanitize=address,undefined -fno-omit-frame-pointer'
# Apple arm64 and MSVC have no wider long double. Rerun the tests with it narrowed.
double:
	rm -rf build/double && mkdir -p build/double && cp -r include build/double/
	sed -i.orig 's/long double/double/g; s/\([0-9]\)\.L/\1./g' build/double/include/motion_guard/*.hpp
	$(CXX) -Ibuild/double/include $(CXXFLAGS) tests/test.cpp -o build/double/test
	$(CXX) -Ibuild/double/include $(CXXFLAGS) tests/rect_test.cpp -o build/double/rect_test
	./build/double/test
	./build/double/rect_test $(CASES)
mutation:
	CXX='$(CXX)' ./scripts/mutation_check.sh
clean:
	rm -rf build
