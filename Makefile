CXXFLAGS ?= -O3
CPPFLAGS += -Iinclude
ENGINE_FLAGS := -std=c++20 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off
BUILD := build

.PHONY: all test reproduce clean

all: $(BUILD)/rigid-replay $(BUILD)/physics_benchmark

$(BUILD):
	mkdir -p $@

$(BUILD)/physics.o: src/physics.cpp include/physics.hpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) -c $< -o $@

$(BUILD)/rigid-replay: src/main.cpp $(BUILD)/physics.o
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/physics_benchmark: src/benchmark.cpp include/physics.hpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $< $(LDLIBS) -o $@

$(BUILD)/physics-tests: tests/physics_tests.cpp $(BUILD)/physics.o
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

test: $(BUILD)/physics-tests $(BUILD)/rigid-replay
	$(BUILD)/physics-tests
	python3 tests/replay_test.py $(BUILD)/rigid-replay

reproduce: all test
	$(BUILD)/rigid-replay record $(BUILD)/demo.trace
	$(BUILD)/rigid-replay verify $(BUILD)/demo.trace
	$(BUILD)/physics_benchmark > $(BUILD)/benchmark.json
	cat $(BUILD)/benchmark.json

clean:
	rm -rf -- $(BUILD)
