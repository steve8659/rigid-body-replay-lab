CXXFLAGS ?= -O3
CPPFLAGS += -Iinclude
ENGINE_FLAGS := -std=c++20 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off
BUILD := build

.PHONY: all test reproduce benchmark-steps stress-report clean

all: $(BUILD)/rigid-replay $(BUILD)/physics_benchmark $(BUILD)/step-benchmark $(BUILD)/stack-probe

$(BUILD):
	mkdir -p $@

$(BUILD)/physics.o: src/physics.cpp include/physics.hpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) -c $< -o $@

$(BUILD)/rigid-replay: src/main.cpp $(BUILD)/physics.o
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/physics_benchmark: src/benchmark.cpp include/physics.hpp | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $< $(LDLIBS) -o $@

$(BUILD)/step-benchmark: src/step_benchmark.cpp $(BUILD)/physics.o
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

$(BUILD)/stack-probe: src/stack_probe.cpp $(BUILD)/physics.o
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $(ENGINE_FLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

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
	$(BUILD)/step-benchmark 10 1 > $(BUILD)/step-benchmark-smoke.json
	cat $(BUILD)/step-benchmark-smoke.json
	$(BUILD)/stack-probe > $(BUILD)/stack-report.json
	cat $(BUILD)/stack-report.json

benchmark-steps: $(BUILD)/step-benchmark
	$(BUILD)/step-benchmark > $(BUILD)/step-benchmark.json
	cat $(BUILD)/step-benchmark.json

stress-report: $(BUILD)/physics-tests
	$(BUILD)/physics-tests --stress-report > $(BUILD)/stress-report.json
	cat $(BUILD)/stress-report.json

clean:
	rm -rf -- $(BUILD)
