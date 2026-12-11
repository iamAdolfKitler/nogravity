CXX ?= clang++
CXXFLAGS ?= -std=c++20 -O3 -fPIC -Wall -Wextra -Iinclude -pthread
LDFLAGS ?= -pthread

UNAME_S := $(shell uname -s)
ifeq ($(UNAME_S),Darwin)
  SHARED_EXT := dylib
  SHARED_FLAGS := -dynamiclib -Wl,-install_name,@rpath/libnogravity.dylib
else
  SHARED_EXT := so
  SHARED_FLAGS := -shared
endif

BUILD_DIR := build

CORE_SRCS := \
	src/core/thread_pool.cpp \
	src/dynamics/collision.cpp \
	src/dynamics/joints.cpp \
	src/dynamics/world.cpp \
	src/fluids/lbm.cpp \
	src/fluids/navier_stokes.cpp \
	src/fluids/aerodynamics.cpp \
	src/thermo/gas.cpp \
	src/thermo/engine_sim.cpp \
	src/c_api/nogravity_c.cpp

OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/obj/%.o,$(CORE_SRCS))
STATIC_LIB := $(BUILD_DIR)/libnogravity.a
SHARED_LIB := $(BUILD_DIR)/libnogravity.$(SHARED_EXT)

TEST_BINS := \
	$(BUILD_DIR)/bin/test_math_dynamics \
	$(BUILD_DIR)/bin/test_fluids \
	$(BUILD_DIR)/bin/test_thermo_engine

EXAMPLE_BINS := \
	$(BUILD_DIR)/bin/car_wind_tunnel \
	$(BUILD_DIR)/bin/inline4_engine

.PHONY: all libs tests examples test clean

all: libs tests examples

libs: $(STATIC_LIB) $(SHARED_LIB)

tests: $(TEST_BINS)

examples: $(EXAMPLE_BINS)

$(BUILD_DIR)/obj/%.o: src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(STATIC_LIB): $(OBJS)
	@mkdir -p $(dir $@)
	ar rcs $@ $^

$(SHARED_LIB): $(OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(SHARED_FLAGS) $^ -o $@ $(LDFLAGS)

$(BUILD_DIR)/bin/test_%: tests/test_%.cpp $(STATIC_LIB)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $< $(STATIC_LIB) -o $@ $(LDFLAGS)

$(BUILD_DIR)/bin/%: examples/%.cpp $(STATIC_LIB)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $< $(STATIC_LIB) -o $@ $(LDFLAGS)

test: libs tests
	./$(BUILD_DIR)/bin/test_math_dynamics
	./$(BUILD_DIR)/bin/test_fluids
	./$(BUILD_DIR)/bin/test_thermo_engine
	python3 tests/test_c_api.py

clean:
	rm -rf $(BUILD_DIR)
