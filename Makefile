.DEFAULT_GOAL := build

CMAKE ?= cmake
BUILD_DIR ?= build
BUILD_TYPE ?= Release
JOBS ?= 2
CMAKE_ARGS ?=

.PHONY: all buil build

all buil: build

# Configure on every invocation so source/CMake changes are picked up.
# Building the C libraries and CLI tools does not require Python.
build:
	@mkdir -p "$(BUILD_DIR)"
	@printf 'Building ERF (%s)...\n' '$(BUILD_TYPE)'
	@$(CMAKE) -S . -B "$(BUILD_DIR)" -DCMAKE_BUILD_TYPE=$(BUILD_TYPE) -DBUILD_TESTING=OFF -DFUSION_BUILD_APP=ON -DFUSION_BUILD_EMBEDDED_EXAMPLE=ON $(CMAKE_ARGS) > "$(BUILD_DIR)/configure.log" 2>&1 || { cat "$(BUILD_DIR)/configure.log"; exit 1; }
	@$(CMAKE) --build "$(BUILD_DIR)" --config $(BUILD_TYPE) --parallel $(JOBS) > "$(BUILD_DIR)/build.log" 2>&1 || { cat "$(BUILD_DIR)/build.log"; exit 1; }
	@printf 'Build OK: %s/bin/fusion_replay, %s/bin/fusion_cli\n' '$(BUILD_DIR)' '$(BUILD_DIR)'
