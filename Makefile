# Reproduction entry points. See README.md.
SHELL := /bin/bash
PX4_DIR ?= $(CURDIR)/PX4-Autopilot
BUILD   ?= $(CURDIR)/build

.PHONY: all px4 test-law sitl-build clean

all: test-law px4

## Unit test of the controller cores against the Python reference (SPEC Sec. 3)
test-law:
	cmake -S controllers -B $(BUILD)/controllers -DCMAKE_BUILD_TYPE=Release -DPX4_DIR=$(PX4_DIR)
	cmake --build $(BUILD)/controllers -j
	cd $(BUILD)/controllers && ctest --output-on-failure

## PX4 SITL binary with the four controllers
px4:
	$(MAKE) -C $(PX4_DIR) px4_sitl

## Regenerate the Python reference CSVs (pack/sim_python copy in reference/)
reference:
	cd reference && python3 make_reference.py && python3 make_baseline_check.py

clean:
	rm -rf $(BUILD)
