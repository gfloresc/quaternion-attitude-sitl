# Reproduction entry points. See README.md.
SHELL := /bin/bash
PX4_DIR ?= $(CURDIR)/PX4-Autopilot
BUILD   ?= $(CURDIR)/build

.PHONY: all px4 test-law matrix analysis figures video clean

all: test-law px4 matrix analysis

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

## Full scenario matrix (one SITL at a time; skips runs whose ULog exists)
matrix:
	python3 -W ignore scenarios/run_all.py
	python3 -W ignore scenarios/run_s2_rep.py

## Metrics (JSON + LaTeX tables) and figures (PDF, paper style)
analysis:
	python3 analysis/analyze_s1.py
	python3 analysis/analyze_s1.py --scenario s4
	-python3 analysis/analyze_s1.py --scenario s1_wind
	python3 analysis/analyze_s2.py
	python3 analysis/analyze_s2_rep.py
	python3 analysis/analyze_s3.py
	python3 analysis/analyze_s5.py
	python3 analysis/analyze_s6.py
	-python3 analysis/analyze_s3.py --scenario s3_top
	-python3 analysis/analyze_s2.py --scenario s2_cam
	python3 analysis/figures_s1.py
	python3 analysis/figures_s1.py --scenario s4
	python3 analysis/figures_s2.py
	python3 analysis/figures_s3.py
	python3 analysis/figures_s5.py
	python3 analysis/report_tables.py

## Video (see video/README.md)
video:
	$(MAKE) -C video

clean:
	rm -rf $(BUILD)
