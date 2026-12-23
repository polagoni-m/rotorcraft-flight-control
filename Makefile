# Rotorcraft FCS build, test and coverage.
#   make lib        shared library used by the Python simulation (build/libfcs.so)
#   make test       C requirements-based unit tests
#   make coverage   clang >= 18 source-based coverage with MC/DC -> results/coverage.json
#   make results    full analysis + simulation pipeline -> results/
#   make check      everything CI runs

CC      ?= gcc
CLANG   ?= clang-18
PROFDATA ?= llvm-profdata-18
LLVMCOV ?= llvm-cov-18
PYTHON  ?= python3

SRC     := fcs/src/fcs.c fcs/src/fcs_voter.c fcs/src/fcs_filters.c fcs/src/fcs_modes.c fcs/src/fcs_law.c
TESTS   := fcs/test/test_main.c fcs/test/test_voter.c fcs/test/test_filters.c fcs/test/test_modes.c fcs/test/test_law.c
INC     := -Ifcs/include -Ifcs/src
WARN    := -std=c99 -Wall -Wextra -Wpedantic -Wshadow -Wdouble-promotion -Wcast-qual -Wstrict-prototypes -Werror

.PHONY: lib test coverage results check clean gains

lib: build/libfcs.so

build/libfcs.so: $(SRC) fcs/include/fcs.h fcs/include/fcs_gains.h fcs/src/fcs_internal.h
	@mkdir -p build
	$(CC) $(WARN) -O2 -fPIC -shared $(INC) $(SRC) -o $@ -lm

build/fcs_tests: $(SRC) $(TESTS) fcs/test/unit.h fcs/include/fcs_gains.h
	@mkdir -p build
	$(CC) $(WARN) -O0 -g $(INC) $(SRC) $(TESTS) -o $@ -lm

test: build/fcs_tests
	./build/fcs_tests

coverage:
	@mkdir -p build/cov
	$(CLANG) $(WARN) -O0 -fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc $(INC) $(SRC) $(TESTS) -o build/cov/fcs_tests_cov -lm
	LLVM_PROFILE_FILE=build/cov/fcs.profraw ./build/cov/fcs_tests_cov > build/cov/test_log.txt
	$(PROFDATA) merge -sparse build/cov/fcs.profraw -o build/cov/fcs.profdata
	$(LLVMCOV) report build/cov/fcs_tests_cov -instr-profile=build/cov/fcs.profdata -show-mcdc-summary $(SRC) | tee build/cov/report.txt
	$(LLVMCOV) show build/cov/fcs_tests_cov -instr-profile=build/cov/fcs.profdata -show-mcdc -show-branches=count $(SRC) > build/cov/show.txt
	$(LLVMCOV) export build/cov/fcs_tests_cov -instr-profile=build/cov/fcs.profdata -format=text $(SRC) > build/cov/export.json
	$(PYTHON) scripts/coverage_summary.py build/cov/export.json build/cov/show.txt results/coverage.json

gains:
	$(PYTHON) -m rfc.design

results: lib
	$(PYTHON) scripts/run_all.py

check: lib test coverage
	$(PYTHON) scripts/trace_matrix.py --check
	$(PYTHON) -m pytest -q

clean:
	rm -rf build
