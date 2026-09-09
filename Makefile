CXX      ?= clang++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude

BINS := build/run_drop build/run_hover build/run_landing \
        build/run_nav build/run_vision build/run_safety \
        build/run_eval build/run_demo

.PHONY: all dirs test demo eval clean

all: $(BINS)

dirs:
	@mkdir -p build artifacts docs

build/%: src/%.cpp include/phoenix/*.hpp | dirs
	$(CXX) $(CXXFLAGS) $< -o $@

test: all
	build/run_drop
	build/run_hover
	build/run_landing
	build/run_nav
	build/run_vision
	build/run_safety
	build/run_demo

eval: build/run_eval
	build/run_eval

clean:
	rm -rf build
	rm -f artifacts/*.csv artifacts/EVAL_REPORT.md

demo: build/run_demo
	build/run_demo
