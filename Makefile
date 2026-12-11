# Amer Karim - truss solver
CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -pedantic
BUILD    := build
SRC      := src/truss.cpp
HDR      := include/truss.hpp

all: $(BUILD)/truss

$(BUILD)/truss: $(SRC) src/main.cpp $(HDR)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -Iinclude $(SRC) src/main.cpp -o $@

$(BUILD)/test_truss: tests/test_truss.cpp $(SRC) $(HDR)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -Iinclude $(SRC) tests/test_truss.cpp -o $@

test: $(BUILD)/test_truss
	./$(BUILD)/test_truss

demo: $(BUILD)/truss
	python3 tools/gen_demo.py

clean:
	rm -rf $(BUILD)

.PHONY: all test demo clean
