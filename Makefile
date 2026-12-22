CXX ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra -Wpedantic -Werror

.PHONY: test clean
test: build/test_core
	./build/test_core

build/test_core: tests/test_core.cpp $(wildcard include/*.hpp)
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude tests/test_core.cpp -o $@

clean:
	rm -rf build

build/test_firmware: tests/test_firmware.cpp src/main.cpp $(wildcard include/*.hpp) $(wildcard tests/fake_arduino/*.h)
	mkdir -p build
	$(CXX) $(CXXFLAGS) -Iinclude -Itests/fake_arduino tests/test_firmware.cpp src/main.cpp -o $@

.PHONY: integration check
integration: build/test_firmware
	./build/test_firmware

check: test integration
