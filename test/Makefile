# Host unit tests for HLK_LD2410 (no hardware needed).
#   make          build and run (at the default log level and with all logging compiled in)
#   make clean
# Without make:
#   g++ -std=gnu++11 -Istubs -I../src stubs/Arduino.cpp ../src/HLK_LD2410.cpp test_hlk_ld2410.cpp -o test_runner && ./test_runner

CXX ?= g++
CXXFLAGS ?= -std=gnu++11 -Wall -Wextra -g -O1
SOURCES = stubs/Arduino.cpp ../src/HLK_LD2410.cpp test_hlk_ld2410.cpp
HEADERS = stubs/Arduino.h testing.h ../src/HLK_LD2410.h

run: test_runner test_runner_verbose
	./test_runner
	./test_runner_verbose

test_runner: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -Istubs -I../src $(SOURCES) -o $@

# the same tests with all logging compiled in (_LOG_LEVEL 8)
test_runner_verbose: $(SOURCES) $(HEADERS)
	$(CXX) $(CXXFLAGS) -D_LOG_LEVEL=8 -Istubs -I../src $(SOURCES) -o $@

clean:
	rm -f test_runner test_runner.exe test_runner_verbose test_runner_verbose.exe

.PHONY: run clean
