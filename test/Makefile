CXX      ?= clang++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2 -I../main -I.

SRCS = IMUProcessor_test.cpp ../main/IMUProcessor.cpp

test: test_runner
	./test_runner

test_runner: $(SRCS) doctest.h ../main/IMUProcessor.h
	$(CXX) $(CXXFLAGS) -o $@ $(SRCS)

clean:
	rm -f test_runner

.PHONY: test clean
