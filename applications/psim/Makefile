CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O3 -I. -I../..

TARGET:=psim_test cache_test

PHONG: $(TARGET)
psim_test: psim.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

cache_test: cache.cpp ../../logger/logger.cpp ../../utils/string_utils.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
