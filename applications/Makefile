CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I..

TARGET:=psim_test

PHONG: $(TARGET)
psim_test: psim.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
