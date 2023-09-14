CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -g 
# CXX_FLAGS+=-Wall -pedantic -g -Wno-sign-compare -Wno-comment
TARGET:=autodiff_test friend_test

PHONG: $(TARGET)
autodiff_test: autodiff_test.cpp ../expression.cpp ../base_function.cpp ../formula.cpp ../symbolic.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

friend_test: friend_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
