CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -g -I/usr/local/Cellar/python@3.11/3.11.4_1/Frameworks/Python.framework/Versions/3.11/include/python3.11 -I/usr/local/lib/python3.11/site-packages/pybind11/include -L/usr/local/Cellar/python@3.11/3.11.4_1/Frameworks/Python.framework/Versions/3.11/lib -lpython3.11
# CXX_FLAGS+=-Wall -pedantic -g -Wno-sign-compare -Wno-comment
TARGET:=autodiff_test friend_test

PHONG: $(TARGET)
# autodiff_test: autodiff_test.cpp ../expression.cpp ../base_function.cpp ../formula.cpp ../symbolic.cpp
# 	$(CXX) -o $@ $(CXX_FLAGS) $^

autodiff_test: autodiff_test.cpp ../symbolic/expression.cpp ../symbolic/symbolic.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

friend_test: friend_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
