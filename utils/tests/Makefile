CC:=gcc
CXX:=g++
CXX_FLAGS:=-I. -I../.. -I/usr/local/Cellar/tinyxml2/9.0.0/include/ -L/usr/local/Cellar/tinyxml2/9.0.0/lib -ltinyxml2

TARGET:=urdf_test

PHONG:
urdf_test: urdf_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
