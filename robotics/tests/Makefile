CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -I/usr/local/Cellar/tinyxml2/9.0.0/include/ -L/usr/local/Cellar/tinyxml2/9.0.0/lib -ltinyxml2

TARGET:=urdf_test

PHONG: $(TARGET)
urdf_test: urdf_test.cpp ../robot.cpp ../urdf_loader.cpp ../../utils/string_utils.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
