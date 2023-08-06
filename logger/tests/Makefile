CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -I/usr/local/Cellar/tinyxml2/9.0.0/include/ -L/usr/local/Cellar/tinyxml2/9.0.0/lib -ltinyxml2

TARGET:=logger_test

PHONG: $(TARGET)
logger_test: logger_test.cpp ../logger.cpp ../../utils/string_utils.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
