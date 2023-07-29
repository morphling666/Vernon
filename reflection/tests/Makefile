CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -I/usr/local/Cellar/jsoncpp/1.9.5/include -L/usr/local/Cellar/jsoncpp/1.9.5/lib -ljsoncpp

TARGET:=factory_test serialize_test refl_test

PHONG: $(TARGET)
factory_test: factory_test.cpp ../class_factory.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

serialize_test: serialize_test.cpp ../serialization.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

refl_test: refl_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
