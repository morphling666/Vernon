CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O3 -g -I. -I../.. -I/usr/local/Cellar/opencv/4.8.0_1/include/opencv4/ -L/usr/local/Cellar/opencv/4.8.0_1/lib -lopencv_calib3d -lopencv_core -lopencv_features2d -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab

TARGET:=eigen_test bvh_test graph_test base64_test boundbox_test string_utils_test transform_test view_field_test thread_pool_test spatial_hashing_test memento_test tree_system_test

PHONG: $(TARGET)
eigen_test: eigen_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

bvh_test: bvh_test.cpp ../parallel.cpp ../utils.cpp ../../arch/ecs/component.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

graph_test: graph_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

base64_test: base64_test.cpp ../base64.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

boundbox_test: boundbox_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

string_utils_test: string_utils_test.cpp ../string_utils.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

transform_test: transform_test.cpp ../utils.cpp ../transform.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

view_field_test: view_field_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

thread_pool_test: thread_pool_test.cpp ../parallel.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

spatial_hashing_test: spatial_hashing_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

memento_test: memento_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

tree_system_test: tree_system_test.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
