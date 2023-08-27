CC:=gcc
CXX:=g++
CXX_FLAGS:=-std=c++17 -O2 -I. -I../.. -I/usr/local/Cellar/opencv/4.8.0_1/include/opencv4/ -L/usr/local/Cellar/opencv/4.8.0_1/lib -lopencv_calib3d -lopencv_core -lopencv_features2d -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab
# CXX_FLAGS+=-Wall -pedantic -g -Wno-sign-compare -Wno-comment
TARGET:=autodiff_test

PHONG: $(TARGET)
autodiff_test: autodiff_test.cpp ../expression.cpp ../base_function.cpp ../formula.cpp
	$(CXX) -o $@ $(CXX_FLAGS) $^

clean:
	rm ${TARGET}
