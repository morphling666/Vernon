#
# Cross Platform Makefile
# Compatible with MSYS2/MINGW, Ubuntu 14.04.1 and Mac OS X
#
# You will need GLFW (http://www.glfw.org):
# Linux:
#   apt-get install libglfw-dev
# Mac OS X:
#   brew install glfw
# MSYS2:
#   pacman -S --noconfirm --needed mingw-w64-x86_64-toolchain mingw-w64-x86_64-glfw
#

#CXX = g++
#CXX = clang++

EXE = robot_simulator
PROJECT_DIR = ../..
IMGUI_DIR = ../../external/imgui
GLAD_DIR = ../../external/glad
SOURCES = main.cpp editor.cpp
SOURCES += $(IMGUI_DIR)/imgui.cpp $(IMGUI_DIR)/imgui_demo.cpp $(IMGUI_DIR)/imgui_draw.cpp $(IMGUI_DIR)/imgui_tables.cpp $(IMGUI_DIR)/imgui_widgets.cpp
SOURCES += $(IMGUI_DIR)/backends/imgui_impl_glfw.cpp $(IMGUI_DIR)/backends/imgui_impl_opengl3.cpp
SOURCES += $(PROJECT_DIR)/arch/ui_system/window.cpp \
			$(PROJECT_DIR)/arch/ui_system/application.cpp \
			$(PROJECT_DIR)/arch/ui_system/device_input.cpp \
			$(PROJECT_DIR)/scene.cpp \
			$(PROJECT_DIR)/env.cpp \
			$(PROJECT_DIR)/render/Shader.cpp \
			$(PROJECT_DIR)/render/camera.cpp \
			$(PROJECT_DIR)/render/gbuffer.cpp \
			$(PROJECT_DIR)/render/prt.cpp \
			$(PROJECT_DIR)/render/mesh_render_pass.cpp \
			$(PROJECT_DIR)/render/render_pass.cpp \
			$(PROJECT_DIR)/render/render_graph.cpp \
			$(PROJECT_DIR)/render/texture.cpp \
			$(PROJECT_DIR)/render/light/light.cpp \
			$(PROJECT_DIR)/render/material/material.cpp \
			$(PROJECT_DIR)/render/material/pbr_precompute.cpp \
			$(PROJECT_DIR)/geometry/primitive.cpp \
			$(PROJECT_DIR)/geometry/object.cpp \
			$(PROJECT_DIR)/geometry/plane.cpp \
			$(PROJECT_DIR)/geometry/sphere.cpp \
			$(PROJECT_DIR)/geometry/cube.cpp \
			$(PROJECT_DIR)/geometry/cylinder.cpp \
			$(PROJECT_DIR)/geometry/mesh/polygon_mesh.cpp \
			$(PROJECT_DIR)/geometry/mesh/HalfEdge.cpp \
			$(PROJECT_DIR)/geometry/mesh/skin.cpp \
			$(PROJECT_DIR)/geometry/mesh/mesh_loader.cpp \
			$(PROJECT_DIR)/geometry/mesh/mesh.cpp \
			$(PROJECT_DIR)/geometry/voronoi/AVL.cpp \
			$(PROJECT_DIR)/geometry/voronoi/delaunay3D.cpp \
			$(PROJECT_DIR)/geometry/voronoi/voronoi.cpp \
			$(PROJECT_DIR)/logger/logger.cpp \
			$(PROJECT_DIR)/utils/utils.cpp \
			$(PROJECT_DIR)/utils/graph.cpp \
			$(PROJECT_DIR)/utils/transform.cpp \
			$(PROJECT_DIR)/utils/kdtree.cpp \
			$(PROJECT_DIR)/utils/octree.cpp \
			$(PROJECT_DIR)/utils/parallel.cpp \
			$(PROJECT_DIR)/utils/noise.cpp \
			$(PROJECT_DIR)/utils/perlin.cpp \
			$(PROJECT_DIR)/utils/perlin.cpp \
			$(PROJECT_DIR)/utils/samplealgorithm.cpp \
			$(PROJECT_DIR)/utils/marching_cubes.cpp \
			$(PROJECT_DIR)/utils/string_utils.cpp \
			$(PROJECT_DIR)/procedual_generator/terrain.cpp \
			$(PROJECT_DIR)/procedual_generator/erosion.cpp \
			$(PROJECT_DIR)/reflection/class_factory.cpp \
			$(PROJECT_DIR)/reflection/serialization.cpp \
			$(PROJECT_DIR)/robotics/urdf_loader.cpp \
			$(PROJECT_DIR)/robotics/robot.cpp \
			$(PROJECT_DIR)/physics_engine/multibody.cpp \
			$(PROJECT_DIR)/physics_engine/motion.cpp \
			$(PROJECT_DIR)/physics_engine/rigid_body.cpp \
			$(PROJECT_DIR)/physics_engine/fluid.cpp \
			$(PROJECT_DIR)/physics_engine/elastic_body.cpp \
			$(PROJECT_DIR)/physics_engine/rigid_body.cpp \
			$(PROJECT_DIR)/physics_engine/simulator.cpp \
			$(PROJECT_DIR)/physics_engine/physical_element.cpp \
			$(PROJECT_DIR)/physics_engine/kinematics/joint.cpp

OBJS = $(addsuffix .o, $(basename $(notdir $(SOURCES))))
UNAME_S := $(shell uname -s)
LINUX_GL_LIBS = -lGL

CXXFLAGS = -std=c++17 -I$(IMGUI_DIR) -I$(IMGUI_DIR)/backends -I$(PROJECT_DIR) -I/usr/local/Cellar/opencv/4.8.0_1/include/opencv4
CXXFLAGS += -g -O2 -Wall -Wformat -DPROJECT_DIR=$(PWD)/../..
#CXXFLAGS += -O3 -Wall -Wformat -DPROJECT_DIR=$(PWD)/../..
LIBS = -L/usr/local/Cellar/opencv/4.8.0_1/lib -lopencv_calib3d -lopencv_core -lopencv_features2d -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml  -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab
LIBS+= -L/Users/yuanxinyu/vcpkg/packages/tinyxml2_x64-osx/lib -ltinyxml2
LIBS+= -L/Users/yuanxinyu/vcpkg/packages/jsoncpp_x64-osx/lib -ljsoncpp
##---------------------------------------------------------------------
## OPENGL ES
##---------------------------------------------------------------------

## This assumes a GL ES library available in the system, e.g. libGLESv2.so
# CXXFLAGS += -DIMGUI_IMPL_OPENGL_ES2
# LINUX_GL_LIBS = -lGLESv2

##---------------------------------------------------------------------
## BUILD FLAGS PER PLATFORM
##---------------------------------------------------------------------

ifeq ($(UNAME_S), Linux) #LINUX
	ECHO_MESSAGE = "Linux"
	LIBS += $(LINUX_GL_LIBS) `pkg-config --static --libs glfw3`

	CXXFLAGS += `pkg-config --cflags glfw3`
	CFLAGS = $(CXXFLAGS)
endif

ifeq ($(UNAME_S), Darwin) #APPLE
	ECHO_MESSAGE = "Mac OS X"
	LIBS += -framework OpenGL -framework Cocoa -framework IOKit -framework CoreVideo
	LIBS += -L/usr/local/lib -L/opt/local/lib -L/opt/homebrew/lib
	#LIBS += -lglfw3
	LIBS += -lglfw

	CXXFLAGS += -I/usr/local/include -I/opt/local/include -I/opt/homebrew/include
	CFLAGS = $(CXXFLAGS)
endif

ifeq ($(OS), Windows_NT)
	ECHO_MESSAGE = "MinGW"
	LIBS += -lglfw3 -lgdi32 -lopengl32 -limm32

	CXXFLAGS += `pkg-config --cflags glfw3`
	CFLAGS = $(CXXFLAGS)
endif

##---------------------------------------------------------------------
## BUILD RULES
##---------------------------------------------------------------------

%.o:%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(IMGUI_DIR)/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(IMGUI_DIR)/backends/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/arch/ui_system/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/utils/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/logger/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/render/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/render/material/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/render/light/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/geometry/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/geometry/mesh/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/procedual_generator/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/geometry/voronoi/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/reflection/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/robotics/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/physics_engine/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

%.o:$(PROJECT_DIR)/physics_engine/kinematics/%.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $<

all: $(EXE)
	@echo Build complete for $(ECHO_MESSAGE)

$(EXE): $(OBJS)
	$(CXX) -o $@ $^ $(CXXFLAGS) $(LIBS)

clean:
	rm -f $(EXE) $(OBJS)