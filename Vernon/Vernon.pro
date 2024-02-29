QT       += core gui opengl openglwidgets

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++17
# CONFIG += debug
# CONFIG += debug_and_release
ICON = assets/vernon.icns

QMAKE_MACOSX_DEPLOYMENT_TARGET = 13.0
# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0
DEFINES += USE_QT_BACKEDN
DEFINES += PROJECT_DIR=$$PWD

SOURCES += \
    main.cpp \
    editor/*.cpp \
    editor/component/*.cpp \
    editor/material_editor/*.cpp \
    scene.cpp \
    main_editor_proxy.cpp \
    animation/animation.cpp \
    stroke/stroke.cpp \
    env.cpp \
    logger/logger.cpp \
    geometry/*.cpp \
    geometry/algorithm/*.cpp \
    geometry/common/*.cpp \
    geometry/mesh/*.cpp \
    geometry/voronoi/*.cpp \
    render/*.cpp \
    render/material/*.cpp \
    render/light/*.cpp \
    physics_engine/*.cpp \
    physics_engine/kinematics/*.cpp \
    robotics/*.cpp \
    procedual_generator/*.cpp \
    reflection/*.cpp \
    utils/*.cpp \
    math/symbolic/*.cpp \
    arch/ecs/*.cpp

HEADERS += \
    editor/*.h \
    editor/component/*.h \
    editor/material_editor/*.h \
    backends/OpenGL/*.h \
    scene.h \
    main_editor_proxy.h \
    types/types.h \
    animation/animation.h \
    stroke/stroke.h \
    env.h \
    logger/logger.h \
    geometry/*.h \
    geometry/algorithm/*.h \
    geometry/common/*.h \
    geometry/mesh/*.h \
    geometry/voronoi/*.h \
    render/*.h \
    render/material/*.h \
    render/light/*.h \
    physics_engine/*.h \
    physics_engine/kinematics/*.h \
    robotics/*.h \
    procedual_generator/*.h \
    reflection/*.h \
    utils/*.h \
    math/symbolic/*.h \
    arch/ecs/*.h

FORMS += \
    editor/main_editor.ui \
    editor/main_editor_window.ui \
    editor/material_editor/material_editor.ui

RESOURCES += assets/theme/dark/darkstyle.qrc \
        assets/theme/light/lightstyle.qrc

DESTDIR += ./bin
OBJECTS_DIR += ./qmake_build
# QMAKE_CXXFLAGS += -fsanitize=address -fno-omit-frame-pointer -g -O1
macx {
# macx compile param
QMAKE_CXXFLAGS += -O3 -g
INCLUDEPATH += /usr/local/include
INCLUDEPATH += /usr/local/Cellar/opencv/4.9.0_3/include/opencv4/
INCLUDEPATH += /usr/local/Cellar/jsoncpp/1.9.5/include
INCLUDEPATH += /usr/local/Cellar/tinyxml2/10.0.0/include
INCLUDEPATH += /usr/local/Cellar/python@3.11/3.11.4_1/Frameworks/Python.framework/Versions/3.11/include/python3.11
INCLUDEPATH += /usr/local/lib/python3.11/site-packages/pybind11/include

LIBS+= -L/usr/local/Cellar/python@3.11/3.11.4_1/Frameworks/Python.framework/Versions/3.11/lib -lpython3.11
LIBS+= -L/usr/local/Cellar/tinyxml2/10.0.0/lib -ltinyxml2
LIBS+= -L/usr/local/Cellar/jsoncpp/1.9.5/lib -ljsoncpp
LIBS+=-L/usr/local/Cellar/opencv/4.9.0_3/lib -lopencv_calib3d -lopencv_core -lopencv_features2d \
    -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml \
    -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab
}
wasm {
# QMAKE_LFLAGS += -s USE_WEBGL2=1 -s FULL_ES3=1
QMAKE_LFLAGS += -s USE_WEBGL2=1 -s FULL_ES3=1
INCLUDEPATH += /usr/local/include
INCLUDEPATH += /usr/local/Cellar/opencv/4.9.0_3/include/opencv4/
INCLUDEPATH += /Users/yuanxinyu/vcpkg/packages/jsoncpp_x64-osx/include
INCLUDEPATH += /Users/yuanxinyu/vcpkg/packages/tinyxml2_x64-osx/include

LIBS+= -L/Users/yuanxinyu/vcpkg/packages/tinyxml2_x64-osx/lib -ltinyxml2
LIBS+= -L/Users/yuanxinyu/vcpkg/packages/jsoncpp_x64-osx/lib -ljsoncpp
LIBS+=-L/usr/local/Cellar/opencv/4.9.0_3/lib -lopencv_calib3d -lopencv_core -lopencv_features2d \
    -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml \
    -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab \
    -lopencv_ximgproc
}
unix:!macx {
# linux compile param
}

win32 {
# windows compile param
QMAKE_CXXFLAGS += -fpermissive
INCLUDEPATH += C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\VC\Tools\MSVC\14.27.29110\include
INCLUDEPATH += C:\Users\12825\vcpkg\installed\x64-windows\include

LIBS+= -L C:\Users\12825\vcpkg\installed\x64-windows\lib -ltinyxml2
LIBS+= -L C:\Users\12825\vcpkg\installed\x64-windows\lib -ljsoncpp
LIBS+=-L C:\Users\12825\vcpkg\installed\x64-windows\lib -lopencv_calib3d4 -lopencv_core4 -lopencv_features2d4 \
    -lopencv_flann4 -lopencv_highgui4 -lopencv_imgcodecs4 -lopencv_imgproc4 -lopencv_ml4 \
    -lopencv_objdetect4 -lopencv_photo4 -lopencv_stitching4 -lopencv_video4 -lopencv_videoio4
}
# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

DISTFILES += \
    editor/test_editor.qml \
    reflection/tests/*.cpp \
    logger/tests/*.cpp \
    utils/tests/*.cpp \
    robotics/tests/*.cpp \
    shaders/*.vert \
    shaders/*.frag \
    shaders/highlight/*.vert \
    shaders/highlight/*.frag \
    shaders/edit_mode/*.vert \
    shaders/edit_mode/*.frag \
    shaders/terrain/*.vert \
    shaders/terrain/*.frag \
    shaders/polyhedron/*.vert \
    shaders/polyhedron/*.frag
