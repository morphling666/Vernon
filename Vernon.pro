QT       += core gui opengl openglwidgets

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++11
# CONFIG += debug_and_release

QMAKE_MACOSX_DEPLOYMENT_TARGET = 12.0
# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    MyOpenGLWidget.cpp \
    main.cpp \
    mainwindow.cpp \
    Scene.cpp \
    animation/animation.cpp \
    procedual_generator/terrain.cpp \
    stroke/stroke.cpp \
    env.cpp \
    logger/logger.cpp \
    geometry/*.cpp \
    geometry/mesh/*.cpp \
    geometry/voronoi/*.cpp \
    render/*.cpp \
    render/material/*.cpp \
    render/light/*.cpp \
    physical_engine/*.cpp \
    utils/*.cpp

HEADERS += \
    MyOpenGLWidget.h \
    mainwindow.h \
    Scene.h \
    types/types.h \
    animation/animation.h \
    procedual_generator/terrain.h \
    stroke/stroke.h \
    env.h \
    logger/logger.h \
    geometry/*.h \
    geometry/mesh/*.h \
    geometry/voronoi/*.h \
    render/*.h \
    render/material/*.h \
    render/light/*.h \
    physical_engine/*.h \
    utils/*.h

FORMS += \
    mainwindow.ui

RESOURCES += theme/dark/darkstyle.qrc \
        theme/light/lightstyle.qrc

DESTDIR += ./bin
OBJECTS_DIR += ./qmake_build
#QMAKE_CXXFLAGS += -fsanitize=address -fno-omit-frame-pointer -g -O1
INCLUDEPATH += /usr/local/include
INCLUDEPATH += /usr/local/Cellar/opencv/4.5.5_3/include/opencv4/
INCLUDEPATH += /usr/local/Cellar/jsoncpp/1.9.5/include
LIBS+= -L/usr/local/Cellar/jsoncpp/1.9.5/lib -ljsoncpp
LIBS+=-L/usr/local/Cellar/opencv/4.5.5_3/lib -lopencv_calib3d -lopencv_core -lopencv_features2d -lopencv_flann -lopencv_highgui -lopencv_img_hash -lopencv_imgcodecs -lopencv_imgproc -lopencv_ml -lopencv_objdetect -lopencv_photo -lopencv_stitching -lopencv_superres -lopencv_video -lopencv_videostab
# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

DISTFILES += \
    shaders/coordinate.frag \
    shaders/coordinate.vert \
    shaders/cube_map.frag \
    shaders/cube_map.vert \
    shaders/default.frag \
    shaders/default.vert \
    shaders/default_edge.frag \
    shaders/default_edge.vert \
    shaders/default_vertex.frag \
    shaders/default_vertex.vert \
    shaders/scene.frag \
    shaders/scene.vert \
    shaders/shadow_map.frag \
    shaders/shadow_map.vert \
    shaders/gbuffer.frag \
    shaders/gbuffer.vert \
    shaders/ssr.frag \
    shaders/ssr.vert \
    shaders/geodesic.frag \
    shaders/geodesic.vert \
    shaders/stroke.frag \
    shaders/stroke.vert \
    shaders/edit_mode/shading_stroke.vert \
    shaders/edit_mode/shading_stroke.frag
