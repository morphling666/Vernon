QT       += core gui opengl openglwidgets

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++11 debug_and_release

QMAKE_MACOSX_DEPLOYMENT_TARGET = 12.0
# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    MyOpenGLWidget.cpp \
    geometry/mesh/polygon_mesh.cpp \
    geometry/mesh/skin.cpp \
    geometry/mesh/triangle_mesh.cpp \
    geometry/mesh/voxel_mesh.cpp \
    geometry/sphere.cpp \
    geometry/object.cpp \
    geometry/cube.cpp \
    geometry/plane.cpp \
    geometry/curve.cpp \
    geometry/coordinate.cpp \
    geometry/mesh/mesh.cpp \
    geometry/mesh/gbuffer.cpp \
    geometry/mesh/tetrahedral_mesh.cpp \
    geometry/voronoi/voronoi.cpp \
    geometry/voronoi/AVL.cpp \
    main.cpp \
    mainwindow.cpp \
    Scene.cpp \
    render/Shader.cpp \
    render/render.cpp \
    render/material/pbr_precompute.cpp \
    render/texture.cpp \
    render/prt.cpp \
    render/material/material.cpp \
    render/light/light.cpp \
    physical_engine/motion.cpp \
    physical_engine/physical_element.cpp \
    physical_engine/rigid_body.cpp \
    physical_engine/cloth.cpp \
    physical_engine/elastic_body.cpp \
    physical_engine/fluid.cpp \
    utils/perlin.cpp \
    utils/quad_tree.cpp \
    utils/samplealgorithm.cpp \
    utils/utils.cpp \
    utils/BVH.cpp \
    utils/graph.cpp \
    utils/kdtree.cpp \
    utils/boundbox.cpp \
    utils/marching_cubes.cpp \
    utils/sphere_boundbox.cpp \
    utils/gltf.cpp \
    utils/base64.cpp \
    utils/octree.cpp \
    utils/vernon_test.cpp \
    animation/animation.cpp \
    procedual_generator/terrain.cpp \
    stroke/stroke.cpp \
    env.cpp \
    logger/logger.cpp

HEADERS += \
    MyOpenGLWidget.h \
    geometry/mesh/polygon_mesh.h \
    geometry/mesh/skin.h \
    geometry/mesh/triangle_mesh.h \
    geometry/mesh/voxel_mesh.h \
    geometry/sphere.h \
    geometry/voronoi/AVL.h \
    geometry/voronoi/voronoi.h \
    geometry/object.h \
    geometry/cube.h \
    geometry/plane.h \
    geometry/curve.h \
    geometry/coordinate.h \
    geometry/mesh/mesh.h \
    geometry/mesh/gbuffer.h \
    geometry/mesh/tetrahedral_mesh.h \
    geometry/mesh/HalfEdge.h \
    mainwindow.h \
    Scene.h \
    render/Shader.h \
    render/render.h \
    render/material/pbr_precompute.h \
    render/texture.h \
    render/material/material.h \
    render/light/light.h \
    render/prt.h \
    physical_engine/motion.h \
    physical_engine/physical_element.h \
    utils/perlin.h \
    utils/quad_tree.h \
    utils/sample_algorithm.h \
    utils/utils.h \
    utils/boundbox.h \
    utils/BVH.h \
    utils/graph.h \
    utils/kdtree.h \
    utils/marching_cubes.h \
    utils/octree.h \
    utils/sphere_boundbox.h \
    utils/gltf.h \
    utils/base64.h \
    utils/vernon_test.h \
    physical_engine/rigid_body.h \
    physical_engine/cloth.h \
    physical_engine/elastic_body.h \
    physical_engine/fluid.h \
    types/types.h \
    animation/animation.h \
    procedual_generator/terrain.h \
    stroke/stroke.h \
    env.h \
    logger/logger.h

FORMS += \
    mainwindow.ui

RESOURCES += theme/dark/darkstyle.qrc \
        theme/light/lightstyle.qrc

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
