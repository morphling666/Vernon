#include "material_widget.h"
#include "geometry/cube.h"
#include "geometry/mesh/triangle_mesh.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "ui_material_editor.h"
#include <chrono>
using namespace glm;
using namespace Vernon;

void MaterialWidget::initializeGL() {

    initializeOpenGLFunctions();
    glPointSize(5.0);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_LINE_SMOOTH);
    //    glEnable(GL_CULL_FACE);
    //    glCullFace(GL_BACK);

    glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
    QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
    QSurfaceFormat::setDefaultFormat(sf);
    if (scene) {
        scene->initScene();
        // shared_ptr<PolygonMesh> sphere = make_shared<PolygonMesh>("models/sphere/sphere.obj");
        shared_ptr<PolygonMesh> sphere = make_shared<PolygonMesh>("models/capsule/capsule.obj");
        sphere->moveCentroid(Eigen::Vector3f(0, 0, 0));
        sphere->sizeScale(Eigen::Vector3f(0.4, 0.4, 0.4));

        scene->AddObject(sphere);
    }
}

void MaterialWidget::setMaterial(std::shared_ptr<Vernon::Material> &material) {
    std::cout << "set material" << material << std::endl;
    scene->getObject(0)->applyMaterial(material);
    std::cout << "set material end" << std::endl;
    //    float fps = 30;
    //    double interval = 1000.0 / fps;
    //    double timestamp = 0;
    //    double prev_timpstamp = 0;
    //    while (true) {
    //        auto now = chrono::system_clock::now();
    //        auto ms =
    //            chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
    //        timestamp = ms.count();
    //        if (timestamp - prev_timpstamp >
    //            static_cast<unsigned long long>(interval)) {
    //            repaint();
    //            prev_timpstamp = timestamp;
    //        }
    //    }
    repaint();
}

void MaterialWidget::paintGL() {

    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (scene) {
        scene->render();
    }
}

void MaterialWidget::mousePressEvent(QMouseEvent *event) {}

void MaterialWidget::mouseReleaseEvent(QMouseEvent *event) {}

void MaterialWidget::mouseMoveEvent(QMouseEvent *event) {}

void MaterialWidget::wheelEvent(QWheelEvent *event) {}

void MaterialWidget::keyPressEvent(QKeyEvent *event) {}

void MaterialWidget::keyReleaseEvent(QKeyEvent *event) {}

MaterialWidget::~MaterialWidget() {}
