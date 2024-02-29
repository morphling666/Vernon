#include "material_widget.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/cube.h"
#include "geometry/mesh/triangle_mesh.h"
#include "geometry/plane.h"
#include "geometry/sphere.h"
#include "ui_material_editor.h"
#include <chrono>
using namespace Vernon;

void MaterialWidget::initializeGL() {

    initializeOpenGLFunctions();
    // glPointSize(5.0);
    VernonOpenGLBackend.glEnable(GL_DEPTH_TEST);
    VernonOpenGLBackend.glEnable(GL_LINE_SMOOTH);
    // glEnable(GL_CULL_FACE);
    // glCullFace(GL_BACK);

    glHint(GL_PERSPECTIVE_CORRECTION_HINT, GL_NICEST);
    QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
    QSurfaceFormat::setDefaultFormat(sf);
    if (scene) {
        scene->initScene();

        std::unique_ptr<PointLight> default_light(
            new PointLight(Eigen::Vector3f(10000, 10000, 10000), Eigen::Vector3f(0, 300, 300)));
        scene->AddLight(std::move(default_light));

        float z_near = 0.1f;
        float z_far = 1000.0f;
        // default camera
        std::unique_ptr<PerspectiveCamera> default_camera =
            std::make_unique<PerspectiveCamera>(Eigen::Vector3f(0.0f, 0.2f, 2.0f), Eigen::Vector3f::Zero());
        default_camera->setPerspective(45.0, width(), height(), z_near, z_far);
        scene->addCamera(std::move(default_camera), "Default Viewer");

        scene->setActiveCamera("Default Viewer");
        Render::RenderPassHandle forward_pass =
            scene->render_graph.buildPass<Render::ForwardRenderPass, const std::string_view &>("forward_pass");
        scene->render_graph.finalize();
        // shared_ptr<PolygonMesh> sphere = make_shared<PolygonMesh>("models/sphere/sphere.obj");
        std::shared_ptr<Geometry::PolygonMesh> sphere =
            std::make_shared<Geometry::PolygonMesh>("models/capsule/capsule.obj");
        sphere->moveCentroid(Eigen::Vector3f(0, 0, 0));
        sphere->scaleFromCentroid(Eigen::Vector3f(0.4, 0.4, 0.4));
        // shared_ptr<Sphere> sphere = make_shared<Sphere>(Eigen::Vector3f::Zero(), 0.4);

        scene->addObject(std::make_shared<Geometry::Object>(sphere));
    }
}

void MaterialWidget::setMaterial(const std::shared_ptr<Render::Material> &material) {
    std::dynamic_pointer_cast<Geometry::PolygonMesh>(scene->getObject(0))->applyMaterial(material);
    repaint();
}

void MaterialWidget::paintGL() {

    VernonOpenGLBackend.glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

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
