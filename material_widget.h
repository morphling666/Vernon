#ifndef MATERIAL_WIDGET
#define MATERIAL_WIDGET

#include "Scene.h"

#include <QFileDialog>
#include <QKeyEvent>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

QT_BEGIN_NAMESPACE
namespace Ui {
class MaterialEditor;
}
QT_END_NAMESPACE

class MaterialWidget : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit MaterialWidget(QWidget *parent = nullptr):
        QOpenGLWidget(parent) {
        scene.reset(new Vernon::Scene(width(), height()));
        scene->setCurrentWindow(this);
        setFocusPolicy(Qt::StrongFocus);
    }
    void setMaterial(std::shared_ptr<Vernon::Material> &material);
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void setUI(Ui::MaterialEditor *main_ui) { ui = main_ui; }
    Ui::MaterialEditor *getUI() { return ui; }
    void resizeGL(int w, int h) override { glViewport(0, 0, w, h); }
    ~MaterialWidget();
protected:
    Ui::MaterialEditor *ui;
    bool active = false;
    unsigned long long timestamp = 0;
    float time_stamp = 0.0f;
    unsigned long long prev_timpstamp = 0;
    std::unique_ptr<Vernon::Scene> scene;
    QPointF press_pos;
};

#endif
