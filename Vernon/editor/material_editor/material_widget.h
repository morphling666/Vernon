#ifndef MATERIAL_WIDGET
#define MATERIAL_WIDGET

#include "scene/scene.h"

#include <QFileDialog>
#include <QKeyEvent>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>

QT_BEGIN_NAMESPACE
namespace Ui {
class MaterialEditor;
}
QT_END_NAMESPACE

class MaterialWidget : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit MaterialWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
        scene = std::make_unique<vernon::Scene>(this);
        setFocusPolicy(Qt::StrongFocus);
    }
    void setMaterial(const std::shared_ptr<vernon::render::Material> &material);
    void initializeGL() override;
    void paintGL() override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;
    void resizeGL(int w, int h) override { glViewport(0, 0, w, h); }
    ~MaterialWidget();

protected:
    bool active = false;
    unsigned long long timestamp = 0;
    float time_stamp = 0.0f;
    unsigned long long prev_timpstamp = 0;
    std::unique_ptr<vernon::Scene> scene;
    QPointF press_pos;
};

#endif
