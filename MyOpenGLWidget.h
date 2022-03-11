#ifndef MYOPENGLWIDGET_H
#define MYOPENGLWIDGET_H

#include "Scene.h"
#include "basic_shape/triangle.h"
#include "utils/graph.h"
#include "utils/kdtree.h"
#include "utils/marching_cubes.h"
#include "voronoi/voronoi.h"
#include <QFileDialog>
#include <QKeyEvent>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class MyOpenGLWidget : public QOpenGLWidget, protected QOpenGLFunctions {
public:
  explicit MyOpenGLWidget(QWidget *parent = nullptr) : QOpenGLWidget(parent) {
    scene = new Scene(width(), height());
    scene->setCurrentWindow(this);
    voro = new Voronoi();
    setFocusPolicy(Qt::StrongFocus);
    projection = glm::mat4(1.0f);
    // float ratio = (float)this->width() / this->height();
    camera.position = Eigen::Vector3f(0.0f, 0.2f, 3.0f);
    camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction);

    float ratio = 1.0f;
    projection = glm::perspective(glm::radians(45.0f), ratio, 0.1f, 100.0f);
    // projection = glm::frustum(-1.0f, 1.0f, -1.0f, 1.0f, 0.1f, 100.0f);
    view = glm::mat4(1.0f);
    view = glm::translate(view,
                          glm::vec3(-camera.position.x(), -camera.position.y(),
                                    -camera.position.z()));
    rotate = glm::mat4(1.0f);
    generateCameraRotate();
    Eigen::Vector3f pos(0, 20, 20);
    Eigen::Vector3f intensity(500, 500, 500);

    Light default_light(intensity, pos);
    scene->AddLight(default_light);
  }
  void transformInit(QOpenGLShaderProgram &shader);
  void initializeGL() override;
  void paintGL() override;
  void mousePressEvent(QMouseEvent *event) override;
  void mouseMoveEvent(QMouseEvent *event) override;
  void wheelEvent(QWheelEvent *event) override;
  void keyPressEvent(QKeyEvent *event) override;
  void keyReleaseEvent(QKeyEvent *event) override;
  void addObject(string &filename);
  void setRenderMode(int mode);
  void reconstruct_mesh(std::string &points_cloud_file);
  void get_uvmap();
  void set_delaunay(bool is_displayed);
  void set_voronoi(bool is_displayed);
  void set_points_count(int count);
  void set_smooth_level(int level, bool is_global);
  void set_level_of_detail(int level);
  void generate_sphere();
  void resizeGL(int w, int h) override { glViewport(0, 0, w, h); }
  ~MyOpenGLWidget();

private:
  void generateCameraRotate();
  // QOpenGLShaderProgram shaderProgram;
  QOpenGLShaderProgram sceneShader;
  QOpenGLShaderProgram vertexShader;
  QOpenGLShaderProgram edgeShader;
  QOpenGLShaderProgram faceShader;
  bool active = false;
  unsigned long long timestamp = 0;
  unsigned long long prev_timpstamp = 0;
  Scene *scene;
  Voronoi *voro;
  QPointF press_pos;
  Camera camera;
  float move_rate = 0.1f;
  glm::mat4x4 projection;
  glm::mat4x4 view;
  glm::mat4x4 rotate;
  float angleX = 0.0f;
  float angleY = 0.0f;
};

#endif // MYOPENGLWIDGET_H
