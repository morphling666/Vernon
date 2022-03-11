#include "MyOpenGLWidget.h"
#include <chrono>
using namespace glm;

void shaderInit(QOpenGLShaderProgram &shader, QString vert, QString frag) {
  bool success = shader.addShaderFromSourceFile(QOpenGLShader::Vertex, vert);
  if (!success) {
    qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shader.log();
    return;
  }

  success = shader.addShaderFromSourceFile(QOpenGLShader::Fragment, frag);
  if (!success) {
    qDebug() << "shaderProgram addShaderFromSourceFile failed!" << shader.log();
    return;
  }

  success = shader.link();
  if (!success) {
    qDebug() << "shaderProgram link failed!" << shader.log();
  }
}

void MyOpenGLWidget::initializeGL() {

  initializeOpenGLFunctions();
  glPointSize(10.0);
  glEnable(GL_DEPTH_TEST);
  QSurfaceFormat sf = QOpenGLContext::currentContext()->format();
  shaderInit(vertexShader, "./shaders/default_vertex.vert",
             "./shaders/default_vertex.frag");
  shaderInit(edgeShader, "./shaders/default_edge.vert",
             "./shaders/default_edge.frag");
  shaderInit(faceShader, "./shaders/default.vert", "./shaders/default.frag");
  shaderInit(sceneShader, "./shaders/scene.vert", "./shaders/scene.frag");
}

void MyOpenGLWidget::transformInit(QOpenGLShaderProgram &shader) {
  GLint projectionLoc = glGetUniformLocation(shader.programId(), "projection");
  GLint viewLoc = glGetUniformLocation(shader.programId(), "view");
  GLint modelLoc = glGetUniformLocation(shader.programId(), "model");
  glUniformMatrix4fv(projectionLoc, 1, GL_FALSE, glm::value_ptr(projection));
  glUniformMatrix4fv(viewLoc, 1, GL_FALSE, glm::value_ptr(view));
  glUniformMatrix4fv(modelLoc, 1, GL_FALSE, glm::value_ptr(rotate));
}

void MyOpenGLWidget::paintGL() {

  glClearColor(0.8f, 0.8f, 0.8f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  // cout<<"paint"<<endl;
  voro->genDVPair();

  sceneShader.bind();
  transformInit(sceneShader);
  scene->render_default();
  sceneShader.release();

  vertexShader.bind();
  transformInit(vertexShader);
  scene->render_vertex(vertexShader);
  voro->drawPoints(this, vertexShader);
  vertexShader.release();

  edgeShader.bind();
  transformInit(edgeShader);
  scene->render_edge(edgeShader);
  voro->draw(this, edgeShader);
  edgeShader.release();

  faceShader.bind();
  transformInit(faceShader);
  scene->render_face(faceShader);

  faceShader.release();
}

void MyOpenGLWidget::addObject(string &filename) {
  Triangle *obj = new Triangle(filename);
  scene->AddObject(obj);
  update();
}

void MyOpenGLWidget::setRenderMode(int mode) {
  scene->setRenderMode(mode);
  update();
}

void MyOpenGLWidget::reconstruct_mesh(std::string &points_cloud_file) {
  Triangle *obj = new Triangle();
  obj->reconstruct_mesh(points_cloud_file);
  scene->AddObject(obj);
  //    Triangle *obj1 = new Triangle();
  //    obj1->reconstruct_mesh(points_cloud_file);
  //    scene->AddObject(obj1);
  //    Triangle *obj2 = new Triangle();
  //    obj2->reconstruct_mesh(points_cloud_file);
  //    scene->AddObject(obj2);
  update();
}
void MyOpenGLWidget::get_uvmap() {
  scene->get_uv();
  update();
}

void MyOpenGLWidget::set_delaunay(bool is_displayed) {
  qDebug() << "set delaunay: " << is_displayed;
  voro->setDisplay(is_displayed, DELAUNAY);
  update();
}

void MyOpenGLWidget::set_voronoi(bool is_displayed) {
  qDebug() << "set voronoi: " << is_displayed;
  voro->setDisplay(is_displayed, VORONOI);
  update();
}

void MyOpenGLWidget::set_points_count(int count) {
  qDebug() << "set points number: " << count;
  voro->genRandomPoint(this, count);
  update();
}

void MyOpenGLWidget::set_smooth_level(int level, bool is_global) {
  scene->smooth(level, is_global);
  update();
}

void MyOpenGLWidget::set_level_of_detail(int level) {
  scene->genLOD(level);
  update();
}

void MyOpenGLWidget::generateCameraRotate() {
  rotate[0][0] = camera.u.x();
  rotate[0][1] = camera.u.y();
  rotate[0][2] = camera.u.z();
  rotate[1][0] = camera.v.x();
  rotate[1][1] = camera.v.y();
  rotate[1][2] = camera.v.z();
  rotate[2][0] = -camera.direction.x();
  rotate[2][1] = -camera.direction.y();
  rotate[2][2] = -camera.direction.z();
}

void MyOpenGLWidget::mousePressEvent(QMouseEvent *event) {
  if (event->button() == Qt::LeftButton) {
    press_pos = event->position();
    qDebug() << "press: " << press_pos.x() << ", " << press_pos.y();
  }
}

void MyOpenGLWidget::mouseMoveEvent(QMouseEvent *event) {
  if (event->buttons() == Qt::LeftButton) {
    QPointF offset = event->position() - press_pos;
    //        angleY += offset.x() / this->width();
    //        angleX += offset.y() / this->height();
    //        mat4x4 rot(1.0f);
    //        rot = glm::rotate(rot, angleY, vec3(0.0f, 1.0f, 0.0f));
    //        rot = glm::rotate(rot, angleX, vec3(1.0f, 0.0f, 0.0f));
    //        vec4 pos(camera.position.x(),
    //        camera.position.y(),camera.position.z(), 1.0f); pos = rot * pos;
    //        camera.position = Vector3f(pos.x,pos.y,pos.z);
    //        camera.direction = Vector3f(-pos.x, -pos.y, -pos.z).normalized();
    vec4 move(offset.x() * 2.0f / this->width(),
              offset.y() * 2.0f / this->height(), 0.0f, 1.0f);
    // move = glm::transpose(rotate) * move;
    vec4 dir(camera.direction.x(), camera.direction.y(), camera.direction.z(),
             1.0f);
    dir = glm::transpose(rotate) * dir;
    vec4 newdir(dir.x + move.x, dir.y + move.y, dir.z + move.z, 1.0f);
    newdir = rotate * glm::normalize(newdir);
    Vector3f newDir(newdir.x, newdir.y, newdir.z);
    camera.direction = newDir.normalized();
    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction);
    generateCameraRotate();
    press_pos = event->position();
    update();
  }
}

void MyOpenGLWidget::keyPressEvent(QKeyEvent *event) {
  int key = event->key();
  switch (key) {
  case Qt::Key_Y: {
    int times = 60;
    while (times) {
      auto now = chrono::system_clock::now();
      auto ms =
          chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());
      timestamp = ms.count();
      if (timestamp - prev_timpstamp > (unsigned long long)20) {
        scene->setMotion();
        repaint();
        --times;
        prev_timpstamp = timestamp;
      }
    }
    break;
  }
  case Qt::Key_W: {
    camera.position += move_rate * camera.direction;
    break;
  }
  case Qt::Key_A: {
    camera.position += move_rate * camera.u;
    break;
  }
  case Qt::Key_S: {
    camera.position -= move_rate * camera.direction;
    break;
  }
  case Qt::Key_D: {
    camera.position -= move_rate * camera.u;
    break;
  }
  case Qt::Key_Q: {
    camera.position += move_rate * camera.v;
    break;
  }
  case Qt::Key_E: {
    camera.position -= move_rate * camera.v;
    break;
  }
  default:
    qDebug() << "unsupported press";
    break;
  }
  view = glm::mat4(1.0f);
  view =
      glm::translate(view, glm::vec3(-camera.position.x(), -camera.position.y(),
                                     -camera.position.z()));
  generateCameraRotate();
  // cout<<rotate[0][0]<<" "<<rotate[0][1]<<" "<<rotate[0][2]<<endl;
  // view = lookAt(pos, at, up);
  update();
}

void MyOpenGLWidget::keyReleaseEvent(QKeyEvent *event) {
  if (event->key() == Qt::Key_E) {
    // qDebug() << "e released";
  }
  update();
}

void MyOpenGLWidget::wheelEvent(QWheelEvent *event) {
  camera.position.z() -= event->angleDelta().y() / 100.0f;
  view = glm::mat4(1.0f);
  view =
      glm::translate(view, glm::vec3(-camera.position.x(), -camera.position.y(),
                                     -camera.position.z()));
  update();
}

void MyOpenGLWidget::generate_sphere() {
  Triangle *obj = new Triangle();
  obj->generateShpere();
  scene->AddObject(obj);
  update();
}

MyOpenGLWidget::~MyOpenGLWidget() {
  delete scene;
  delete voro;
  // delete sphere;
}
