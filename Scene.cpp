#include "MyOpenGLWidget.h"
#include "ui_mainwindow.h"
#include <iostream>
using namespace std;
using namespace glm;
using namespace Eigen;

void Scene::setCurrentWindow(MyOpenGLWidget *widget) { current_window = widget; }

void Scene::hitObject(QPointF &pos) {
    if(!objects.size())
        return;
    Object *obj = objects[0];
    Mesh *mesh = obj->get_mesh();
    Vector3f centroid = mesh->getCentriod();
    current_window->getUI()->pos_x->setValue(centroid.x());
    current_window->getUI()->pos_y->setValue(centroid.y());
    current_window->getUI()->pos_z->setValue(centroid.z());
    current_window->getUI()->scale_x->setValue(1.0);
    current_window->getUI()->scale_y->setValue(1.0);
    current_window->getUI()->scale_z->setValue(1.0);
    current_window->getUI()->angle_x->setValue(0.0);
    current_window->getUI()->angle_y->setValue(0.0);
    current_window->getUI()->angle_z->setValue(0.0);
}

void Scene::objectUpdate() {
    double x = current_window->getUI()->pos_x->value();
    double y = current_window->getUI()->pos_y->value();
    double z = current_window->getUI()->pos_z->value();
    double scale_x = current_window->getUI()->scale_x->value();
    double scale_y = current_window->getUI()->scale_y->value();
    double scale_z = current_window->getUI()->scale_z->value();
    double angle_x = current_window->getUI()->angle_x->value();
    double angle_y = current_window->getUI()->angle_y->value();
    double angle_z = current_window->getUI()->angle_z->value();
    Mesh *mesh = objects[0]->get_mesh();
    vector<Vector3f> points;
    mesh->getVertex(points);
    Vector3f centroid = mesh->getCentriod();
    if(abs(scale_x) < 1e-6)
        scale_x = 1.0;
    if(abs(scale_y) < 1e-6)
        scale_y = 1.0;
    if(abs(scale_z) < 1e-6)
        scale_z = 1.0;
    //cout<<scale_x<<" "<<scale_y<<" "<<scale_z<<endl;
    for(int i = 0; i < points.size(); ++i) {
        points[i].x() += (x - centroid.x());
        points[i].y() += (y - centroid.y());
        points[i].z() += (z - centroid.z());
        points[i].x() *= scale_x;
        points[i].y() *= scale_y;
        points[i].z() *= scale_z;
    }
    mesh->updateVertex(points);
}

void Scene::AddObject(Object *obj) {
    objects.emplace_back(obj);
    obj->addScene(this);
    bvh.clear();
    //bvh.buildBVHTree(objects);
}

void Scene::loadObject(std::string &objPath, objectType type) {
    if (type == POLY_MESH) {
        Triangle *obj = new Triangle(objPath);
        AddObject(obj);
    } else if (type == POINTS_CLOUD) {
        Triangle *obj = new Triangle();
        obj->reconstruct_mesh(objPath);
        AddObject(obj);
    }
}

void Scene::initScene() {
    Eigen::Vector3f pos(0, 20, 20);
    Eigen::Vector3f intensity(500, 500, 500);
    Light default_light(intensity, pos);
    AddLight(default_light);

    projection = glm::mat4(1.0f);
    camera.position = Eigen::Vector3f(0.0f, 0.2f, 1.0f);
    camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction);
    float ratio = 1.0f;
    projection = glm::perspective(glm::radians(45.0f), ratio, 0.1f, 100.0f);
    view = mat4x4(1.0f);
    vec3 camera_offset(-camera.position.x(), -camera.position.y(),
                       -camera.position.z());
    view = translate(view, camera_offset);
    model = mat4x4(1.0f);
    generateCameraRotate();
    QString vert = "./shaders/scene.vert";
    QString frag = "./shaders/scene.frag";
    sceneShader.shaderInit(vert, frag);
}

void Scene::generateCameraRotate() {
    model[0][0] = -camera.u.x();
    model[0][1] = -camera.u.y();
    model[0][2] = -camera.u.z();
    model[1][0] = camera.v.x();
    model[1][1] = camera.v.y();
    model[1][2] = camera.v.z();
    model[2][0] = -camera.direction.x();
    model[2][1] = -camera.direction.y();
    model[2][2] = -camera.direction.z();
}

void Scene::setRenderMode(int mode) {
    renderMode = mode;
    // cout<<renderMode<<endl;
}

void printMatrix(glm::mat4x4 &mat) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            cout << mat[i][j] << " ";
        }
        cout << endl;
    }
}

void Scene::updateCursorMove(QPointF &cur_pos, QPointF &prev_pos) {
    QPointF offset = cur_pos - prev_pos;
    vec4 move(offset.x() / screenWidth, offset.y() / screenHeight, 0.0f, 1.0f);
    move = glm::transpose(model) * move;
    vec4 dir(camera.direction.x(), camera.direction.y(), camera.direction.z(),
             1.0f);
    dir = glm::transpose(model) * dir;
    vec3 newdir(dir.x + move.x, dir.y + move.y, dir.z + move.z);
    newdir = glm::normalize(newdir);
    vec4 newdir4(newdir, 1.0f);
    newdir4 = model * glm::normalize(newdir4);
    Vector3f newDir(newdir4.x, newdir4.y, newdir4.z);
    camera.direction = newDir.normalized();
    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction).normalized();
    //    view = mat4x4(1.0f);
    //    vec3 camera_offset(-camera.position.x(), -camera.position.y(),
    //    -camera.position.z()); view = translate(view, camera_offset);
    generateCameraRotate();
    //    cout<<"dir:= "<<camera.direction<<endl;
    //    cout<<"u:= "<<camera.u<<endl;
    //    cout<<"v:= "<<camera.v<<endl;
    //    printMatrix(model);
    //    cout<<"--------------"<<endl;
}

void Scene::updateWheelMove(QPointF &delta) {
    camera.position += (delta.y() / 100.0) * camera.direction;
    view = mat4x4(1.0f);
    vec3 offset(-camera.position.x(), -camera.position.y(),
                -camera.position.z());
    view = translate(view, offset);
    generateCameraRotate();
}

void Scene::cameraMove(Direction dir, float move_rate) {
    switch (dir) {
    case FORWARD:
        camera.position += move_rate * camera.direction;
        break;
    case BACKWARD:
        camera.position -= move_rate * camera.direction;
        break;
    case LEFT:
        camera.position += move_rate * camera.u;
        break;
    case RIGHT:
        camera.position -= move_rate * camera.u;
        break;
    case UP:
        camera.position += move_rate * camera.v;
        break;
    case DOWN:
        camera.position -= move_rate * camera.v;
        break;
    }
    view = mat4x4(1.0f);
    vec3 offset(-camera.position.x(), -camera.position.y(),
                -camera.position.z());
    view = translate(view, offset);
    // generateCameraRotate();
}

void Scene::render_default() {
    if (!current_window)
        return;
    sceneShader.shaderBind();
    sceneShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                   "projection");
    sceneShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                   "model");
    sceneShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");
    unsigned int VBO, VAO;
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    GLfloat lines[12] = {0.0f};
    for (float z = -1.0f; z < 1.1f; z += 0.1f) {
        lines[0] = -1.0f;
        lines[2] = z;
        lines[3] = 1.0f;
        lines[5] = z;
        lines[6] = z;
        lines[8] = -1.0f;
        lines[9] = z;
        lines[11] = 1.0f;
        glBufferData(GL_ARRAY_BUFFER, sizeof(lines), lines, GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                              (void *)0);
        glEnableVertexAttribArray(0);
        glDrawArrays(GL_LINES, 0, 4);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    sceneShader.shaderRelease();
}

void Scene::get_uv() {
    if (!current_window)
        return;

    for (auto &obj : objects) {
        obj->get_uv();
    }
}

void Scene::smooth(int level, bool is_global) {
    if (!current_window)
        return;

    for (auto &obj : objects) {
        obj->smooth(level, is_global);
    }
}

void Scene::genLOD(int level) {
    if (!current_window)
        return;

    for (auto &obj : objects) {
        obj->genLOD(level);
    }
}

void Scene::render() {
    render_default();
    for (auto &obj : objects) {
        obj->render(renderMode);
    }
}

void Scene::initMotion(float fps) {
    motion.setFrame(fps);
    for(auto &obj : objects) {
        motion.addRigidObject(obj);
        obj->change_status(false);
    }
}

void Scene::resetMotion() { motion.reset(); }

void Scene::updateMotion() { motion.update(); }

Scene::~Scene() {
    for (auto &obj : objects) {
        delete obj;
    }
}
