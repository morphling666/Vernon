#include "MyOpenGLWidget.h"
#include "ui_mainwindow.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace glm;
using namespace Eigen;

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Vector3f &normal, Vector3f &middle, Ray &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    Intersection sect = scene->intersectionWithObject(ray);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Vector3f &normal, Ray &ray) {
    float diffuse = ray.direction.dot(normal);
    if (diffuse < 0.0)
        return 0.0;
    //    Intersection sect = scene->intersectionWithObject(ray);
    //    if(sect.is_hit) {
    //        return 0.0f;
    //    }
    return diffuse;
}

Intersection Scene::intersectionWithObject(Ray &ray) {
    return bvh.rayIntersection(ray);
}

void Scene::setCurrentWindow(MyOpenGLWidget *widget) {
    current_window = widget;
}

void Scene::hitObject(QPointF &pos) {
    glm::vec4 screen_pos;
    screen_pos.x = (pos.x() - (current_window->width() >> 1)) /
                   (current_window->width() >> 1);
    screen_pos.y = -(pos.y() - (current_window->height() >> 1)) /
                   (current_window->height() >> 1);
    screen_pos.z = 0.01f;
    screen_pos.w = 1.0f;
    glm::vec4 world_pos = glm::inverse(projection * view) * screen_pos;

    Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                      world_pos.z / world_pos.w);
    if (!objects.size()) {
        selected_objects = NULL;
        return;
    }
    Vector3f dir = (position - camera.position).normalized();
    // cout << dir << endl;
    // Ray ray(position, camera.direction);
    Ray ray(camera.position, dir);
    if ((selected_objects = bvh.intersectionWithObject(ray)) == NULL)
        return;
    Mesh *mesh = selected_objects->get_mesh();
    Vector3f centroid = mesh->getCentriod();
    // cout << "centroid=" << centroid << endl;
    current_window->getUI()->pos_x->setValue(centroid.x());
    current_window->getUI()->pos_y->setValue(centroid.y());
    current_window->getUI()->pos_z->setValue(centroid.z());
    current_window->getUI()->scale_x->setValue(1.0);
    current_window->getUI()->scale_y->setValue(1.0);
    current_window->getUI()->scale_z->setValue(1.0);
    current_window->getUI()->angle_x->setValue(0.0);
    current_window->getUI()->angle_y->setValue(0.0);
    current_window->getUI()->angle_z->setValue(0.0);
    current_window->getUI()->freezed->setChecked(
        selected_objects->is_freezed());
    current_window->getUI()->colidable->setChecked(
        selected_objects->is_colidable());
}

void Scene::objectUpdate() {
    if (!selected_objects)
        return;
    double x = current_window->getUI()->pos_x->value();
    double y = current_window->getUI()->pos_y->value();
    double z = current_window->getUI()->pos_z->value();
    double scale_x = current_window->getUI()->scale_x->value();
    double scale_y = current_window->getUI()->scale_y->value();
    double scale_z = current_window->getUI()->scale_z->value();
    double angle_x = current_window->getUI()->angle_x->value();
    double angle_y = current_window->getUI()->angle_y->value();
    double angle_z = current_window->getUI()->angle_z->value();
    Mesh *mesh = selected_objects->get_mesh();
    bool colide = current_window->getUI()->colidable->isChecked();
    bool freeze = current_window->getUI()->freezed->isChecked();
    selected_objects->change_status(colide, freeze);
    vector<Vector3f> points;
    mesh->getVertex(points);
    Vector3f centroid = mesh->getCentriod();

    for (int i = 0; i < points.size(); ++i) {
        points[i].x() += (x - centroid.x());
        points[i].y() += (y - centroid.y());
        points[i].z() += (z - centroid.z());
        points[i].x() *= scale_x;
        points[i].y() *= scale_y;
        points[i].z() *= scale_z;
    }
    mesh->updateVertex(points);
    bvh.clear();
    bvh.buildBVHTree(objects);
}

void Scene::deleteObject(Object *obj) {}

void Scene::loadGLTFScene(string &filename) {
    fstream gltf(filename);
    if (!gltf.is_open()) {
        cerr << filename << " is not found!" << endl;
        return;
    }
}

void Scene::AddObject(Object *obj) {
    objects.emplace_back(obj);
    obj->addScene(this);
    bvh.clear();
    bvh.buildBVHTree(objects);

    vector<Vector3f> normals;
    vector<Vector3f> vertex;
    obj->get_mesh()->getNormal(normals);
    obj->get_mesh()->getVertex(vertex);
    BRDF brdf;
    brdf.setScene(this);
    light_transport_coeff[obj->get_mesh()] =
        prt.PrecomputeLightTransportSH(normals, vertex, brdf);
    obj->get_mesh()->updateRenderBuffer(AMBIENT_UPDATE);

    // prt.PrecomputeGlossyLightTransportSH(normals, vertex, brdf);
    // light_transport_coeff[obj->get_mesh()] = prt.evalLightTransport(normals,
    // vertex, camera.position);
}

mat4 setTransform(float t_x, float t_y, float t_z, float s_x, float s_y,
                  float s_z, float r_x, float r_y, float r_z) {
    mat4 trans(1.0);
    mat4 sc(1.0);
    mat4 rot(1.0);
    trans = glm::translate(trans, vec3(t_x, t_y, t_z));
    sc = glm::scale(sc, vec3(s_x, s_y, s_z));
    rot = glm::rotate(rot, r_x, vec3(1.0, 0.0, 0.0));
    rot = glm::rotate(rot, r_y, vec3(0.0, 1.0, 0.0));
    rot = glm::rotate(rot, r_z, vec3(1.0, 0.0, 1.0));
    return trans * rot * sc;
}

void Scene::loadObject(std::string &objPath, objectType type) {
    ifstream file(objPath);
    if (!file.is_open()) {
        cerr << "object file " << objPath << " open failed" << endl;
        return;
    }
    file.close();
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
    // default light
    //    Eigen::Vector3f pos(0, 80, 80);
    //    Eigen::Vector3f intensity(5000, 5000, 5000);
    //    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // cave light
    //    Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
    //    Eigen::Vector3f radiance(20, 20, 20);
    //    Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
    //    unique_ptr<DirectionalLight> default_light(
    //        new DirectionalLight(radiance, lightDir, pos));
    // pbr light
    Eigen::Vector3f pos(100, 0, 100);
    Eigen::Vector3f radiance(10, 10, 10);
    Eigen::Vector3f lightDir(0, 0, -1);
    unique_ptr<DirectionalLight> default_light(
        new DirectionalLight(radiance, lightDir, pos));
    // Light default_light(intensity, pos);
    AddLight(std::move(default_light));

    projection = glm::mat4(1.0f);
    // default camera
    camera.position = Eigen::Vector3f(0.0f, 0.2f, 1.0f);
    camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    // cave camera
    //    camera.position = Eigen::Vector3f(4.18927, 1.0313, 2.07331);
    //    Eigen::Vector3f target(2.92191, 0.98, 1.55037);
    //    camera.direction = (target - camera.position).normalized();
    // pbr camera
    //    camera.position = Eigen::Vector3f(0.0f, 80, 300);
    //    camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction);

    float ratio = current_window->width() / current_window->height();
    projection = glm::perspective(glm::radians(45.0f), ratio, 0.01f, 1000.0f);

    translation = mat4x4(1.0f);
    translation = glm::translate(translation, glm::vec3(-camera.position.x(),
                                                        -camera.position.y(),
                                                        -camera.position.z()));
    rotation = mat4x4(1.0f);
    generateCameraRotate();
    view = rotation * translation;

    vector<std::string> faces{
        "models/cubemap/Skybox/skybox/right.jpg",
        "models/cubemap/Skybox/skybox/left.jpg",
        "models/cubemap/Skybox/skybox/top.jpg",
        "models/cubemap/Skybox/skybox/bottom.jpg",
        "models/cubemap/Skybox/skybox/front.jpg",
        "models/cubemap/Skybox/skybox/back.jpg",
    };
    //    vector<std::string> faces{
    //        "models/cubemap/Skybox/posx.jpg",
    //        "models/cubemap/Skybox/negx.jpg",
    //        "models/cubemap/Skybox/posy.jpg",
    //        "models/cubemap/Skybox/negy.jpg",
    //        "models/cubemap/Skybox/posz.jpg",
    //        "models/cubemap/Skybox/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/Indoor/posx.jpg",
    //        "models/cubemap/Indoor/negx.jpg",
    //        "models/cubemap/Indoor/posy.jpg",
    //        "models/cubemap/Indoor/negy.jpg",
    //        "models/cubemap/Indoor/posz.jpg",
    //        "models/cubemap/Indoor/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/GraceCathedral/posx.jpg",
    //        "models/cubemap/GraceCathedral/negx.jpg",
    //        "models/cubemap/GraceCathedral/posy.jpg",
    //        "models/cubemap/GraceCathedral/negy.jpg",
    //        "models/cubemap/GraceCathedral/posz.jpg",
    //        "models/cubemap/GraceCathedral/negz.jpg",
    //    };
    //    vector<std::string> faces{
    //        "models/cubemap/CornellBox/posx.jpg",
    //        "models/cubemap/CornellBox/negx.jpg",
    //        "models/cubemap/CornellBox/posy.jpg",
    //        "models/cubemap/CornellBox/negy.jpg",
    //        "models/cubemap/CornellBox/posz.jpg",
    //        "models/cubemap/CornellBox/negz.jpg",
    //    };
    Texture texture;
    envTextureId = texture.loadCubeMapTexture(faces);
    texture.loadCubeMapPixels(faces, env_pixels);
    env_wh = texture.getCubeMapWH(faces);
    prt.init(env_wh.first, env_wh.second);
    light_coeff =
        prt.PrecomputeCubemapSH(env_wh.first, env_wh.second, env_pixels);
    QString vert = "./shaders/scene.vert";
    QString frag = "./shaders/scene.frag";
    sceneShader.shaderInit(vert, frag);
    vert = "./shaders/shadow_map.vert";
    frag = "./shaders/shadow_map.frag";
    shadowShader.shaderInit(vert, frag);
    vert = "./shaders/cube_map.vert";
    frag = "./shaders/cube_map.frag";
    envShader.shaderInit(vert, frag);
    vert = "./shaders/gbuffer.vert";
    frag = "./shaders/gbuffer.frag";
    gbufferShader.shaderInit(vert, frag);
    // pbr test
    //    string filename = "models/pbr/Eu.png";
    //    PBRPrecompute::preComputeEnergy(filename, 128);
    //    filename = "models/pbr/Eavg.png";
    //    PBRPrecompute::preComputeEnergyAverage(filename, 128);
    //    string name = "models/ball/ball.gltf";
    //    GLTF gltf;
    //    gltf.loadGLTF(name);
    //    gltf.addToScene(this);
    //    int i = 0;
    //    mat4 tra = setTransform(180, 60, 0, 180, 180, 180, 0, M_PI, 0);
    //    for (i; i < objects.size(); ++i) {
    //        objects[i]->get_mesh()->materials["MetaDefaultMaterial"]->roughness
    //        =
    //            0.15;
    //        objects[i]->get_mesh()->model *= tra;
    //    }
    //    gltf.loadGLTF(name);
    //    gltf.addToScene(this);
    //    tra = setTransform(100, 60, 0, 180, 180, 180, 0, M_PI, 0);
    //    for (i; i < objects.size(); ++i) {
    //        objects[i]->get_mesh()->materials["MetaDefaultMaterial"]->roughness
    //        =
    //            0.35;
    //        objects[i]->get_mesh()->model *= tra;
    //    }
    //    gltf.loadGLTF(name);
    //    gltf.addToScene(this);
    //    tra = setTransform(20, 60, 0, 180, 180, 180, 0, M_PI, 0);
    //    for (i; i < objects.size(); ++i) {
    //        objects[i]->get_mesh()->materials["MetaDefaultMaterial"]->roughness
    //        =
    //            0.55;
    //        objects[i]->get_mesh()->model *= tra;
    //    }
    //    gltf.loadGLTF(name);
    //    gltf.addToScene(this);
    //    tra = setTransform(-60, 60, 0, 180, 180, 180, 0, M_PI, 0);
    //    for (i; i < objects.size(); ++i) {
    //        objects[i]->get_mesh()->materials["MetaDefaultMaterial"]->roughness
    //        =
    //            0.75;
    //        objects[i]->get_mesh()->model *= tra;
    //    }
    //    gltf.loadGLTF(name);
    //    gltf.addToScene(this);
    //    tra = setTransform(-140, 60, 0, 180, 180, 180, 0, M_PI, 0);
    //    for (i; i < objects.size(); ++i) {
    //        objects[i]->get_mesh()->materials["MetaDefaultMaterial"]->roughness
    //        =
    //            0.95;
    //        objects[i]->get_mesh()->model *= tra;
    //    }
}

void Scene::generateCameraRotate() {
    rotation[0][0] = -camera.u.x();
    rotation[0][1] = camera.v.x();
    rotation[0][2] = -camera.direction.x();
    rotation[1][0] = -camera.u.y();
    rotation[1][1] = camera.v.y();
    rotation[1][2] = -camera.direction.y();
    rotation[2][0] = -camera.u.z();
    rotation[2][1] = camera.v.z();
    rotation[2][2] = -camera.direction.z();
}

void Scene::setRenderMode(int mode) {
    renderMode = mode;
    // cout<<renderMode<<endl;
}

void printMatrix(glm::mat4x4 mat) {
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            cout << mat[i][j] << " ";
        }
        cout << endl;
    }
}

void Scene::updateCursorMove(QPointF &cur_pos, QPointF &prev_pos) {
    QPointF offset = cur_pos - prev_pos;
    vec4 move(offset.x() / screenWidth / 2, -offset.y() / screenHeight / 2,
              0.0f, 1.0f);

    move = glm::transpose(rotation) * move;
    vec4 dir(camera.direction.x(), camera.direction.y(), camera.direction.z(),
             1.0f);
    vec3 newdir(dir.x + move.x, dir.y + move.y, dir.z + move.z);
    Vector3f newDir(newdir.x, newdir.y, newdir.z);
    camera.direction = newDir.normalized();

    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    camera.v = (up - up.dot(camera.direction) * camera.direction).normalized();
    camera.u = camera.v.cross(camera.direction).normalized();
    generateCameraRotate();
    view = rotation * translation;
    // based on sphere coordinates
    //    float phi = (offset.x() * M_PI_2 / screenWidth);
    //    float theta = M_PI / 2.0 + M_PI * ( offset.y() / screenHeight) / 4.0;

    //    vec4 d(sin(theta) * sin(phi), cos(theta), -sin(theta) *
    //    cos(phi), 1.0);

    //    d = glm::transpose(rotation) * d;
    //    Vector3f newDir(d.x, d.y, d.z);
    //    camera.direction = newDir.normalized();

    //    Eigen::Vector3f up(0.0f, 1.0f, 0.0f);
    //    camera.v = (up - up.dot(camera.direction) *
    //    camera.direction).normalized(); camera.u =
    //    camera.v.cross(camera.direction).normalized(); generateCameraRotate();
}

void Scene::updateWheelMove(QPointF &delta) {
    camera.position += (delta.y() / 100.0) * camera.direction;

    translation = mat4x4(1.0f);
    translation = glm::translate(translation, glm::vec3(-camera.position.x(),
                                                        -camera.position.y(),
                                                        -camera.position.z()));
    view = rotation * translation;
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

    translation = mat4x4(1.0f);
    translation = glm::translate(translation, glm::vec3(-camera.position.x(),
                                                        -camera.position.y(),
                                                        -camera.position.z()));
    view = rotation * translation;
    //    light_transport_coeff.clear();
    //    for (auto &obj : objects) {
    //        vector<Vector3f> normals;
    //        vector<Vector3f> vertex;
    //        obj->get_mesh()->getNormal(normals);
    //        obj->get_mesh()->getVertex(vertex);
    //        light_transport_coeff[obj->get_mesh()] =
    //        prt.evalLightTransport(normals, vertex, camera.position);
    //    }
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

void Scene::renderEnvironment() {
    glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
    GLuint skyboxVAO, skyboxVBO;
    glGenVertexArrays(1, &skyboxVAO);
    glGenBuffers(1, &skyboxVBO);
    glBindVertexArray(skyboxVAO);
    glBindBuffer(GL_ARRAY_BUFFER, skyboxVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(skyboxVertices), &skyboxVertices,
                 GL_STATIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float),
                          (void *)0);
    // glDepthMask(GL_FALSE);
    glDepthFunc(GL_LEQUAL); // change depth function so depth test passes when
                            // values are equal to depth buffer's content
    envShader.shaderBind();
    glm::mat4x4 new_view = glm::mat4x4(glm::mat3(view));
    envShader.SetUniformLocation(glm::value_ptr(new_view), MATRIX4x4, 1,
                                 "view");

    envShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1, "model");
    envShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                 "projection");
    int cube_map = 0;
    envShader.SetUniformLocation(&cube_map, SCALE_INT, 1, "cubeMap");
    // skybox cube
    glBindVertexArray(skyboxVAO);

    Texture texture;
    texture.bindTexture(GL_TEXTURE0, GL_TEXTURE_CUBE_MAP, envTextureId);
    glDrawArrays(GL_TRIANGLES, 0, 36);
    glDepthFunc(GL_LESS);
    // glDepthMask(GL_TRUE);
    glDeleteBuffers(1, &skyboxVBO);
    glDeleteVertexArrays(1, &skyboxVAO);
    envShader.shaderRelease();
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
    int resolution = 2048;
    GLint qt_buffer;
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &qt_buffer);

    GLuint shadowMapFrameBuffer;
    glGenFramebuffers(1, &shadowMapFrameBuffer);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowMapFrameBuffer);
    GLuint shadowTexture;
    glGenTextures(1, &shadowTexture);
    glBindTexture(GL_TEXTURE_2D, shadowTexture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, resolution, resolution, 0,
                 GL_RGBA, GL_FLOAT, 0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, shadowTexture,
                         0);
    GLuint attachments[1] = {GL_COLOR_ATTACHMENT0};
    glDrawBuffers(1, attachments);
    GLuint rboDepth;
    glGenRenderbuffers(1, &rboDepth);
    glBindRenderbuffer(GL_RENDERBUFFER, rboDepth);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT, resolution,
                          resolution);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT,
                              GL_RENDERBUFFER, rboDepth);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::cout << "shadow map framebuffer not complete!" << std::endl;
        glDeleteTextures(1, &shadowTexture);
        glDeleteFramebuffers(1, &shadowMapFrameBuffer);
        return;
    }
    GBuffer buffer;
    GLuint gbufferFrameBuffer;
    GBufferStatus status = buffer.prepareGBufferTexture(
        gbufferFrameBuffer, 2 * current_window->width(),
        2 * current_window->height());
    //    GBufferStatus status = buffer.prepareGBufferTexture(
    //        gbufferFrameBuffer, resolution, resolution);
    if (status != GBufferSuccess) {
        return;
    }

    glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);

    BoundBox aabb_orig = bvh.getRootBoundbox();
    // shadow pass
    shadowShader.shaderBind();

    glViewport(0, 0, resolution, resolution);
    glBindFramebuffer(GL_FRAMEBUFFER, shadowMapFrameBuffer);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    vector<mat4> lightVPs(lights.size());
    for (size_t i = 0; i < lights.size(); ++i) {
        lightVPs[i] = lights[i]->getLightVPMatrix(aabb_orig.minVertex,
                                                  aabb_orig.maxVertex);
        for (auto &obj : objects) {
            glm::mat4 obj_model = obj->get_mesh()->model;
            mat4x4 lightMVP = lightVPs[i] * obj_model;
            shadowShader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4,
                                            1, "lightMVP");
            obj->get_mesh()->getShadowMap();
        }
    }
    shadowShader.shaderRelease();
    // gbuffer pass
    gbufferShader.shaderBind();

    glViewport(0, 0, 2 * current_window->width(), 2 * current_window->height());
    // glViewport(0, 0, resolution, resolution);
    glBindFramebuffer(GL_FRAMEBUFFER, gbufferFrameBuffer);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    int shadowMap = 0;
    gbufferShader.SetUniformLocation(&shadowMap, SCALE_INT, 1, "shadowMap");
    gbufferShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                     "projection");
    gbufferShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1,
                                     "view");
    int Kd = 1;
    gbufferShader.SetUniformLocation(&Kd, SCALE_INT, 1, "Kd");
    int Nt = 2;
    gbufferShader.SetUniformLocation(&Nt, SCALE_INT, 1, "Nt");
    for (size_t i = 0; i < lights.size(); ++i) {
        gbufferShader.SetUniformLocation(lights[i]->position.data(), VECTOR3, 1,
                                         "lightPos");
        if (lights[i]->type == DIRECTIONAL_LIGHT) {
            DirectionalLight *dl =
                dynamic_cast<DirectionalLight *>(lights[i].get());
            gbufferShader.SetUniformLocation(dl->direction.data(), VECTOR3, 1,
                                             "lightDir");
        }
        gbufferShader.SetUniformLocation(&(lights[i]->type), SCALE_INT, 1,
                                         "lightType");
        for (auto &obj : objects) {
            glm::mat obj_model = obj->get_mesh()->model;
            gbufferShader.SetUniformLocation(glm::value_ptr(obj_model),
                                             MATRIX4x4, 1, "model");
            mat4x4 lightMVP = lightVPs[i] * obj_model;
            gbufferShader.SetUniformLocation(glm::value_ptr(lightMVP),
                                             MATRIX4x4, 1, "lightMVP");
            obj->get_mesh()->setShadowMap(lightMVP, shadowTexture);
            obj->get_mesh()->getGBuffers();
        }
    }
    gbufferShader.shaderRelease();
    // camera pass
    glViewport(0, 0, 2 * current_window->width(), 2 * current_window->height());
    glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    for (auto &obj : objects) {
        obj->get_mesh()->setGBuffer(buffer);
        obj->get_mesh()->enableGlobalIllumination = enableGlobalIllumination;
        // obj->get_mesh()->model = tvec[i++] * model;
        obj->render(renderMode);
    }
    // release resource
    buffer.release();
    glDeleteTextures(1, &shadowTexture);
    glDeleteFramebuffers(1, &shadowMapFrameBuffer);
    renderEnvironment();
    // render_default();
}

void Scene::initMotion(float fps) {
    motion.setFrame(fps);
    for (auto &obj : objects) {
        Material *m = obj->get_mesh()->getMaterial();
        if (m->sim_elem)
            motion.addObject(obj);
    }
}

void Scene::resetMotion() { motion.reset(); }

void Scene::updateMotion() { motion.update(); }

void Scene::applyMaterial() {
    if (!selected_objects)
        return;
    Vector3f ambient(0.005, 0.005, 0.005);
    Vector3f diffuse(0.5, 0.5, 0.5);
    Vector3f specular(0.7937, 0.7937, 0.7937);
    ambient.x() = current_window->getUI()->ambient_x->value();
    ambient.y() = current_window->getUI()->ambient_y->value();
    ambient.z() = current_window->getUI()->ambient_z->value();

    diffuse.x() = current_window->getUI()->diffuse_x->value();
    diffuse.y() = current_window->getUI()->diffuse_y->value();
    diffuse.z() = current_window->getUI()->diffuse_z->value();

    specular.x() = current_window->getUI()->specular_x->value();
    specular.y() = current_window->getUI()->specular_y->value();
    specular.z() = current_window->getUI()->specular_z->value();

    PhysicalTraits trait = NONE_TRAIT;
    if (current_window->getUI()->cloth->isChecked())
        trait = CLOTH;
    else if (current_window->getUI()->rigid_body->isChecked())
        trait = RIGID_BODY;
    else if (current_window->getUI()->elastic_body->isChecked())
        trait = ELASTIC_BODY;
    else if (current_window->getUI()->fluid->isChecked())
        trait = FLUID;
    BoundBoxType box_type = AXIS_ALIGNED_BOX;
    if (current_window->getUI()->sphere_box->isChecked())
        box_type = SPHERE_BOX;

    Mesh *mesh = selected_objects->get_mesh();

    mesh->applyMaterial(ambient, diffuse, specular, trait, box_type,
                        selected_objects);
}

void Scene::resetMaterial() {
    if (!selected_objects)
        return;
    Mesh *mesh = selected_objects->get_mesh();
    mesh->resetMaterial();
}

Scene::~Scene() {
    for (auto &obj : objects) {
        delete obj;
    }
}
