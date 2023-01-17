#include "editor/main_editor_viewer.h"
//#include "ui_main_editor.h"
#include "geometry/mesh/polygon_mesh.h"
#include "geometry/mesh/triangle_mesh.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace glm;
using namespace Eigen;

namespace Vernon {

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Vector3f &normal, Vector3f &middle, Ray &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    Intersection sect = scene->rayIntersect(ray);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Vector3f &normal, Ray &ray) {
    float diffuse = ray.direction.dot(normal);
    if (diffuse < 0.0)
        return 0.0;
    //    Intersection sect = scene->rayIntersect(ray);
    //    if(sect.is_hit) {
    //        return 0.0f;
    //    }
    return diffuse;
}

Intersection Scene::rayIntersect(Ray &ray) {
    return bvh.rayIntersect(ray);
}

//void Scene::setCurrentWindow(MyOpenGLWidget *widget) {
//    current_window = widget;
//}

void Scene::setCurrentWindow(QOpenGLWidget *widget) {
    current_window = widget;
}

Eigen::Vector3f Scene::projectionSpaceToWorldSpace(const Eigen::Vector3f &proj_vec) {
    glm::vec4 sc_pos(proj_vec.x(), proj_vec.y(), proj_vec.z(), 1.0);
    glm::vec4 world_pos = glm::inverse(projection * view) * sc_pos;
    return Eigen::Vector3f(world_pos.x / world_pos.w, world_pos.y / world_pos.w, world_pos.z / world_pos.w);
}

Eigen::Vector3f Scene::worldSpaceToProjectionSpace(const Eigen::Vector3f &world_vec) {
    glm::vec4 world_pos(world_vec.x(), world_vec.y(), world_vec.z(), 1.0);
    glm::vec4 sc_pos = projection * view * world_pos;
    return Eigen::Vector3f(sc_pos.x / sc_pos.w, sc_pos.y / sc_pos.w, sc_pos.z / sc_pos.w);
}

void Scene::hitObject(QPointF &pos, bool keep) {
    glm::vec4 sc_pos;
    sc_pos.x = (pos.x() - (current_window->width() >> 1)) /
                   (current_window->width() >> 1);
    sc_pos.y = -(pos.y() - (current_window->height() >> 1)) /
                   (current_window->height() >> 1);
    sc_pos.z = 1.0f;
    sc_pos.w = 1.0f;
    glm::vec4 world_pos = glm::inverse(projection * view) * sc_pos;

    Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                      world_pos.z / world_pos.w);

    if (!objects.size()) {
        return;
    }
    Vector3f dir = (position - camera.position).normalized();
    auto now = chrono::system_clock::now();
    auto ms = chrono::duration_cast<chrono::milliseconds>(
        now.time_since_epoch());

    Ray ray(camera.position, dir);
    BVHNode<Object> *selected = NULL;
    if (selected_groups.size() > 1 && tmp_coord_component) {
        Vector3f origin(0.0, 0.0, 0.0);
        BoundBox box;
        for (auto &group_id: selected_groups) {
            Vector3f group_origin(0.0, 0.0, 0.0);
            BoundBox group_box;
            for (auto &obj_id: group_to_object[group_id]) {
                group_origin += objects[obj_id]->getCentriod();
                group_box.Union(objects[obj_id]->getBoundBox());
            }
            group_origin /= group_to_object[group_id].size();
            group_to_coord[group_id]->updateOrigin(group_origin, group_box);
            origin += group_to_coord[group_id]->origin;
            box.Union(group_box);
        }
        origin /= selected_groups.size();
        tmp_coord_component->updateOrigin(origin, box);
        tmp_coord_component->updateActiveComponent(ray);
        if (tmp_coord_component->active_component != COMPONENT_NONE)
            return;
    } else if (selected_groups.size() == 1){
        int group_id = *selected_groups.begin();
        Vector3f origin(0.0, 0.0, 0.0);
        BoundBox box;
        for (auto &obj_id: group_to_object[group_id]) {
            origin += objects[obj_id]->getCentriod();
            box.Union(objects[obj_id]->getBoundBox());
        }
        origin /= group_to_object[group_id].size();
        group_to_coord[group_id]->updateOrigin(origin, box);
        group_to_coord[group_id]->updateActiveComponent(ray);
        if (group_to_coord[group_id]->active_component != COMPONENT_NONE)
            return;
    }

    if ((selected = bvh.rayIntersectionWithNode(ray)) == NULL) {
        display_coord = false;
        return;
    }

    auto end = chrono::system_clock::now();
    auto end_ms = chrono::duration_cast<chrono::milliseconds>(
        end.time_since_epoch());

    VERNON_LOG(INFO) << "bvh ray intersection cost ="<< end_ms.count() - ms.count() <<endl;
    if (!keep) {
        selected_groups.clear();
    }
    int index = object_to_index[selected->obj];
    selected_groups.insert(object_to_group[index]);
    if (selected_groups.size() > 1) {
        tmp_coord_component.reset(new CoordinateComponentor());
        Vector3f origin(0.0, 0.0, 0.0);
        BoundBox box;
        for (auto &group_id: selected_groups) {
            Vector3f group_origin(0.0, 0.0, 0.0);
            BoundBox group_box;
            for (auto &obj_id: group_to_object[group_id]) {
                group_origin += objects[obj_id]->getCentriod();
                group_box.Union(objects[obj_id]->getBoundBox());
            }
            group_origin /= group_to_object[group_id].size();
            group_to_coord[group_id]->updateOrigin(group_origin, group_box);
            origin += group_to_coord[group_id]->origin;
            box.Union(group_box);
        }
        origin /= selected_groups.size();
        tmp_coord_component->addToScene(this);
        tmp_coord_component->updateOrigin(origin, box);
        tmp_coord_component->updateActiveComponent(ray);
    } else {
        int group_id = *selected_groups.begin();
        Vector3f origin(0.0, 0.0, 0.0);
        BoundBox box;
        for (auto &obj_id: group_to_object[group_id]) {
            origin += objects[obj_id]->getCentriod();
            box.Union(objects[obj_id]->getBoundBox());
        }
        origin /= group_to_object[group_id].size();
        group_to_coord[group_id]->updateOrigin(origin, box);
        group_to_coord[group_id]->updateActiveComponent(ray);
    }
    // if enable stroke, set stroke target object
    if (active_stroke && objects[index]->trait != VOXEL_MESH) {
        active_stroke->setTargetObject(dynamic_pointer_cast<PolygonMesh>(objects[index]));
    }
    Vector3f centroid = selected->obj->getCentriod();
//    current_window->getUI()->pos_x->setValue(centroid.x());
//    current_window->getUI()->pos_y->setValue(centroid.y());
//    current_window->getUI()->pos_z->setValue(centroid.z());
//    current_window->getUI()->scale_x->setValue(1.0);
//    current_window->getUI()->scale_y->setValue(1.0);
//    current_window->getUI()->scale_z->setValue(1.0);
//    current_window->getUI()->angle_x->setValue(0.0);
//    current_window->getUI()->angle_y->setValue(0.0);
//    current_window->getUI()->angle_z->setValue(0.0);
//    current_window->getUI()->freezed->setChecked(selected->obj->is_freezed());
//    current_window->getUI()->colidable->setChecked(selected->obj->is_colidable());
}

void Scene::bvhRebuild() {
    bvh.clear();
    std::vector<shared_ptr<Object>> bvh_nodes(objects.size());
    int i = 0;
    for(auto it = objects.begin(); it != objects.end(); ++it) {
        bvh_nodes[i] = it->second;
        ++i;
    }
    bvh.buildBVHTree(bvh_nodes);
}

void Scene::objectUpdate() {
    if (!selected_groups.size())
        return;
//    for(auto &group_id: selected_groups) {
//        for (auto &index: group_to_object[group_id]) {
//            double x = current_window->getUI()->pos_x->value();
//            double y = current_window->getUI()->pos_y->value();
//            double z = current_window->getUI()->pos_z->value();
//            double scale_x = current_window->getUI()->scale_x->value();
//            double scale_y = current_window->getUI()->scale_y->value();
//            double scale_z = current_window->getUI()->scale_z->value();
//            double angle_x = current_window->getUI()->angle_x->value();
//            double angle_y = current_window->getUI()->angle_y->value();
//            double angle_z = current_window->getUI()->angle_z->value();
//            bool colide = current_window->getUI()->colidable->isChecked();
//            bool freeze = current_window->getUI()->freezed->isChecked();
//            dynamic_pointer_cast<PolygonMesh>(objects[index])->change_status(colide, freeze);
//            unordered_map<int, HalfEdgeVertex *> &points = dynamic_pointer_cast<PolygonMesh>(objects[index])->getVertices();
//            Vector3f centroid = dynamic_pointer_cast<PolygonMesh>(objects[index])->getCentriod();
//            int size = points.size();
//            for (int i = 0; i < size; ++i) {
//                points[i]->position.x() += (x - centroid.x());
//                points[i]->position.y() += (y - centroid.y());
//                points[i]->position.z() += (z - centroid.z());
//                points[i]->position.x() *= scale_x;
//                points[i]->position.y() *= scale_y;
//                points[i]->position.z() *= scale_z;
//            }
//            dynamic_pointer_cast<PolygonMesh>(objects[index])->updateVertex(points);
//        }
//    }
    bvhRebuild();
}

void Scene::deleteObject(std::shared_ptr<Object> &obj) {
    if (object_to_index.find(obj) != object_to_index.end()) {
        int index = object_to_index[obj];
        VERNON_CHECK(objects.find(index) != objects.end());
        objects.erase(index);
        object_to_index.erase(obj);
        object_to_group.erase(index);
        current_object_ids.erase(index);
        cout<<"delete object id="<<index<<endl;
    }
}

int Scene::allocateObjectID() {
//    vector<int> nums;
//    for (auto &obj_id: current_object_ids)
//        nums.emplace_back(obj_id);
//    return firstMissingPositive(nums);
    return firstMissingNonNegative(current_object_ids);
}

void Scene::AddObject(const std::shared_ptr<Object> &obj) {
    int index = allocateObjectID();
    objects[index] = obj;
    object_to_index[obj] = index;
    current_object_ids.insert(index);
    obj->addToScene(this);
    //per object per group in initial state
    unordered_set<int> tmp;
    tmp.insert(index);
    cout<<"allocate obj id="<<index<<endl;
    packToGroup(tmp);

    bvhRebuild();
    // prt
    /* if (obj->trait != VOXEL_MESH) {
        unordered_map<int, HalfEdgeVertex *> &vertex = dynamic_pointer_cast<PolygonMesh>(obj)->getVertices();
        BRDF brdf;
        brdf.setScene(this);
        light_transport_coeff[obj.get()] = prt.PrecomputeLightTransportSH(vertex, brdf);
        dynamic_pointer_cast<PolygonMesh>(obj)->updateRenderBuffer(AMBIENT_UPDATE);
    }*/
    // prt.PrecomputeGlossyLightTransportSH(normals, vertex, brdf);
    // light_transport_coeff[obj->get_mesh()] = prt.evalLightTransport(normals,
    // vertex, camera.position);
}

void Scene::packSelectedToGroup() {
    // nothing selected or only one group been selected, need not to pack
    if (selected_groups.size() < 2)
        return;

    std::unordered_set<int> obj_ids;
    for (auto &group_id: selected_groups) {
        for (auto &obj_id: group_to_object[group_id]) {
            obj_ids.insert(obj_id);
        }
        group_to_object.erase(group_id);
        group_to_coord[group_id].reset();
        group_to_coord.erase(group_id);
        current_group_ids.erase(group_id);
    }
    int group_id = packToGroup(obj_ids);
    if (group_id == -1) {
        cout << "error, empty group" << endl;
        return;
    }
    selected_groups.clear();
    selected_groups.insert(group_id);
}

void Scene::unpackSelectedGroup() {
    if (!selected_groups.size())
        return;
    for (auto &group_id: selected_groups) {
        unpackGroup(group_id);
    }
    selected_groups.clear();
}

int Scene::allocateGroupID() {
//    vector<int> nums;
//    for (auto &group_id: current_group_ids)
//        nums.emplace_back(group_id);
//    return firstMissingPositive(nums);
    return firstMissingNonNegative(current_group_ids);
}

int Scene::packToGroup(std::unordered_set<int> &obj_ids) {
    if (!obj_ids.size())
        return -1;
    Vector3f origin(0.0, 0.0, 0.0);
    int group_id = allocateGroupID();
    cout<<"allocate group="<<group_id<<endl;
    current_group_ids.insert(group_id);
    BoundBox box;
    for (auto it = obj_ids.begin(); it != obj_ids.end(); ++it) {
        int obj_id = *it;
        object_to_group[obj_id] = group_id;
        origin += objects[obj_id]->getCentriod();
        box.Union(objects[obj_id]->getBoundBox());
    }
    origin /= obj_ids.size();
    group_to_object[group_id] = obj_ids;
    group_to_coord[group_id] = make_unique<CoordinateComponentor>();
    group_to_coord[group_id]->updateOrigin(origin, box);
    group_to_coord[group_id]->addToScene(this);
    return group_id;
}

void Scene::unpackGroup(int group_id) {
    unordered_set<int> obj_ids = group_to_object[group_id];
    group_to_object.erase(group_id);
    group_to_coord[group_id].reset();
    group_to_coord.erase(group_id);
    current_group_ids.erase(group_id);
    for (auto it = obj_ids.begin(); it != obj_ids.end(); ++it) {
        int obj_id = *it;
        unordered_set<int> tmp;
        tmp.insert(obj_id);
        packToGroup(tmp);
    }
}

void Scene::deleteGroup(int group_id) {
    unordered_set<int> obj_ids = group_to_object[group_id];
    group_to_object.erase(group_id);
    group_to_coord[group_id].reset();
    group_to_coord.erase(group_id);
    current_group_ids.erase(group_id);
    for (auto it = obj_ids.begin(); it != obj_ids.end(); ++it) {
        int obj_id = *it;
        deleteObject(objects[obj_id]);
    }
    cout<<"delete group id="<<group_id<<endl;
}

void Scene::deleteSelectedGroup() {
    if (!selected_groups.size())
        return;
    for (auto &group_id: selected_groups) {
        deleteGroup(group_id);
    }
    selected_groups.clear();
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

VernonResult Scene::loadObject(const std::string &objPath, objectType type) {
    ifstream file(objPath);
    if (!file.is_open()) {
        VERNON_LOG(ERROR) << "object file " << objPath << " open failed" << endl;
        return VERNON_ERROR;
    }
    file.close();
    if (type == POLY_MESH) {
        shared_ptr<PolygonMesh> obj = make_shared<PolygonMesh>(objPath);
        AddObject(obj);
    } else if (type == POINTS_CLOUD) {
        shared_ptr<PolygonMesh> obj = make_shared<PolygonMesh>();
        obj->reconstructMesh(objPath);
        AddObject(obj);
    }
    return VERNON_SUCCESS;
}

void Scene::initScene() {
    // default light
//    Eigen::Vector3f pos(0, 80, 80);
//    Eigen::Vector3f intensity(5000, 5000, 5000);
//    Eigen::Vector3f lightDir(0, -1, -1);
//    unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
    // unique_ptr<DirectionalLight> default_light(new DirectionalLight(intensity, lightDir, pos));
    // cave light
//     Eigen::Vector3f pos(-0.45, 5.40507, 0.637043);
//     Eigen::Vector3f radiance(20, 20, 20);
//     Eigen::Vector3f lightDir(0.39048811, -0.89896828, 0.19843153);
//     unique_ptr<DirectionalLight> default_light(
//            new DirectionalLight(radiance, lightDir, pos));

    // pbr light
//    Eigen::Vector3f pos(100, 0, 100);
//    Eigen::Vector3f radiance(100, 100, 100);
//    Eigen::Vector3f lightDir(0, -1, -1);
//    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));

//     Eigen::Vector3f pos(0, 300, 300);
//     Eigen::Vector3f intensity(10000, 10000, 10000);
//     Eigen::Vector3f radiance(2, 2, 2);
//     Eigen::Vector3f lightDir(0, -1, -1);
//     unique_ptr<PointLight> default_light(new PointLight(intensity, pos));
     //unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    // spolt light
//    unique_ptr<SpotLight> default_light(new SpotLight(Eigen::Vector3f(0, 300, 300),
//                                                      Eigen::Vector3f(0, -1, -1),
//                                                      Eigen::Vector3f(9000, 9000, 9000),
//                                                      glm::cos(glm::radians(12.5f)),
//                                                      glm::cos(glm::radians(17.5f))));
    // terrain light
    Eigen::Vector3f pos(0, 300, 300);
    Eigen::Vector3f radiance(5, 5, 5);
    Eigen::Vector3f lightDir(0, -1, -1);
    unique_ptr<DirectionalLight> default_light(new DirectionalLight(radiance, lightDir, pos));
    AddLight(std::move(default_light));

    projection = glm::mat4(1.0f);
    // default camera
    camera.position = Eigen::Vector3f(0.0f, 0.2f, 2.0f);
    camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    // cave camera
//     camera.position = Eigen::Vector3f(4.18927, 1.0313, 2.07331);
//     Eigen::Vector3f target(2.92191, 0.98, 1.55037);
//     camera.direction = (target - camera.position).normalized();

    // pbr camera
    // camera.position = Eigen::Vector3f(0.0f, 80, 300);
    // camera.direction = Eigen::Vector3f(0.0f, 0.0f, -1.0f);
    float ratio = static_cast<float>(current_window->width()) / static_cast<float>(current_window->height());
    projection = glm::perspective(glm::radians(45.0f), ratio, 0.01f, 1000.0f);
    //projection = glm::ortho<float>(-1000.0, 1000.0, -1000.0, 1000.0, 0.01, 1000.0f);
    translation = camera.getTranslationMatrix();
    rotation = camera.getRotateMatrix();
    view = rotation * translation;


    vector<std::string> faces{
        vernon_base_dir + "models/cubemap/Skybox/skybox/right.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/left.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/top.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/bottom.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/front.jpg",
        vernon_base_dir + "models/cubemap/Skybox/skybox/back.jpg",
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

    string vert = vernon_base_dir + "shaders/scene.vert";
    string frag = vernon_base_dir + "shaders/scene.frag";
    sceneShader.shaderInit(vert, frag);
    vert = vernon_base_dir + "shaders/shadow_map.vert";
    frag = vernon_base_dir + "shaders/shadow_map.frag";
    shadowShader.shaderInit(vert, frag);
    vert = vernon_base_dir + "shaders/cube_map.vert";
    frag = vernon_base_dir + "shaders/cube_map.frag";
    envShader.shaderInit(vert, frag);
    vert = vernon_base_dir + "shaders/gbuffer.vert";
    frag = vernon_base_dir + "shaders/gbuffer.frag";
    gbufferShader.shaderInit(vert, frag);
    // initilized default materials
    MaterialFactory::initMaterialFactory();
    // terrain generating
//    terrain = make_unique<Terrain>(300, 300, 20);
//    terrain->generate();
//    terrain->addToScene(this);
}

void Scene::initEditView() {
    RenderNode *node = new RenderNode();
    string vert = vernon_base_dir + "shaders/scene.vert";
    string frag = vernon_base_dir + "shaders/scene.frag";
    // shader setting
    node->attachShader(vert, frag);
    UniformAttribute attr_proj(MATRIX4x4, 1, glm::value_ptr(projection));
    UniformAttribute attr_model(MATRIX4x4, 1, glm::value_ptr(model));
    UniformAttribute attr_view(MATRIX4x4, 1, glm::value_ptr(view));
    // vertex buffer setting
    const int width = 200;
    const int height = 200;
    node->allocateVertexBuffer(width * height, 3);
    //node->commitToVertexBuffer();
    // element buffer setting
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

    edit_graph.insertRenderNode(node);
    active_stroke.reset(new Stroke(this));
}

void Scene::activeStroke(StrokeType type) {
    switch (type) {
    case VIEW_STROKE:
        active_stroke.reset();
        break;
    case ENGRAVE_STROKE:
        active_stroke.reset(new EngraveStroke(this));
        break;
    case SHADING_STROKE:
        active_stroke.reset(new ShadingStroke(this, vernon_base_dir + "texture/black_red_checker.jpg"));
        break;
    case CREASE_STROKE:
        active_stroke.reset(new CreaseStroke(this));
        break;
    case RELIEF_STROKE:
        active_stroke.reset(new ReliefStroke(this));
        break;
    case EXTRUSION_STROKE:
        active_stroke.reset(new ExtrusionStroke(this));
        break;
    case MOVE_STROKE:
        active_stroke.reset(new MoveStroke(this));
        break;
    default:
        VERNON_LOG(WARNING) << "unknown stroke type" << endl;
        break;
    }
}

glm::mat4 Camera::getRotateMatrix() {
    glm::mat4 rotation(1.0);
    float cosine_theta = abs(direction.dot(up));
    if (abs(cosine_theta - 1.0) < 1e-4) {
        // enable cross head and bottom
        up = -up;
    }
    v = (up - up.dot(direction) * direction).normalized();
    u = v.cross(direction);
    rotation[0][0] = -u.x();
    rotation[0][1] = v.x();
    rotation[0][2] = -direction.x();
    rotation[1][0] = -u.y();
    rotation[1][1] = v.y();
    rotation[1][2] = -direction.y();
    rotation[2][0] = -u.z();
    rotation[2][1] = v.z();
    rotation[2][2] = -direction.z();
    return rotation;
}

glm::mat4 Camera::getTranslationMatrix() {
    mat4 translation(1.0f);
    translation = glm::translate(
        translation, glm::vec3(-position.x(), -position.y(), -position.z()));
    return translation;
}

void Scene::setRenderMode(int mode) {
    renderMode = mode;
    // cout<<renderMode<<endl;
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

    // based on sphere coordinates
    //    float phi = (offset.x() * M_PI_2 / screenWidth);
    //    float theta = M_PI / 2.0 + M_PI * ( offset.y() / screenHeight) / 4.0;

    //    vec4 d(sin(theta) * sin(phi), cos(theta), -sin(theta) *
    //    cos(phi), 1.0);

    //    d = glm::transpose(rotation) * d;
    //    Vector3f newDir(d.x, d.y, d.z);
    //    camera.direction = newDir.normalized();

    rotation = camera.getRotateMatrix();
    view = rotation * translation;
    //view = translation * rotation;
}

void Scene::recordCursorPos(const QPointF &cur_pos) {
    glm::vec4 sc_pos;
    sc_pos.x = (cur_pos.x() - (current_window->width() >> 1)) /
                   (current_window->width() >> 1);
    sc_pos.y = -(cur_pos.y() - (current_window->height() >> 1)) /
                   (current_window->height() >> 1);
    sc_pos.z = 1.0f;
    sc_pos.w = 1.0f;
    if (current_window && display_coord) {
        glm::vec4 world_pos = glm::inverse(projection * view) * sc_pos;
        Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                          world_pos.z / world_pos.w);
        Vector3f dir = (position - camera.position).normalized();
        Ray ray(camera.position, dir);
        if (selected_groups.size() > 1) {
            tmp_coord_component->highlightHitComponent(ray);
        } else if (selected_groups.size() == 1) {
            int group_id = *selected_groups.begin();
            group_to_coord[group_id]->highlightHitComponent(ray);
        }
    }
    screen_pos = Vector3f(sc_pos.x, sc_pos.y, 0.0);
}

void Scene::strokeTerminate() {
    if (active_stroke)
        active_stroke->strokeTerminate();
}

void Scene::releaseCursor() {
    strokeTerminate();
    if (selected_groups.size() > 1 && tmp_coord_component) {
        tmp_coord_component->resetStatus();
    } else if (selected_groups.size() == 1) {
        int group_id = *selected_groups.begin();
        group_to_coord[group_id]->resetStatus();
    }
}

void Scene::strokeSampling(QPointF &cur_pos, QPointF &prev_pos) {
    Vector2f pos;
    pos.x() = (cur_pos.x() - (current_window->width() >> 1)) /
                   (current_window->width() >> 1);
    pos.y() = -(cur_pos.y() - (current_window->height() >> 1)) /
                   (current_window->height() >> 1);
    active_stroke->strokeSampling(pos);
}

void Scene::cursorMoveCatch(QPointF &cur_pos, QPointF &prev_pos) {
    if (active_stroke)
        strokeSampling(cur_pos, prev_pos);
    if (display_coord) {
        Vector2f c_pos;
        Vector2f p_pos;
        c_pos.x() = (cur_pos.x() - (current_window->width() >> 1)) /
                       (current_window->width() >> 1);
        c_pos.y() = -(cur_pos.y() - (current_window->height() >> 1)) /
                       (current_window->height() >> 1);
        p_pos.x() = (prev_pos.x() - (current_window->width() >> 1)) /
                       (current_window->width() >> 1);
        p_pos.y() = -(prev_pos.y() - (current_window->height() >> 1)) /
                       (current_window->height() >> 1);
        // update objects
        glm::mat4 transform(1.0);
        if (selected_groups.size() > 1 && tmp_coord_component) {
            transform = tmp_coord_component->updatePosition(c_pos - p_pos);
        } else if (selected_groups.size() == 1) {
            int group_id = *selected_groups.begin();
            // cout<<"group id="<<group_id<<endl;
            transform = group_to_coord[group_id]->updatePosition(c_pos - p_pos);
        }
        for(auto &group_id: selected_groups) {
            for(auto &obj_id: group_to_object[group_id]) {
                // cout<<"obj id="<<obj_id<<endl;
                objects[obj_id]->objectTransform(transform);
            }
        }
        bvhRebuild();
    }

}

void Scene::switchCoordinateComponent(CoordinateMode mode) {
    cout<<"switch, group size="<<selected_groups.size()<<endl;
    if (selected_groups.size() > 1 && tmp_coord_component) {
        cout<<"in switch"<<endl;
        tmp_coord_component->switchComponentMode(mode);
        display_coord = true;
    } else if (selected_groups.size() == 1) {
        int group_id = *selected_groups.begin();
        group_to_coord[group_id]->switchComponentMode(mode);
        display_coord = true;
    }
}

void Scene::updateWheelMove(QPointF &delta) {
    camera.position += (delta.y() / 100.0) * camera.direction;

    translation = camera.getTranslationMatrix();
    view = rotation * translation;

}

void Scene::cameraMove(Direction dir) {
    float scale_factor = 0.1;
    BoundBox box = bvh.getRootBoundbox();
    float avg_len = (box.height() + box.width() + box.depth()) / 3.0;
    float move_rate = scale_factor * avg_len;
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

    translation = camera.getTranslationMatrix();
    view = rotation * translation;
    // view = translation * rotation;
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
    for (float z = -100.0f; z < 101.0f; z += 1.0f) {
        lines[0] = -100.0f;
        lines[2] = z;
        lines[3] = 100.0f;
        lines[5] = z;
        lines[6] = z;
        lines[8] = -100.0f;
        lines[9] = z;
        lines[11] = 100.0f;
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
        obj.second->generateUV();
    }
}

void Scene::smooth(int level, bool is_global) {
    if (!current_window)
        return;
    for (auto &group_id: selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            objects[index]->smooth(level, is_global);
        }
    }
}

void Scene::subdivision(int level) {
    for (auto &group_id: selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            objects[index]->subdivision(CATNULLCLARK_SUBDIVISION, level);
            //dynamic_pointer_cast<PolygonMesh>(objects[index])->deleteFace(level - 1);
            //dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            //for(int i=0;i<5000;++i) {
                //dynamic_pointer_cast<PolygonMesh>(objects[index])->deleteFace(i);
                //dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            //}
            //dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            //dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            //shared_ptr<PolygonMesh> poly = dynamic_pointer_cast<PolygonMesh>(obj);
            //poly->geodesicDistanceWithHeatFlow(0);
        }
    }
}

void Scene::genLOD(int level) {
    if (!current_window)
        return;

    for (auto &obj : objects) {
        obj.second->generateLOD(level);
    }
}

void Scene::render() {
    if (render_view == GAME_VIEW)
        renderGameView();
    else if (render_view == EDIT_VIEW)
        renderEditView();
}

void Scene::renderEditView() {
    for (auto &obj : objects) {
        if (obj.second->trait != VOXEL_MESH) {
            dynamic_pointer_cast<PolygonMesh>(obj.second)->render(renderMode);
        }
    }
    active_stroke->strokeDisplay();
}

int render_num = 0;

void Scene::dumpScreenPixels(int width, int height, GLenum format, void *pixels) {
    dumpPixelToFile("runtime_frames/screen" + to_string(render_num) + ".jpg", width, height, pixels);
}

void Scene::renderGameView() {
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
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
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
        glDeleteRenderbuffers(1, &rboDepth);
        glDeleteBuffers(1, attachments);
        glDeleteFramebuffers(1, &shadowMapFrameBuffer);
        return;
    }
    GBuffer buffer;
    GLuint gbufferFrameBuffer;
    GBufferStatus status = buffer.prepareGBufferTexture(
        gbufferFrameBuffer, 2 * current_window->width(),
        2 * current_window->height());

    if (status != GBufferSuccess) {
        std::cout << "prepare Gbuffer failed!" << std::endl;
        glDeleteTextures(1, &shadowTexture);
        glDeleteRenderbuffers(1, &rboDepth);
        glDeleteBuffers(1, attachments);
        glDeleteFramebuffers(1, &shadowMapFrameBuffer);
        buffer.release();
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
            if (obj.second->trait != VOXEL_MESH) {
                glm::mat4 obj_model = dynamic_pointer_cast<PolygonMesh>(obj.second)->getModel();
                glm::mat4 lightMVP = lightVPs[i] * obj_model;
                shadowShader.SetUniformLocation(glm::value_ptr(lightMVP), MATRIX4x4,
                                                1, "lightMVP");
                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderShadowMap();
            }
        }
    }
    shadowShader.shaderRelease();
    // gbuffer pass
    gbufferShader.shaderBind();

    glViewport(0, 0, 2 * current_window->width(), 2 * current_window->height());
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
            gbufferShader.SetUniformLocation(dynamic_cast<DirectionalLight *>(lights[i].get())->direction.data(),
                                             VECTOR3, 1, "lightDir");
        }
        gbufferShader.SetUniformLocation(&(lights[i]->type), SCALE_INT, 1,
                                         "lightType");
        for (auto &obj : objects) {
            if (obj.second->trait != VOXEL_MESH) {
                glm::mat obj_model = dynamic_pointer_cast<PolygonMesh>(obj.second)->getModel();
                gbufferShader.SetUniformLocation(glm::value_ptr(obj_model),
                                                 MATRIX4x4, 1, "model");
                mat4x4 lightMVP = lightVPs[i] * obj_model;
                gbufferShader.SetUniformLocation(glm::value_ptr(lightMVP),
                                                 MATRIX4x4, 1, "lightMVP");
                obj.second->setShadowMap(lightMVP, shadowTexture);
                if (enableGlobalIllumination)
                    dynamic_pointer_cast<PolygonMesh>(obj.second)->renderGBuffers();
            }
        }
    }
    gbufferShader.shaderRelease();
    // camera pass
    glViewport(0, 0, 2 * current_window->width(), 2 * current_window->height());
    glBindFramebuffer(GL_FRAMEBUFFER, qt_buffer);

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    for (auto &obj : objects) {
        if (obj.second->trait != VOXEL_MESH) {
            dynamic_pointer_cast<PolygonMesh>(obj.second)->setGBuffer(buffer);
            if (enableGlobalIllumination)
                dynamic_pointer_cast<PolygonMesh>(obj.second)->enableGlobalIllumination();
            else
                dynamic_pointer_cast<PolygonMesh>(obj.second)->disableGlobalIllumination();
            dynamic_pointer_cast<PolygonMesh>(obj.second)->render(renderMode);
            int obj_idx = object_to_index[obj.second];
            int group_id = object_to_group[obj_idx];
            if(selected_groups.find(group_id) != selected_groups.end())
                dynamic_pointer_cast<PolygonMesh>(obj.second)->renderSilhouette();
        }
    }
    // release resource
    buffer.release();
//    cout<<"shadowTexture="<<shadowTexture<<endl;
//    cout<<"shadowMapFrameBuffer="<<shadowMapFrameBuffer<<endl;
//    cout<<"rboDepth="<<rboDepth<<endl;
    glDeleteTextures(1, &shadowTexture);
    glDeleteBuffers(1, attachments);
    glDeleteFramebuffers(1, &shadowMapFrameBuffer);
    glDeleteRenderbuffers(1, &rboDepth);
    renderEnvironment();
    //render_default();
    if (active_stroke) {
        active_stroke->strokeDisplay();
    }
    if (display_coord) {
        if (selected_groups.size() > 1 && tmp_coord_component) {
            tmp_coord_component->render();
        } else if (selected_groups.size() == 1) {
            int group_id = *selected_groups.begin();
            group_to_coord[group_id]->render();
        }
    }
    if (terrain)
        terrain->render();

//    int width = 2 * current_window->width();
//    int height = 2 * current_window->height();
//    void *pixels = malloc(width * height * 4);
//    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels);
//    dumpScreenPixels(width, height, GL_BGRA, pixels);
//    free(pixels);
//    ++render_num;
}

void Scene::animationPlay(float ts) {
    cout<<"animation before"<<endl;
    if (animation)
        animation->update(ts);
    cout<<"motion before"<<endl;
    motion.update();
    cout<<"motion after"<<endl;
}

void Scene::initMotion(float fps) {
    motion.setFrame(fps);
    for (auto &obj : objects) {
        motion.addObject(obj.second);
    }
    cout<<"init mtion"<<endl;
}

void Scene::resetMotion() { motion.reset(); }

void Scene::updateMotion() { motion.update(); }

void Scene::applyMaterial() {
    if (!selected_groups.size())
        return;
    Vector3f ambient(0.005, 0.005, 0.005);
    Vector3f diffuse(0.5, 0.5, 0.5);
    Vector3f specular(0.7937, 0.7937, 0.7937);
//    ambient.x() = current_window->getUI()->ambient_x->value();
//    ambient.y() = current_window->getUI()->ambient_y->value();
//    ambient.z() = current_window->getUI()->ambient_z->value();

//    diffuse.x() = current_window->getUI()->diffuse_x->value();
//    diffuse.y() = current_window->getUI()->diffuse_y->value();
//    diffuse.z() = current_window->getUI()->diffuse_z->value();

//    specular.x() = current_window->getUI()->specular_x->value();
//    specular.y() = current_window->getUI()->specular_y->value();
//    specular.z() = current_window->getUI()->specular_z->value();

    for (auto &group_id: selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            shared_ptr<PolygonMesh> poly_obj = dynamic_pointer_cast<PolygonMesh>(objects[index]);
            poly_obj->applyMaterial(make_shared<BlinnPhongMaterial>(ambient, diffuse, specular));
        }
    }
}

void Scene::applyPhysicalTrait() {
    if (!selected_groups.size())
        return;
    PhysicalTraits trait = NONE_TRAIT;
    BoundBoxType box_type = AXIS_ALIGNED_BOX;
//    if (current_window->getUI()->sphere_box->isChecked())
//        box_type = SPHERE_BOX;

//    for (auto &group_id: selected_groups) {
//        for (auto &index : group_to_object[group_id]) {
//            shared_ptr<PolygonMesh> poly_obj = dynamic_pointer_cast<PolygonMesh>(objects[index]);
//            if (current_window->getUI()->cloth->isChecked()) {
//                trait = CLOTH;
//                poly_obj->applyPhysicalTrait(make_shared<Cloth>(box_type));
//            }
//            else if (current_window->getUI()->rigid_body->isChecked()) {
//                trait = RIGID_BODY;
//                poly_obj->applyPhysicalTrait(make_shared<RigidBody>(box_type));
//            }
//            else if (current_window->getUI()->elastic_body->isChecked()) {
//                trait = ELASTIC_BODY;
//                poly_obj->applyPhysicalTrait(make_shared<ElasticBody>(box_type));
//            }
//            else if (current_window->getUI()->fluid->isChecked()) {
//                trait = FLUID;
//                //poly_obj->applyPhysicalTrait(make_shared<Fluid>(box_type));
//                poly_obj->applyPhysicalTrait(make_shared<Liquid>(box_type));
//            }
//        }
//    }
}

void Scene::resetPhysicalTrait() {
    if (!selected_groups.size())
        return;

    for (auto &group_id: selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            shared_ptr<PolygonMesh> poly_obj = dynamic_pointer_cast<PolygonMesh>(objects[index]);
            poly_obj->resetPhysicalTrait();
        }
    }
}

void Scene::resetMaterial() {
    if (!selected_groups.size())
        return;
    for (auto &group_id: selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            dynamic_pointer_cast<PolygonMesh>(objects[index])->resetMaterial();
        }
    }
}

Scene::~Scene() {
    objects.clear();
    glDeleteTextures(1, &envTextureId);
}

}
