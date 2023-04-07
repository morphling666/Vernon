#include "editor/main_editor_viewer.h"
//#include "ui_main_editor.h"
#include "geometry/mesh/polygon_mesh.h"
#include "geometry/mesh/triangle_mesh.h"
#include "utils/parallel.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace glm;
using namespace Eigen;

namespace Vernon {

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Vector3f &normal, Vector3f &middle, Ray3f &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    Intersection sect;
    scene->rayIntersect(ray, sect);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Vector3f &normal, Ray3f &ray) {
    float diffuse = ray.direction.dot(normal);
    if (diffuse < 0.0)
        return 0.0;
    //    Intersection sect = scene->rayIntersect(ray);
    //    if(sect.is_hit) {
    //        return 0.0f;
    //    }
    return diffuse;
}

// void Scene::setCurrentWindow(MyOpenGLWidget *widget) {
//    current_window = widget;
//}

void Scene::setCurrentWindow(QOpenGLWidget *widget) { current_window = widget; }

void Scene::hitObject(QPointF &pos, bool keep) {
    VernonVector4 sc_pos;
    sc_pos.x() = (pos.x() - (current_window->width() >> 1)) / (current_window->width() >> 1);
    sc_pos.y() = -(pos.y() - (current_window->height() >> 1)) / (current_window->height() >> 1);
    sc_pos.z() = 1.0f;
    sc_pos.w() = 1.0f;
    VernonVector4 world_pos = (active_camera->projection * active_camera->view).inverse() * sc_pos;

    Vector3f position(world_pos.x() / world_pos.w(), world_pos.y() / world_pos.w(), world_pos.z() / world_pos.w());

    if (!objects.size()) {
        return;
    }
    Vector3f dir = (position - active_camera->position).normalized();
    auto now = chrono::system_clock::now();
    auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch());

    Ray ray(active_camera->position, dir);
    //    BVHNode<Object> *selected = NULL;
    //    if (selected_groups.size() > 1 && tmp_coord_component) {
    //        Vector3f origin(0.0, 0.0, 0.0);
    //        BoundBox box;
    //        for (auto &group_id : selected_groups) {
    //            Vector3f group_origin(0.0, 0.0, 0.0);
    //            BoundBox group_box;
    //            for (auto &obj_id : group_to_object[group_id]) {
    //                group_origin += objects[obj_id]->getCentriod();
    //                group_box.Union(objects[obj_id]->getBoundBox());
    //            }
    //            group_origin /= group_to_object[group_id].size();
    //            group_to_coord[group_id]->updateOrigin(group_origin, group_box);
    //            origin += group_to_coord[group_id]->origin;
    //            box.Union(group_box);
    //        }
    //        origin /= selected_groups.size();
    //        tmp_coord_component->updateOrigin(origin, box);
    //        tmp_coord_component->updateActiveComponent(ray);
    //        if (tmp_coord_component->active_component != COMPONENT_NONE)
    //            return;
    //    } else if (selected_groups.size() == 1) {
    //        int group_id = *selected_groups.begin();
    //        Vector3f origin(0.0, 0.0, 0.0);
    //        BoundBox box;
    //        for (auto &obj_id : group_to_object[group_id]) {
    //            origin += objects[obj_id]->getCentriod();
    //            box.Union(objects[obj_id]->getBoundBox());
    //        }
    //        origin /= group_to_object[group_id].size();
    //        group_to_coord[group_id]->updateOrigin(origin, box);
    //        group_to_coord[group_id]->updateActiveComponent(ray);
    //        if (group_to_coord[group_id]->active_component != COMPONENT_NONE)
    //            return;
    //    }

    //    if ((selected = bvh.rayIntersectionWithNode(ray)) == NULL) {
    //        display_coord = false;
    //        return;
    //    }

    //    auto end = chrono::system_clock::now();
    //    auto end_ms = chrono::duration_cast<chrono::milliseconds>(end.time_since_epoch());

    //    VERNON_LOG(INFO) << "bvh ray intersection cost =" << end_ms.count() - ms.count() << endl;
    //    if (!keep) {
    //        selected_groups.clear();
    //    }
    //    int index = object_to_index[selected->obj];
    //    selected_groups.insert(object_to_group[index]);
    //    if (selected_groups.size() > 1) {
    //        tmp_coord_component.reset(new CoordinateComponentor());
    //        Vector3f origin(0.0, 0.0, 0.0);
    //        BoundBox box;
    //        for (auto &group_id : selected_groups) {
    //            Vector3f group_origin(0.0, 0.0, 0.0);
    //            BoundBox group_box;
    //            for (auto &obj_id : group_to_object[group_id]) {
    //                group_origin += objects[obj_id]->getCentriod();
    //                group_box.Union(objects[obj_id]->getBoundBox());
    //            }
    //            group_origin /= group_to_object[group_id].size();
    //            group_to_coord[group_id]->updateOrigin(group_origin, group_box);
    //            origin += group_to_coord[group_id]->origin;
    //            box.Union(group_box);
    //        }
    //        origin /= selected_groups.size();
    //        tmp_coord_component->addToScene(this);
    //        tmp_coord_component->updateOrigin(origin, box);
    //        tmp_coord_component->updateActiveComponent(ray);
    //    } else {
    //        int group_id = *selected_groups.begin();
    //        Vector3f origin(0.0, 0.0, 0.0);
    //        BoundBox box;
    //        for (auto &obj_id : group_to_object[group_id]) {
    //            origin += objects[obj_id]->getCentriod();
    //            box.Union(objects[obj_id]->getBoundBox());
    //        }
    //        origin /= group_to_object[group_id].size();
    //        group_to_coord[group_id]->updateOrigin(origin, box);
    //        group_to_coord[group_id]->updateActiveComponent(ray);
    //    }
    //    // if enable stroke, set stroke target object
    //    if (active_stroke && objects[index]->trait != VOXEL_MESH) {
    //        active_stroke->setTargetObject(dynamic_pointer_cast<PolygonMesh>(objects[index]));
    //    }
    //    Vector3f centroid = selected->obj->getCentriod();
}

void Scene::serialize(BinarySerializer &s) {
    s << scene_name << renderMode;
    // s << render_view << enableGlobalIllumination;
    // s << objects << object_to_index << current_object_ids;
    s << object_to_group << selected_groups << current_group_ids;
    // s << cameras << camera_name_to_id << lights << light_name_to_id;
}

void Scene::deserialize(BinaryDeserializer &s) {
    s >> scene_name;
    s >> renderMode;
    // s >> render_view;
    // s >> enableGlobalIllumination;
    // s >> objects;
    // s >> object_to_index;
    s >> current_object_ids;
    s >> object_to_group;
    s >> selected_groups;
    s >> current_group_ids;
    // s >> cameras;
    s >> camera_name_to_id;
    // s >> lights;
    s >> light_name_to_id;
}

void Scene::bvhRebuild() {
    bvh.clear();
    //    std::vector<shared_ptr<Object>> bvh_nodes(objects.size());
    //    int i = 0;
    //    for (auto it = objects.begin(); it != objects.end(); ++it) {
    //        bvh_nodes[i] = it->second;
    //        ++i;
    //    }
    //    bvh.buildBVHTree(bvh_nodes.begin(), bvh_nodes.end(), [](auto it) {
    //        return (*it).get();
    //    });
    bvh.buildBVHTree(
        objects.begin(), objects.end(), [](auto it) { return it->second.get(); }, objects.size(), BVHTree::HLBVH);
}

void Scene::objectUpdate() {
    if (!selected_groups.size())
        return;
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
        cout << "delete object id=" << index << endl;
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
    obj->transform.setParent(&transform);
    std::string obj_name = "Object_" + std::to_string(index);
    obj_name_to_index[obj_name] = index;
    obj->setName(obj_name);
    // per object per group in initial state
    unordered_set<int> tmp;
    tmp.insert(index);
    cout << "allocate obj id=" << index << endl;
    packToGroup(tmp);
    bvhRebuild();
    BoundBox3f aabb_orig = bvh.getRootBoundBox();
    for (auto &camera : cameras)
        camera.second->scaleViewRegion(aabb_orig.minVertex, aabb_orig.maxVertex);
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
    for (auto &group_id : selected_groups) {
        for (auto &obj_id : group_to_object[group_id]) {
            obj_ids.insert(obj_id);
        }
        group_to_object.erase(group_id);
        //        group_to_coord[group_id].reset();
        //        group_to_coord.erase(group_id);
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
    for (auto &group_id : selected_groups) {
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
    cout << "allocate group=" << group_id << endl;
    current_group_ids.insert(group_id);
    BoundBox3f box;
    for (auto it = obj_ids.begin(); it != obj_ids.end(); ++it) {
        int obj_id = *it;
        object_to_group[obj_id] = group_id;
        origin += objects[obj_id]->getCentriod();
        box.Union(objects[obj_id]->getBoundBox());
    }
    origin /= obj_ids.size();
    group_to_object[group_id] = obj_ids;
    //    group_to_coord[group_id] = make_unique<CoordinateComponentor>();
    //    group_to_coord[group_id]->updateOrigin(origin);
    //    group_to_coord[group_id]->addToScene(this);
    return group_id;
}

void Scene::unpackGroup(int group_id) {
    unordered_set<int> obj_ids = group_to_object[group_id];
    group_to_object.erase(group_id);
    //    group_to_coord[group_id].reset();
    //    group_to_coord.erase(group_id);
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
    //    group_to_coord[group_id].reset();
    //    group_to_coord.erase(group_id);
    current_group_ids.erase(group_id);
    for (auto it = obj_ids.begin(); it != obj_ids.end(); ++it) {
        int obj_id = *it;
        deleteObject(objects[obj_id]);
    }
    cout << "delete group id=" << group_id << endl;
}

void Scene::deleteSelectedGroup() {
    if (!selected_groups.size())
        return;
    for (auto &group_id : selected_groups) {
        deleteGroup(group_id);
    }
    selected_groups.clear();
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
    registerRenderPasses();
    render_graph.buildPass<CascadedShadowMapPass, int, int, Scene *, int>(2048, 2048, this, 1);
    // render_graph.buildPass<GBufferPass, Scene *>(this);
    render_graph.buildPass<ForwardRenderPass, Scene *>(this);
    // render_graph.buildPass<CubeMapEnvironmentPass, const std::vector<std::string> &, Scene *>(faces, this);
    render_graph.buildPass<EnvironmentPass, Scene *>(this);
    // terrain generating
    //    terrain = make_unique<Terrain>(300, 300, 20);
    //    terrain->generate();
    //    terrain->addToScene(this);
}

void Scene::addCamera(std::unique_ptr<Camera> &&camera, const std::string &name) {
    int camera_num = cameras.size();
    int camera_id = camera_num;
    for (int i = 0; i < camera_num; ++i) {
        if (cameras.find(i) == cameras.end()) {
            camera_id = i;
            break;
        }
    }
    std::string camera_name = name;
    if (!name.size())
        camera_name = "Camera_" + std::to_string(camera_id);
    if (camera_name_to_id.find(camera_name) == camera_name_to_id.end()) {
        if (active_camera == NULL)
            active_camera = camera.get();
        camera_name_to_id[camera_name] = camera_id;
        cameras[camera_id] = std::forward<std::unique_ptr<Camera>>(camera);
        // std::cout<<"camera trans="<<camera->transform<<std::endl;
        cameras[camera_id]->transform.setParent(&transform);
    } else {
        throw std::string("Camera name is duplicated");
    }
}

void Scene::initEditView() {}

void Scene::setRenderMode(int mode) {
    renderMode = mode;
    // cout<<renderMode<<endl;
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
    for (auto &group_id : selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            objects[index]->smooth(level, is_global);
        }
    }
}

void Scene::subdivision(int level) {
    for (auto &group_id : selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            objects[index]->subdivision(CATNULLCLARK_SUBDIVISION, level);
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->deleteFace(level - 1);
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            // for(int i=0;i<5000;++i) {
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->deleteFace(i);
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            //}
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            // dynamic_pointer_cast<PolygonMesh>(objects[index])->meshFinalized();
            // shared_ptr<PolygonMesh> poly = dynamic_pointer_cast<PolygonMesh>(obj);
            // poly->geodesicDistanceWithHeatFlow(0);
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
}

int render_num = 0;

void Scene::dumpScreenPixels(int width, int height, GLenum format, void *pixels) {
    dumpPixelToFile("runtime_frames/screen" + to_string(render_num) + ".jpg", width, height, pixels);
}

void Scene::renderGameView() {
    faceCulling(active_camera->getViewField());
    render_graph.render();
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
    cout << "animation before" << endl;
    if (animation)
        animation->update(ts);
    cout << "motion before" << endl;
    motion.update();
    cout << "motion after" << endl;
}

void Scene::initMotion(float fps) {
    motion.setFrame(fps);
    for (auto &obj : objects) {
        motion.addObject(obj.second);
    }
    cout << "init mtion" << endl;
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

    for (auto &group_id : selected_groups) {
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

    for (auto &group_id : selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            shared_ptr<PolygonMesh> poly_obj = dynamic_pointer_cast<PolygonMesh>(objects[index]);
            poly_obj->resetPhysicalTrait();
        }
    }
}

void Scene::resetMaterial() {
    if (!selected_groups.size())
        return;
    for (auto &group_id : selected_groups) {
        for (auto &index : group_to_object[group_id]) {
            dynamic_pointer_cast<PolygonMesh>(objects[index])->resetMaterial();
        }
    }
}

void Scene::faceCulling(const ViewField &region) {}

Scene::~Scene() {}

} // namespace Vernon
