#include "editor/main_editor_viewer.h"
#include "utils/parallel.h"

#include <fstream>
#include <iostream>

namespace Vernon {

void BRDF::setScene(Scene *s) { scene = s; }

float BRDF::computeSpecular(Eigen::Vector3f &normal, Eigen::Vector3f &middle, Utils::Ray3f &ray) {
    float specular = pow(middle.dot(normal), 10.0);
    if (specular < 0.0)
        return 0.0;
    Utils::Intersection sect;
    scene->rayIntersect(ray, sect);
    if (sect.is_hit)
        return 0.0;
    return specular;
}

float BRDF::computeDiffuse(Eigen::Vector3f &normal, Utils::Ray3f &ray) {
    float diffuse = ray.direction.dot(normal);
    if (diffuse < 0.0)
        return 0.0;
    //    Intersection sect = scene->rayIntersect(ray);
    //    if(sect.is_hit) {
    //        return 0.0f;
    //    }
    return diffuse;
}

void Scene::setCurrentWindow(QOpenGLWidget *widget) { current_window = widget; }

void Scene::serialize(BinarySerializer &s) {
    s << scene_name << renderMode;
    // s << render_view << enableGlobalIllumination;
    // s << objects << object_to_index << current_object_ids;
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
    s >> current_group_ids;
    // s >> cameras;
    s >> camera_name_to_id;
    // s >> lights;
    s >> light_name_to_id;
}

void Scene::bvhRebuild() {
    bvh.clear();
    bvh.buildBVHTree(
        objects.begin(), objects.end(), [](auto it) { return it->second.get(); }, objects.size(),
        Utils::BVHTree::HLBVH);
}

void Scene::objectUpdate() { bvhRebuild(); }

void Scene::deleteObject(std::shared_ptr<Geometry::Object> &obj) {
    if (object_to_index.find(obj) != object_to_index.end()) {
        int index = object_to_index[obj];
        system.deleteNode(objects[index]);
        objects.erase(index);
        object_to_index.erase(obj);
        object_to_group.erase(index);
        current_object_ids.erase(index);
        std::cout << "delete object id=" << index << std::endl;
    }
}

int Scene::allocateObjectID() { return Utils::firstMissingNonNegative(current_object_ids); }

void Scene::AddObject(const std::shared_ptr<Geometry::Object> &obj) {
    int index = allocateObjectID();
    objects[index] = obj;
    object_to_index[obj] = index;
    current_object_ids.insert(index);
    std::string obj_name = "Object_" + std::to_string(index);
    obj_name_to_index[obj_name] = index;
    obj->setName(obj_name);
    system.addNode(obj);
    std::cout << "allocate obj id=" << index << std::endl;
    bvhRebuild();
    Utils::BoundBox3f aabb_orig = bvh.getRootBoundBox();
    Utils::BoundBox3f default_box(Eigen::Vector3f(-2.0, -2.0, -2.0), Eigen::Vector3f(2.0, 2.0, 2.0));
    aabb_orig.Union(default_box);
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

int Scene::allocateGroupID() {
    //    vector<int> nums;
    //    for (auto &group_id: current_group_ids)
    //        nums.emplace_back(group_id);
    //    return firstMissingPositive(nums);
    return Utils::firstMissingNonNegative(current_group_ids);
}

void Scene::packIntoGroup(std::shared_ptr<PrimitiveGroup> &group, std::shared_ptr<Geometry::Object> &obj) {
    system.setParentChild(group, obj);
    group->packIntoGroup(obj.get());
}

void Scene::unPackFromGroup(std::shared_ptr<PrimitiveGroup> &group, std::shared_ptr<Geometry::Object> &obj) {
    system.cancelParentChild(group, obj);
    group->unpackFromGroup(obj->name());
}

int Scene::packToGroup(std::unordered_set<int> &obj_ids) {
    if (!obj_ids.size())
        return -1;
    int group_id = allocateGroupID();
    std::cout << "allocate group=" << group_id << std::endl;
    current_group_ids.insert(group_id);
    std::string group_name = "ObjectGroup_" + std::to_string(group_id);
    // PrimitiveGroup *obj_group = new PrimitiveGroup(nullptr);
    std::shared_ptr<PrimitiveGroup> obj_group = std::make_shared<PrimitiveGroup>();
    system.addNode(obj_group);
    obj_group->setName(group_name);
    group_name_to_index[group_name] = group_id;
    for (auto &id : obj_ids) {
        // if object already in another group, unpack from that group, then pack into current group
        if (object_to_group.find(id) != object_to_group.end() && object_to_group[id] != group_id) {
            unPackFromGroup(object_group[object_to_group[id]], objects[id]);
        }
        packIntoGroup(obj_group, objects[id]);
        object_to_group[id] = group_id;
    }
    object_group[group_id] = obj_group;
    return group_id;
}

void Scene::unpackGroup(int group_id) {
    for (auto &child : object_group[group_id]->children()) {
        int obj_id = obj_name_to_index[child.first];
        object_to_group.erase(obj_id);
        system.cancelParentChild(object_group[group_id], objects[obj_id]);
    }
    current_group_ids.erase(group_id);
    group_name_to_index.erase(object_group[group_id]->name());
    object_group[group_id]->unpackGroup();
    // delete object_group[group_id];
    system.deleteNode(object_group[group_id]);
    object_group.erase(group_id);
}

void Scene::deleteGroup(int group_id) {
    for (auto &child : object_group[group_id]->children()) {
        int obj_id = obj_name_to_index[child.first];
        object_to_group.erase(obj_id);
        system.cancelParentChild(object_group[group_id], objects[obj_id]);
        deleteObject(objects[obj_id]);
    }
    current_group_ids.erase(group_id);
    group_name_to_index.erase(object_group[group_id]->name());
    // delete object_group[group_id];
    system.deleteNode(object_group[group_id]);
    object_group.erase(group_id);
    std::cout << "delete group id=" << group_id << std::endl;
}

std::pair<Utils::Transform, bool> Scene::getObjectGroupTransform(int group_id) {
    switch (object_group[group_id]->coord_mode) {
    case Utils::WorldCoordinate:
        return {object_group[group_id]->getWorldTransform(), true};
    case Utils::CameraCoordinate:
        return {Utils::Transform(active_camera->position, active_camera->u, active_camera->v, active_camera->direction),
                true};
    case Utils::ParentCoordinate:
        if (auto prim = system.parentNode(object_group[group_id]->_name))
            return {prim->getLocalTransform(), true};
        return {object_group[group_id]->getWorldTransform(), true};
    case Utils::LocalCoordinate:
        return {object_group[group_id]->getLocalTransform(), false};
    default:
        break;
    }
    return {Utils::Transform(object_group[group_id]->centroid), true};
}

std::pair<Utils::Transform, bool> Scene::getObjectTransform(int obj_id) {
    switch (objects[obj_id]->coord_mode) {
    case Utils::WorldCoordinate:
        return {objects[obj_id]->getWorldTransform(), true};
    case Utils::CameraCoordinate:
        return {Utils::Transform(active_camera->position, active_camera->u, active_camera->v, active_camera->direction),
                true};
    case Utils::ParentCoordinate:
        if (auto prim = system.parentNode(objects[obj_id]->_name))
            return {prim->getLocalTransform(), true};
        return {objects[obj_id]->getWorldTransform(), true};
    case Utils::LocalCoordinate:
        return {objects[obj_id]->getLocalTransform(), false};
    default:
        break;
    }
    return {Utils::Transform(objects[obj_id]->centroid), true};
}

int Scene::loadObject(const std::string &objPath, objectType type) {
    std::ifstream file(objPath);
    if (!file.is_open()) {
        VernonLogging.getLogger("Scene").VWarning("object file {} open failed", objPath);
        return -1;
    }
    file.close();
    if (type == POLY_MESH) {
        std::shared_ptr<Geometry::PolygonMesh> obj = std::make_shared<Geometry::PolygonMesh>(objPath);
        AddObject(obj);
    } else if (type == POINTS_CLOUD) {
        std::shared_ptr<Geometry::PolygonMesh> obj = std::make_shared<Geometry::PolygonMesh>();
        obj->reconstructMesh(objPath);
        AddObject(obj);
    }
    return 0;
}

void tetrahedronTest(std::unique_ptr<Geometry::Delaunay::Delaunay3D> &tetra) {
    //    std::random_device rd;
    //    std::mt19937 gen(rd());
    //    std::uniform_real_distribution<> dist1(0, 2);
    //    std::uniform_real_distribution<> dist2(-1, 1);
    //    const int point_size = 100;
    //    std::vector<Eigen::Vector3f> points;
    //    for (int i = 0; i < point_size; i++) {
    //        float x = dist2(gen);
    //        float y = dist1(gen);
    //        float z = dist2(gen);
    //        // float y = rand() % 256 / 128.0;
    //        // float x = 2 * (rand() % 256 / 256.0) - 1;
    //        // float z = 2 * (rand() % 256 / 256.0) - 1;
    //        points.emplace_back(Eigen::Vector3f(x, y, z));
    //    }
    //    tetra = std::make_unique<Delaunay::Delaunay3D>(points.begin(), points.end());
    //    tetra->tetrahedralize();
    //    PolygonMesh *mesh = new PolygonMesh(vernon_base_dir + "models/Nefertiti_face.obj");
    //    std::unordered_map<int, HalfEdgeVertex *> &vertices = mesh->getVertices();
    //    std::vector<Eigen::Vector3f> points;
    //    for (auto it = vertices.begin(); it != vertices.end(); ++it) {
    //        points.emplace_back(it->second->position);
    //    }
    //    tetra = std::make_unique<Delaunay::Delaunay3D>(points.begin(), points.end());
    //    tetra->tetrahedralize();
    tetra = std::make_unique<Geometry::Delaunay::Delaunay3D>();
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/Bunny_head.obj");
    // PolygonMesh *poly = new PolygonMesh(vernon_base_dir + "models/bunny.obj");
    Geometry::PolygonMesh *poly = new Geometry::PolygonMesh(vernon_base_dir + "models/Nefertiti_face.obj");
    *tetra << *poly;
}

void terrainTest(std::unique_ptr<Terrain> &terrain, Scene *scene) {
    terrain = std::make_unique<Terrain>(300, 300, 20);
    terrain->generate();
    terrain->addToScene(scene);
}

void Scene::initScene() {
    Render::registerRenderPasses();
    // robot sim
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/cartpole.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/littledog/LittleDog.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/double_pendulum.urdf");
    // robot = std::make_unique<Robotics::Robot>(vernon_base_dir + "robotics/models/compass_gait_limit_cycle.urdf");
    // test tetrahedron
    // tetrahedronTest(tetra);
    // terrain generating
    // terrainTest(terrain, this);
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
        std::forward<std::unique_ptr<Camera>>(camera)->name = camera_name;
        cameras[camera_id] = std::forward<std::unique_ptr<Camera>>(camera);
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
        if (obj.second->trait != Geometry::VOXEL_MESH) {
            std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second)->render(this);
        }
    }
}

int render_num = 0;

void Scene::dumpScreenPixels(int width, int height, GLenum format, void *pixels) {
    Utils::dumpPixelToFile("runtime_frames/screen" + std::to_string(render_num) + ".jpg", width, height, pixels);
}

void Scene::renderGameView() {
    faceCulling(active_camera->getViewField());
    render_graph.render(this);
    if (terrain)
        terrain->render();
    if (tetra) {
        std::cout << "render tetra" << std::endl;
        tetra->render(active_camera);
    }
    if (robot)
        robot->render(this);
    //    int width = 2 * current_window->width();
    //    int height = 2 * current_window->height();
    //    void *pixels = malloc(width * height * 4);
    //    glReadPixels(0, 0, width, height, GL_BGRA, GL_UNSIGNED_BYTE, pixels);
    //    dumpScreenPixels(width, height, GL_BGRA, pixels);
    //    free(pixels);
    //    ++render_num;
}

void Scene::animationPlay(float ts) {
    if (animation)
        animation->update(ts);
    motion.update();
}

void Scene::initMotion(float fps) {
    motion.setFrame(fps);
    for (auto &obj : objects) {
        motion.addObject(obj.second);
    }
}

void Scene::resetMotion() { motion.reset(); }

void Scene::updateMotion() { motion.update(); }

void Scene::faceCulling(const ViewField &region) {}

Scene::~Scene() {}

} // namespace Vernon
