#include "coordinate.h"
#include "backends/OpenGL/opengl_impl.h"
#include "scene.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

namespace Geometry {

CoordinateTrait::CoordinateTrait() {
    coord_shader.shaderInit(vernon_base_dir + "shaders/coordinate.vert", vernon_base_dir + "shaders/coordinate.frag");
    color = Eigen::Vector3f(1.0, 0.0, 0.0);
}

void CoordinateTrait::setColor(const Eigen::Vector3f &rgb) { color = rgb; }

void CoordinateTrait::customedRenderFace(Scene *scene, PolygonMesh *mesh) {
    coord_shader.shaderBind();

    Camera *camera = scene->getCamera();
    Eigen::Matrix4f projection = camera->projection;
    Eigen::Matrix4f model_mat = Eigen::Matrix4f::Identity();
    coord_shader.SetUniformLocation(projection.data(), Render::MATRIX4x4, 1, "projection");
    coord_shader.SetUniformLocation(model_mat.data(), Render::MATRIX4x4, 1, "model");
    coord_shader.SetUniformLocation(camera->getView().data(), Render::MATRIX4x4, 1, "view");
    coord_shader.SetUniformLocation(camera->view.data(), Render::MATRIX4x4, 1, "view");

    coord_shader.SetUniformLocation(color.data(), Render::VECTOR3, 1, "color");
    mesh->render_pass->prepareRuntimeResource();

    for (auto mg = mesh->getMaterialGroup().begin(); mg != mesh->getMaterialGroup().end(); ++mg) {
        unsigned int EBO;
        VernonOpenGLBackend.glGenBuffers(1, &EBO);
        VernonOpenGLBackend.glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        VernonOpenGLBackend.glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                                         mesh->render_pass->getTriangleIndexBuffer()[mg->first].size() * sizeof(int),
                                         mesh->render_pass->getTriangleIndexBuffer()[mg->first].data(), GL_STATIC_DRAW);
        VernonOpenGLBackend.glDrawElements(GL_TRIANGLES, mesh->render_pass->getTriangleIndexBuffer()[mg->first].size(),
                                           GL_UNSIGNED_INT, 0);
        VernonOpenGLBackend.glDeleteBuffers(1, &EBO);
    }
    VernonOpenGLBackend.glDeleteVertexArrays(1, &mesh->render_pass->vertexArrayBuffer());
    VernonOpenGLBackend.glDeleteBuffers(1, &mesh->render_pass->dataBuffer());
    coord_shader.shaderRelease();
}

CoordinateMover::CoordinateMover() : PolygonMesh(), CoordinateTrait() {
    vector<Vector3f> obj_vertex;
    // bottom square
    obj_vertex.emplace_back(Vector3f(-0.01, 0.02, -0.01));
    obj_vertex.emplace_back(Vector3f(-0.01, 0.02, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.02, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.02, -0.01));
    // top square
    obj_vertex.emplace_back(Vector3f(-0.01, 0.3, -0.01));
    obj_vertex.emplace_back(Vector3f(-0.01, 0.3, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.3, 0.01));
    obj_vertex.emplace_back(Vector3f(0.01, 0.3, -0.01));
    // cone square
    obj_vertex.emplace_back(Vector3f(-0.02, 0.3, -0.02));
    obj_vertex.emplace_back(Vector3f(-0.02, 0.3, 0.02));
    obj_vertex.emplace_back(Vector3f(0.02, 0.3, 0.02));
    obj_vertex.emplace_back(Vector3f(0.02, 0.3, -0.02));
    obj_vertex.emplace_back(Vector3f(0.0, 0.4, 0.0));
    int total_size = obj_vertex.size();
    for (int i = 0; i < total_size; ++i) {
        addVertex(i, obj_vertex[i]);
    }
    vector<int> face_bottom{3, 2, 1, 0};
    addFace(0, face_bottom);
    vector<int> face_left{0, 1, 5, 4};
    addFace(1, face_left);
    vector<int> face_front{1, 2, 6, 5};
    addFace(2, face_front);
    vector<int> face_right{2, 3, 7, 6};
    addFace(3, face_right);
    vector<int> face_behind{3, 0, 4, 7};
    addFace(4, face_behind);
    vector<int> face_top_left{4, 5, 9, 8};
    addFace(5, face_top_left);
    vector<int> face_top_front{5, 6, 10, 9};
    addFace(6, face_top_front);
    vector<int> face_top_right{6, 7, 11, 10};
    addFace(7, face_top_right);
    vector<int> face_top_behind{7, 4, 8, 11};
    addFace(8, face_top_behind);

    vector<int> cone_left{12, 8, 9};
    addFace(9, cone_left);
    vector<int> cone_front{12, 9, 10};
    addFace(10, cone_front);
    vector<int> cone_right{12, 10, 11};
    addFace(11, cone_right);
    vector<int> cone_behind{12, 11, 8};
    addFace(12, cone_behind);
    meshFinalized();
    setTransformOrigin(Eigen::Vector3f::Zero());
    render_pass->render_face_func = [&](Scene *scene) { customedRenderFace(scene, this); };
}

CoordinateRotator::CoordinateRotator() : PolygonMesh(), CoordinateTrait() {
    vector<Vector3f> obj_vertex;
    float inner_radius = 0.2;
    float outer_radius = 0.3;

    float theta_stride = PI / 12;
    int arc_points = 7;
    for (int i = 0; i < arc_points; ++i) {
        float theta = i * theta_stride;
        obj_vertex.emplace_back(Vector3f(inner_radius * cos(theta), inner_radius * sin(theta), 0.0));
        obj_vertex.emplace_back(Vector3f(outer_radius * cos(theta), outer_radius * sin(theta), 0.0));
    }
    int total_size = obj_vertex.size();
    for (int i = 0; i < total_size; ++i) {
        addVertex(i, obj_vertex[i]);
    }
    vector<int> tmp_face{0, 1, 3, 2};
    addFace(0, tmp_face);
    tmp_face = {2, 3, 5, 4};
    addFace(1, tmp_face);
    tmp_face = {4, 5, 7, 6};
    addFace(2, tmp_face);
    tmp_face = {6, 7, 9, 8};
    addFace(3, tmp_face);
    tmp_face = {8, 9, 11, 10};
    addFace(4, tmp_face);
    tmp_face = {10, 11, 13, 12};
    addFace(5, tmp_face);
    meshFinalized();
    setTransformOrigin(Eigen::Vector3f::Zero());
    render_pass->render_face_func = [&](Scene *scene) { customedRenderFace(scene, this); };
}

CoordinateScaler::CoordinateScaler() : Cube(), CoordinateTrait() {
    render_pass->render_face_func = [&](Scene *scene) { customedRenderFace(scene, this); };
}
CoordinateScaler::CoordinateScaler(float w, float h, float d) : Cube(w, h, d), CoordinateTrait() {
    render_pass->render_face_func = [&](Scene *scene) { customedRenderFace(scene, this); };
}
CoordinateScaler::CoordinateScaler(const Eigen::Vector3f &size, const Eigen::Vector3f &origin)
    : Cube(size, origin), CoordinateTrait() {
    render_pass->render_face_func = [&](Scene *scene) { customedRenderFace(scene, this); };
}

} // namespace Geometry

CoordinateComponentor::CoordinateComponentor(Scene *sc)
    : cube_center(0.1, 0.1, 0.1), cube_x(0.4, 0.05, 0.05), cube_y(0.05, 0.4, 0.05), cube_z(0.05, 0.05, 0.4),
      scale_x(0.1, 0.1, 0.1), scale_y(0.1, 0.1, 0.1), scale_z(0.1, 0.1, 0.1), is_fixed(false) {
    mode = MOVE_MODE;
    origin.setZero();
    coord_scale_vec.setOnes();
    coord_x = Vector3f(1.0, 0.0, 0.0);
    coord_y = Vector3f(0.0, 1.0, 0.0);
    coord_z = Vector3f(0.0, 0.0, 1.0);

    move_x.rotate(-PI / 2.0, Eigen::Vector3f(0.0, 0.0, 1.0));
    move_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    move_z.rotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    move_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));
    rotate_x.rotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.rotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    rotate_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));

    cube_x.translate(Eigen::Vector3f(0.25, 0.0, 0.0));
    cube_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    cube_y.translate(Eigen::Vector3f(0.0, 0.25, 0.0));
    cube_z.translate(Eigen::Vector3f(0.0, 0.0, 0.25));
    cube_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));

    scale_x.setColor(Eigen::Vector3f(1.0, 0.84, 0.0));
    scale_x.translate(Eigen::Vector3f(0.5, 0.0, 0.0));
    scale_y.setColor(Eigen::Vector3f(1.0, 0.84, 0.0));
    scale_y.translate(Eigen::Vector3f(0.0, 0.5, 0.0));
    scale_z.setColor(Eigen::Vector3f(1.0, 0.84, 0.0));
    scale_z.translate(Eigen::Vector3f(0.0, 0.0, 0.5));

    cube_x.setTransformOrigin(Eigen::Vector3f::Zero());
    cube_y.setTransformOrigin(Eigen::Vector3f::Zero());
    cube_z.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_x.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_y.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_z.setTransformOrigin(Eigen::Vector3f::Zero());

    cube_center.setColor(Eigen::Vector3f(1.0, 0.84, 0.0));
    addToScene(sc);
}

void CoordinateComponentor::resetCoordinate() {
    Eigen::Matrix4f translate = Utils::translate<float>(Eigen::Matrix4f::Identity(), -origin);
    Eigen::Matrix4f coord_rot = toRotationMatrix();
    Eigen::Matrix4f trans = coord_rot.transpose() * translate;
    origin.setZero();
    cube_center.generalTransform(trans);
    cube_x.generalTransform(trans);
    cube_y.generalTransform(trans);
    cube_z.generalTransform(trans);
    scale_x.generalTransform(trans);
    scale_y.generalTransform(trans);
    scale_z.generalTransform(trans);
    move_x.generalTransform(trans);
    move_y.generalTransform(trans);
    move_z.generalTransform(trans);
    rotate_x.generalTransform(trans);
    rotate_y.generalTransform(trans);
    rotate_z.generalTransform(trans);
}

void CoordinateComponentor::setTransform(const Utils::Transform &transform, bool fixed) {
    ref_coord = transform;
    is_fixed = fixed;
    resetCoordinate();
    coord_x = transform.axis_x;
    coord_y = transform.axis_y;
    coord_z = transform.axis_z;
    Eigen::Matrix3f rot = transform.getWorldRotation();
    cube_center.rotate(rot);
    cube_x.rotate(rot);
    cube_y.rotate(rot);
    cube_z.rotate(rot);

    scale_x.rotate(rot);
    scale_y.rotate(rot);
    scale_z.rotate(rot);

    move_x.rotate(rot);
    move_y.rotate(rot);
    move_z.rotate(rot);

    rotate_x.rotate(rot);
    rotate_y.rotate(rot);
    rotate_z.rotate(rot);

    updateOrigin(transform.origin);
}

Utils::Transform CoordinateComponentor::getTransform() {
    // return Utils::Transform(origin, coord_x, coord_y, coord_z);
    return ref_coord;
}

void CoordinateComponentor::updateOrigin(const Eigen::Vector3f &o) {
    Eigen::Vector3f move_vector = o - origin;
    origin = o;
    // scale coordinate accoording ti boundbox size
    cube_center.translate(move_vector);
    move_x.translate(move_vector);
    move_y.translate(move_vector);
    move_z.translate(move_vector);

    cube_x.translate(move_vector);
    cube_y.translate(move_vector);
    cube_z.translate(move_vector);
    scale_x.translate(move_vector);
    scale_y.translate(move_vector);
    scale_z.translate(move_vector);

    rotate_x.translate(move_vector);
    rotate_y.translate(move_vector);
    rotate_z.translate(move_vector);
}

Eigen::Matrix4f CoordinateComponentor::updateMove(const Eigen::Vector2f &screen_offset) {
    float scale_factor = 1.0;
    Eigen::Vector3f move_vector(0.0, 0.0, 0.0);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);

    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToNDCSpace(origin + coord_x);
        Eigen::Vector3f tmp = coordx_proj - origin_proj;
        tmp.z() = 0.0;
        // proj_space_vec.dot(tmp.normalized()) equals length(move_len) of screen vector projection(sv) to
        // coord vector projection(cv), because the projection of t * coord equal to cv, t = move_len / len(cv)
        float len = tmp.norm();
        scale_factor = proj_space_vec.dot(tmp.normalized()) / len;
        move_vector = coord_x * scale_factor;
        break;
    }
    case COMPONENT_Y: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToNDCSpace(origin + coord_y);
        Eigen::Vector3f tmp = coordy_proj - origin_proj;
        tmp.z() = 0.0;
        float len = tmp.norm();
        scale_factor = proj_space_vec.dot(tmp.normalized()) / len;
        move_vector = coord_y * scale_factor;
        break;
    }
    case COMPONENT_Z: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToNDCSpace(origin + coord_z);
        Eigen::Vector3f tmp = coordz_proj - origin_proj;
        tmp.z() = 0.0;
        float len = tmp.norm();
        scale_factor = proj_space_vec.dot(tmp.normalized()) / len;
        move_vector = coord_z * scale_factor;
        cout << "move=" << tmp << endl;
        cout << "sc=" << screen_offset << endl;
        break;
    }
    case COMPONENT_CENTER:
        move_vector = -scene->getCamera()->u * screen_offset.x() + scene->getCamera()->v * screen_offset.y();
        break;
    default:
        break;
    }
    // update coordinates render object
    cube_center.translate(move_vector);
    move_x.translate(move_vector);
    move_y.translate(move_vector);
    move_z.translate(move_vector);

    cube_x.translate(move_vector);
    cube_y.translate(move_vector);
    cube_z.translate(move_vector);
    scale_x.translate(move_vector);
    scale_y.translate(move_vector);
    scale_z.translate(move_vector);

    rotate_x.translate(move_vector);
    rotate_y.translate(move_vector);
    rotate_z.translate(move_vector);

    Eigen::Matrix4f trans =
        Utils::translate<float>(Eigen::Matrix4f::Identity(), getTransform().mapFromWorldToLocalVector(move_vector));
    origin += move_vector;
    // Eigen::Matrix4f trans = Utils::translate<float>(Eigen::Matrix4f::Identity(), move_vector);
    return trans;
}

Eigen::Matrix4f CoordinateComponentor::updateScale(const Eigen::Vector2f &screen_offset) {
    float scale_factor = 1.0;
    Eigen::Vector3f scale_vector(1.0, 1.0, 1.0);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);
    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToNDCSpace(origin + coord_x);
        Eigen::Vector3f tmp = coordx_proj - origin_proj;
        tmp.z() = 0.0;
        float proj_len = proj_space_vec.dot(tmp.normalized());
        if (proj_len > 0)
            scale_factor = 1.0 + proj_len;
        else
            scale_factor = 1.0 / (1.0 - proj_len);
        scale_vector.x() = scale_factor;
        break;
    }
    case COMPONENT_Y: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToNDCSpace(origin + coord_y);
        Eigen::Vector3f tmp = coordy_proj - origin_proj;
        tmp.z() = 0.0;
        float proj_len = proj_space_vec.dot(tmp.normalized());
        if (proj_len > 0)
            scale_factor = 1.0 + proj_len;
        else
            scale_factor = 1.0 / (1.0 - proj_len);
        scale_vector.y() *= scale_factor;
        break;
    }
    case COMPONENT_Z: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToNDCSpace(origin);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToNDCSpace(origin + coord_z);
        Eigen::Vector3f tmp = coordz_proj - origin_proj;
        tmp.z() = 0.0;
        float proj_len = proj_space_vec.dot(tmp.normalized());
        if (proj_len > 0)
            scale_factor = 1.0 + proj_len;
        else
            scale_factor = 1.0 / (1.0 - proj_len);
        scale_vector.z() = scale_factor;
        break;
    }
    case COMPONENT_CENTER:
        if (screen_offset.x() > 0)
            scale_factor = 1.0 + screen_offset.norm();
        else
            scale_factor = 1.0 / (1.0 + screen_offset.norm());
        scale_vector *= scale_factor;
        break;
    default:
        break;
    }
    Eigen::Matrix4f trans = Utils::scale<float>(Eigen::Matrix4f::Identity(), scale_vector);
    return trans;
}

Eigen::Matrix4f CoordinateComponentor::updateRotate(const Eigen::Vector2f &screen_offset) {
    float theta_stride = screen_offset.norm() * PI / std::sqrt(2);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);
    Eigen::Vector3f axis;
    Eigen::Vector3f local_axis;
    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f coordy_proj = scene->worldSpaceToNDCSpace(coord_y);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToNDCSpace(coord_z);
        Eigen::Vector3f tmp = coordy_proj - coordz_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_x;
        local_axis = Eigen::Vector3f(1.0, 0.0, 0.0);
        break;
    }
    case COMPONENT_Y: {
        Eigen::Vector3f coordz_proj = scene->worldSpaceToNDCSpace(coord_z);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToNDCSpace(coord_x);
        Eigen::Vector3f tmp = coordz_proj - coordx_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_y;
        local_axis = Eigen::Vector3f(0.0, 1.0, 0.0);
        break;
    }
    case COMPONENT_Z: {
        Eigen::Vector3f coordx_proj = scene->worldSpaceToNDCSpace(coord_x);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToNDCSpace(coord_y);
        Eigen::Vector3f tmp = coordx_proj - coordy_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_z;
        local_axis = Eigen::Vector3f(0.0, 0.0, 1.0);
        break;
    }
    default:
        return Eigen::Matrix4f::Identity();
        break;
    }
    // update coordinates
    Eigen::Matrix4f rot = Utils::rotate<float>(Eigen::Matrix4f::Identity(), theta_stride, axis);
    Eigen::Matrix4f local_rot = Utils::rotate<float>(Eigen::Matrix4f::Identity(), theta_stride, local_axis);
    if (!is_fixed) {
        Eigen::Matrix3f rot_to_world = ref_coord.getWorldRotation();
        Eigen::Matrix4f rot_to_world44 = Eigen::Matrix4f::Identity();
        rot_to_world44.block(0, 0, 3, 3) = rot_to_world;
        Eigen::Matrix4f cur_rot44 = toRotationMatrix();
        Eigen::Matrix4f world_rot = rot_to_world44 * local_rot * rot_to_world44.transpose();
        Eigen::Vector4f tmp_coord = Eigen::Vector4f(coord_x.x(), coord_x.y(), coord_x.z(), 0.0);

        coord_x = (world_rot * tmp_coord).head<3>();
        tmp_coord = Eigen::Vector4f(coord_y.x(), coord_y.y(), coord_y.z(), 0.0);
        coord_y = (world_rot * tmp_coord).head<3>();
        tmp_coord = Eigen::Vector4f(coord_z.x(), coord_z.y(), coord_z.z(), 0.0);
        coord_z = (world_rot * tmp_coord).head<3>();
        Utils::GramSchmidtProcess(coord_x, coord_y, coord_z);
        // Eigen::Vector4f tmp_coord = Eigen::Vector4f(coord_x.x(), coord_x.y(), coord_x.z(), 1.0);
        // tmp_coord = rot * tmp_coord;
        // coord_x = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());

        // tmp_coord = Eigen::Vector4f(coord_y.x(), coord_y.y(), coord_y.z(), 1.0);
        // tmp_coord = rot * tmp_coord;
        // coord_y = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());

        // tmp_coord = Eigen::Vector4f(coord_z.x(), coord_z.y(), coord_z.z(), 1.0);
        // tmp_coord = rot * tmp_coord;
        // coord_z = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());
        // std::cout<<"coord x="<<coord_x<<",coord y="<<coord_y<<",coord_z="<<coord_z<<std::endl;
        cube_center.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        move_x.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        move_y.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        move_z.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        cube_x.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        cube_y.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        cube_z.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        scale_x.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        scale_y.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        scale_z.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());

        rotate_x.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        rotate_y.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
        rotate_z.rotateWithRefCoord(Eigen::AngleAxisf(theta_stride, local_axis).toRotationMatrix(), getTransform());
    }

    return local_rot;
}

Eigen::Matrix4f CoordinateComponentor::updatePosition(const Eigen::Vector2f &screen_offset) {
    ref_coord = Utils::Transform(origin, coord_x, coord_y, coord_z);
    Eigen::Matrix4f trans = Eigen::Matrix4f::Identity();
    switch (mode) {
    case MOVE_MODE:
        trans = updateMove(screen_offset);
        break;
    case SCALE_MODE:
        trans = updateScale(screen_offset);
        break;
    case ROTATE_MODE:
        trans = updateRotate(screen_offset);
        break;
    default:
        break;
    }
    return trans;
}

void CoordinateComponentor::updateActiveComponent(Utils::Ray3f &ray) {
    Utils::Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Utils::Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);
        Utils::Intersection intersect_x;
        move_x.rayIntersect(ray, intersect_x);
        Utils::Intersection intersect_y;
        move_y.rayIntersect(ray, intersect_y);
        Utils::Intersection intersect_z;
        move_z.rayIntersect(ray, intersect_z);

        intersect.is_hit = intersect_c.is_hit || intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit;
        if (intersect_c.is_hit && intersect_c.t < intersect.t) {
            intersect.t = intersect_c.t;
            active_component = COMPONENT_CENTER;
        }
        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            active_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            active_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            active_component = COMPONENT_Z;
        }
        break;
    }
    case SCALE_MODE: {
        Utils::Intersection intersect_x, intersect_y, intersect_z;
        cube_x.rayIntersect(ray, intersect_x);
        cube_y.rayIntersect(ray, intersect_y);
        cube_z.rayIntersect(ray, intersect_z);

        Utils::Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);

        Utils::Intersection intersect_sx, intersect_sy, intersect_sz;
        scale_x.rayIntersect(ray, intersect_sx);
        scale_y.rayIntersect(ray, intersect_sy);
        scale_z.rayIntersect(ray, intersect_sz);

        intersect.is_hit = intersect_c.is_hit || intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit ||
                           intersect_sx.is_hit || intersect_sy.is_hit || intersect_sz.is_hit;
        if (intersect_c.is_hit && intersect_c.t < intersect.t) {
            intersect.t = intersect_c.t;
            active_component = COMPONENT_CENTER;
        }
        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            active_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            active_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            active_component = COMPONENT_Z;
        }
        if (intersect_sx.is_hit && intersect_sx.t < intersect.t) {
            intersect.t = intersect_sx.t;
            active_component = COMPONENT_X;
        }
        if (intersect_sy.is_hit && intersect_sy.t < intersect.t) {
            intersect.t = intersect_sy.t;
            active_component = COMPONENT_Y;
        }
        if (intersect_sz.is_hit && intersect_sz.t < intersect.t) {
            intersect.t = intersect_sz.t;
            active_component = COMPONENT_Z;
        }
        break;
    }
    case ROTATE_MODE:
        Utils::Intersection intersect_x, intersect_y, intersect_z;
        rotate_x.rayIntersect(ray, intersect_x);
        rotate_y.rayIntersect(ray, intersect_y);
        rotate_z.rayIntersect(ray, intersect_z);
        intersect.is_hit = intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit;

        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            active_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            active_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            active_component = COMPONENT_Z;
        }
        break;
    }
    if (!intersect.is_hit)
        active_component = COMPONENT_NONE;
}

void CoordinateComponentor::highlightHitComponent(Utils::Ray3f &ray) {
    Utils::Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Utils::Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);
        Utils::Intersection intersect_x, intersect_y, intersect_z;
        move_x.rayIntersect(ray, intersect_x);
        move_y.rayIntersect(ray, intersect_y);
        move_z.rayIntersect(ray, intersect_z);
        intersect.is_hit = intersect_c.is_hit || intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit;
        if (intersect_c.is_hit && intersect_c.t < intersect.t) {
            intersect.t = intersect_c.t;
            hit_component = COMPONENT_CENTER;
        }
        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            hit_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            hit_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            hit_component = COMPONENT_Z;
        }
        break;
    }
    case SCALE_MODE: {
        Utils::Intersection intersect_x, intersect_y, intersect_z;
        cube_x.rayIntersect(ray, intersect_x);
        cube_y.rayIntersect(ray, intersect_y);
        cube_z.rayIntersect(ray, intersect_z);

        Utils::Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);

        Utils::Intersection intersect_sx, intersect_sy, intersect_sz;
        scale_x.rayIntersect(ray, intersect_sx);
        scale_y.rayIntersect(ray, intersect_sy);
        scale_z.rayIntersect(ray, intersect_sz);

        intersect.is_hit = intersect_c.is_hit || intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit ||
                           intersect_sx.is_hit || intersect_sy.is_hit || intersect_sz.is_hit;
        if (intersect_c.is_hit && intersect_c.t < intersect.t) {
            intersect.t = intersect_c.t;
            hit_component = COMPONENT_CENTER;
        }
        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            hit_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            hit_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            hit_component = COMPONENT_Z;
        }
        if (intersect_sx.is_hit && intersect_sx.t < intersect.t) {
            intersect.t = intersect_sx.t;
            hit_component = COMPONENT_X;
        }
        if (intersect_sy.is_hit && intersect_sy.t < intersect.t) {
            intersect.t = intersect_sy.t;
            hit_component = COMPONENT_Y;
        }
        if (intersect_sz.is_hit && intersect_sz.t < intersect.t) {
            intersect.t = intersect_sz.t;
            hit_component = COMPONENT_Z;
        }
        break;
    }
    case ROTATE_MODE:
        Utils::Intersection intersect_x, intersect_y, intersect_z;
        rotate_x.rayIntersect(ray, intersect_x);
        rotate_y.rayIntersect(ray, intersect_y);
        rotate_z.rayIntersect(ray, intersect_z);
        intersect.is_hit = intersect_x.is_hit || intersect_y.is_hit || intersect_z.is_hit;

        if (intersect_x.is_hit && intersect_x.t < intersect.t) {
            intersect.t = intersect_x.t;
            hit_component = COMPONENT_X;
        }
        if (intersect_y.is_hit && intersect_y.t < intersect.t) {
            intersect.t = intersect_y.t;
            hit_component = COMPONENT_Y;
        }
        if (intersect_z.is_hit && intersect_z.t < intersect.t) {
            intersect.t = intersect_z.t;
            hit_component = COMPONENT_Z;
        }
        break;
    }
    if (!intersect.is_hit)
        hit_component = COMPONENT_NONE;
}

void CoordinateComponentor::resetStatus() {
    active_component = COMPONENT_NONE;
    hit_component = COMPONENT_NONE;
}

void CoordinateComponentor::addToScene(Scene *sc) { scene = sc; }

void CoordinateComponentor::render() {
    VernonOpenGLBackend.glClear(GL_DEPTH_BUFFER_BIT);
    Camera *camera = scene->getCamera();
    float epsilon = 1e-8;
    // make coordinate displayed size always fixed
    Eigen::Vector3f origin_proj = camera->worldSpaceToNDCSpace(origin);
    Eigen::Vector3f up_proj = camera->worldSpaceToNDCSpace(origin + camera->v);
    Eigen::Vector3f dir = up_proj - origin_proj;
    float prev_factor = coord_scale_vec.x();
    float factor = 1.0 / (dir.y() + epsilon);
    float ratio = factor / prev_factor;
    // std::cout << "factor=" << factor << std::endl;
    coord_scale_vec.x() = ratio;
    coord_scale_vec.y() = ratio;
    coord_scale_vec.z() = ratio;
    // cube_center.scale(coord_scale_vec);
    // move_x.scale(coord_scale_vec);
    // move_y.scale(coord_scale_vec);
    // move_z.scale(coord_scale_vec);

    // cube_x.scale(coord_scale_vec);
    // cube_y.scale(coord_scale_vec);
    // cube_z.scale(coord_scale_vec);

    // scale_x.scale(coord_scale_vec);
    // scale_y.scale(coord_scale_vec);
    // scale_z.scale(coord_scale_vec);

    // rotate_x.scale(coord_scale_vec);
    // rotate_y.scale(coord_scale_vec);
    // rotate_z.scale(coord_scale_vec);
    cube_center.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    move_x.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    move_y.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    move_z.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));

    cube_x.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    cube_y.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    cube_z.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));

    scale_x.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    scale_y.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    scale_z.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));

    rotate_x.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    rotate_y.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    rotate_z.scaleWithRefCoord(coord_scale_vec, Utils::Transform(origin, coord_x, coord_y, coord_z));
    coord_scale_vec.x() = factor;
    coord_scale_vec.y() = factor;
    coord_scale_vec.z() = factor;
    switch (mode) {
    case MOVE_MODE:
        if (active_component == COMPONENT_CENTER || hit_component == COMPONENT_CENTER)
            cube_center.renderSilhouette(scene);
        else if (active_component == COMPONENT_X || hit_component == COMPONENT_X)
            move_x.renderSilhouette(scene);
        else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y)
            move_y.renderSilhouette(scene);
        else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z)
            move_z.renderSilhouette(scene);
        cube_center.render(scene);
        move_x.render(scene);
        move_y.render(scene);
        move_z.render(scene);
        break;
    case SCALE_MODE:
        if (active_component == COMPONENT_CENTER || hit_component == COMPONENT_CENTER)
            cube_center.renderSilhouette(scene);
        else if (active_component == COMPONENT_X || hit_component == COMPONENT_X) {
            cube_x.renderSilhouette(scene);
            scale_x.renderSilhouette(scene);
        } else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y) {
            cube_y.renderSilhouette(scene);
            scale_y.renderSilhouette(scene);
        } else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z) {
            cube_z.renderSilhouette(scene);
            scale_z.renderSilhouette(scene);
        }
        cube_center.render(scene);
        cube_x.render(scene);
        cube_y.render(scene);
        cube_z.render(scene);
        scale_x.render(scene);
        scale_y.render(scene);
        scale_z.render(scene);
        break;
    case ROTATE_MODE:
        if (active_component == COMPONENT_X || hit_component == COMPONENT_X)
            rotate_x.renderSilhouette(scene);
        else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y)
            rotate_y.renderSilhouette(scene);
        else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z)
            rotate_z.renderSilhouette(scene);
        rotate_x.render(scene);
        rotate_y.render(scene);
        rotate_z.render(scene);
        break;
    }
}

} // namespace Vernon
