#include "coordinate.h"
#include "Scene.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Coordinator::Coordinator(Primitive *parent_) : PolygonMesh(parent_) {
    coord_shader.shaderInit(vernon_base_dir + "shaders/coordinate.vert", vernon_base_dir + "shaders/coordinate.frag");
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
    color = Eigen::Vector3f(1.0, 0.0, 0.0);
}

void Coordinator::setColor(const Eigen::Vector3f &rgb) { color = rgb; }

void Coordinator::renderFace() {
    coord_shader.shaderBind();
    Camera *camera = viewers->getCamera();

    Eigen::Matrix4f projection = camera->projection;
    coord_shader.SetUniformLocation(projection.data(), MATRIX4x4, 1, "projection");
    coord_shader.SetUniformLocation(transform.getModelMatrix().data(), MATRIX4x4, 1, "model");
    coord_shader.SetUniformLocation(camera->getView().data(), MATRIX4x4, 1, "view");
    coord_shader.SetUniformLocation(camera->view.data(), MATRIX4x4, 1, "view");

    coord_shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
    prepareForRender();

    for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
        unsigned int EBO;
        glGenBuffers(1, &EBO);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
                     triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
        glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);
        glDeleteBuffers(1, &EBO);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);

    coord_shader.shaderRelease();
}

Rotator::Rotator(Primitive *parent_) : PolygonMesh(parent_) {
    coord_shader.shaderDelete();
    coord_shader.shaderInit(vernon_base_dir + "shaders/coordinate.vert", vernon_base_dir + "shaders/coordinate.frag");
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
    color = Eigen::Vector3f(1.0, 0.0, 0.0);
}

void Rotator::setColor(const Eigen::Vector3f &rgb) { color = rgb; }

void Rotator::renderFace() {
    coord_shader.shaderBind();

    Camera *camera = viewers->getCamera();
    coord_shader.SetUniformLocation(camera->projection.data(), MATRIX4x4, 1, "projection");
    coord_shader.SetUniformLocation(transform.getModelMatrix().data(), MATRIX4x4, 1, "model");
    coord_shader.SetUniformLocation(camera->getView().data(), MATRIX4x4, 1, "view");

    coord_shader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
    prepareForRender();

    for (auto mg = material_group.begin(); mg != material_group.end(); ++mg) {
        unsigned int EBO;
        glGenBuffers(1, &EBO);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, triangle_index_buffer[mg->first].size() * sizeof(int),
                     triangle_index_buffer[mg->first].data(), GL_STATIC_DRAW);
        glDrawElements(GL_TRIANGLES, triangle_index_buffer[mg->first].size(), GL_UNSIGNED_INT, 0);
        glDeleteBuffers(1, &EBO);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    coord_shader.shaderRelease();
}

CoordinateComponentor::CoordinateComponentor(Scene *sc)
    : cube_center(0.1, 0.1, 0.1), cube_x(0.4, 0.05, 0.05), cube_y(0.05, 0.4, 0.05), cube_z(0.05, 0.05, 0.4),
      scale_x(0.1, 0.1, 0.1), scale_y(0.1, 0.1, 0.1), scale_z(0.1, 0.1, 0.1), is_fixed(false),
      translate_mat(Eigen::Matrix4f::Identity()), scale_mat(Eigen::Matrix4f::Identity()),
      rotate_mat(Eigen::Matrix4f::Identity()), transform_mat(Eigen::Matrix4f::Identity()) {
    mode = MOVE_MODE;
    origin.setZero();
    coord_scale_vec.setOnes();
    coord_x = Vector3f(1.0, 0.0, 0.0);
    coord_y = Vector3f(0.0, 1.0, 0.0);
    coord_z = Vector3f(0.0, 0.0, 1.0);

    move_x.primitiveRotate(-PI / 2.0, Eigen::Vector3f(0.0, 0.0, 1.0));
    move_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    move_z.primitiveRotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    move_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));
    rotate_x.primitiveRotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.primitiveRotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    rotate_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));

    cube_x.changeToCoordinatesShader();
    cube_y.changeToCoordinatesShader();
    cube_z.changeToCoordinatesShader();
    cube_center.changeToCoordinatesShader();
    scale_x.changeToCoordinatesShader();
    scale_y.changeToCoordinatesShader();
    scale_z.changeToCoordinatesShader();

    cube_x.primitiveTranslate(Eigen::Vector3f(0.25, 0.0, 0.0));
    cube_y.primitiveTranslate(Eigen::Vector3f(0.0, 0.25, 0.0));
    cube_z.primitiveTranslate(Eigen::Vector3f(0.0, 0.0, 0.25));

    scale_x.primitiveTranslate(Eigen::Vector3f(0.5, 0.0, 0.0));
    scale_y.primitiveTranslate(Eigen::Vector3f(0.0, 0.5, 0.0));
    scale_z.primitiveTranslate(Eigen::Vector3f(0.0, 0.0, 0.5));

    cube_x.setTransformOrigin(Eigen::Vector3f::Zero());
    cube_y.setTransformOrigin(Eigen::Vector3f::Zero());
    cube_z.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_x.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_y.setTransformOrigin(Eigen::Vector3f::Zero());
    scale_z.setTransformOrigin(Eigen::Vector3f::Zero());

    addToScene(sc);
}

void CoordinateComponentor::resetCoordinate() {
    Eigen::Matrix4f coord_rot = toRotationMatrix();

    cube_center.primitiveTranslate(-origin);
    cube_x.primitiveTranslate(-origin);
    cube_y.primitiveTranslate(-origin);
    cube_z.primitiveTranslate(-origin);
    scale_x.primitiveTranslate(-origin);
    scale_y.primitiveTranslate(-origin);
    scale_z.primitiveTranslate(-origin);
    move_x.primitiveTranslate(-origin);
    move_y.primitiveTranslate(-origin);
    move_z.primitiveTranslate(-origin);
    rotate_x.primitiveTranslate(-origin);
    rotate_y.primitiveTranslate(-origin);
    rotate_z.primitiveTranslate(-origin);
    origin.setZero();
    cube_center.primitiveTransform(coord_rot.transpose());
    cube_x.primitiveTransform(coord_rot.transpose());
    cube_y.primitiveTransform(coord_rot.transpose());
    cube_z.primitiveTransform(coord_rot.transpose());
    scale_x.primitiveTransform(coord_rot.transpose());
    scale_y.primitiveTransform(coord_rot.transpose());
    scale_z.primitiveTransform(coord_rot.transpose());
    move_x.primitiveTransform(coord_rot.transpose());
    move_y.primitiveTransform(coord_rot.transpose());
    move_z.primitiveTransform(coord_rot.transpose());
    rotate_x.primitiveTransform(coord_rot.transpose());
    rotate_y.primitiveTransform(coord_rot.transpose());
    rotate_z.primitiveTransform(coord_rot.transpose());
    // translate_mat = Eigen::Matrix4f::Identity();
    // scale_mat = Eigen::Matrix4f::Identity();
    // rotate_mat = Eigen::Matrix4f::Identity();
    // transform_mat = Eigen::Matrix4f::Identity();
}

void CoordinateComponentor::setTransform(Transform *transform) {
    resetCoordinate();
    is_fixed = transform->fixed;
    coord_x = transform->axis_x;
    coord_y = transform->axis_y;
    coord_z = transform->axis_z;
    Eigen::Matrix4f rot = transform->toRotationMatrix();
    cube_center.primitiveTransform(rot);
    cube_x.primitiveTransform(rot);
    cube_y.primitiveTransform(rot);
    cube_z.primitiveTransform(rot);

    scale_x.primitiveTransform(rot);
    scale_y.primitiveTransform(rot);
    scale_z.primitiveTransform(rot);

    move_x.primitiveTransform(rot);
    move_y.primitiveTransform(rot);
    move_z.primitiveTransform(rot);

    rotate_x.primitiveTransform(rot);
    rotate_y.primitiveTransform(rot);
    rotate_z.primitiveTransform(rot);

    updateOrigin(transform->origin);
}

void CoordinateComponentor::updateOrigin(const Eigen::Vector3f &o) {
    Eigen::Vector3f move_vector = o - origin;
    origin = o;
    // scale coordinate accoording ti boundbox size
    cube_center.primitiveTranslate(move_vector);
    move_x.primitiveTranslate(move_vector);
    move_y.primitiveTranslate(move_vector);
    move_z.primitiveTranslate(move_vector);

    cube_x.primitiveTranslate(move_vector);
    cube_y.primitiveTranslate(move_vector);
    cube_z.primitiveTranslate(move_vector);
    scale_x.primitiveTranslate(move_vector);
    scale_y.primitiveTranslate(move_vector);
    scale_z.primitiveTranslate(move_vector);

    rotate_x.primitiveTranslate(move_vector);
    rotate_y.primitiveTranslate(move_vector);
    rotate_z.primitiveTranslate(move_vector);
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
    cube_center.primitiveTranslate(move_vector);
    move_x.primitiveTranslate(move_vector);
    move_y.primitiveTranslate(move_vector);
    move_z.primitiveTranslate(move_vector);

    cube_x.primitiveTranslate(move_vector);
    cube_y.primitiveTranslate(move_vector);
    cube_z.primitiveTranslate(move_vector);
    scale_x.primitiveTranslate(move_vector);
    scale_y.primitiveTranslate(move_vector);
    scale_z.primitiveTranslate(move_vector);

    rotate_x.primitiveTranslate(move_vector);
    rotate_y.primitiveTranslate(move_vector);
    rotate_z.primitiveTranslate(move_vector);

    origin += move_vector;
    Eigen::Matrix4f trans = TransformUtils::translate(Eigen::Matrix4f::Identity(), move_vector);
    // Eigen::Matrix4f prev_mat = transform_mat;
    // translate_mat = trans * translate_mat;
    // transform_mat = translate_mat * rotate_mat * scale_mat;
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
    // Eigen::Matrix4f prev_mat = transform_mat;
    // scale_mat = TransformUtils::scale(scale_mat, scale_vector);
    // transform_mat = translate_mat * rotate_mat * scale_mat;
    // return transform_mat * prev_mat.inverse();
    Eigen::Matrix4f trans = TransformUtils::scale(Eigen::Matrix4f::Identity(), scale_vector);
    return trans;
}

Eigen::Matrix4f CoordinateComponentor::updateRotate(const Eigen::Vector2f &screen_offset) {
    float theta_stride = screen_offset.norm() * PI / std::sqrt(2);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);
    Eigen::Vector3f axis;
    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f coordy_proj = scene->worldSpaceToNDCSpace(coord_y);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToNDCSpace(coord_z);
        Eigen::Vector3f tmp = coordy_proj - coordz_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_x;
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
        break;
    }
    default:
        return Eigen::Matrix4f::Identity();
        break;
    }
    // update coordinates
    Eigen::Matrix4f rot = TransformUtils::rotate(Eigen::Matrix4f::Identity(), theta_stride, axis);

    // Eigen::Matrix4f prev_mat = transform_mat;
    // rotate_mat = rot * rotate_mat;
    // transform_mat = translate_mat * rotate_mat * scale_mat;

    // Eigen::Matrix4f trans = transform_mat * prev_mat.inverse();

    if (!is_fixed) {
        Eigen::Vector4f tmp_coord = Eigen::Vector4f(coord_x.x(), coord_x.y(), coord_x.z(), 1.0);
        tmp_coord = rot * tmp_coord;
        coord_x = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());

        tmp_coord = Eigen::Vector4f(coord_y.x(), coord_y.y(), coord_y.z(), 1.0);
        tmp_coord = rot * tmp_coord;
        coord_y = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());

        tmp_coord = Eigen::Vector4f(coord_z.x(), coord_z.y(), coord_z.z(), 1.0);
        tmp_coord = rot * tmp_coord;
        coord_z = Eigen::Vector3f(tmp_coord.x(), tmp_coord.y(), tmp_coord.z());

        cube_center.primitiveRotate(theta_stride, axis);
        move_x.primitiveRotate(theta_stride, axis);
        move_y.primitiveRotate(theta_stride, axis);
        move_z.primitiveRotate(theta_stride, axis);
        cube_x.primitiveRotate(theta_stride, axis);
        cube_y.primitiveRotate(theta_stride, axis);
        cube_z.primitiveRotate(theta_stride, axis);
        scale_x.primitiveRotate(theta_stride, axis);
        scale_y.primitiveRotate(theta_stride, axis);
        scale_z.primitiveRotate(theta_stride, axis);

        rotate_x.primitiveRotate(theta_stride, axis);
        rotate_y.primitiveRotate(theta_stride, axis);
        rotate_z.primitiveRotate(theta_stride, axis);
    }

    return rot;
}

Eigen::Matrix4f CoordinateComponentor::updatePosition(const Eigen::Vector2f &screen_offset) {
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

void CoordinateComponentor::updateActiveComponent(Ray3f &ray) {
    Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);
        Intersection intersect_x;
        move_x.rayIntersect(ray, intersect_x);
        Intersection intersect_y;
        move_y.rayIntersect(ray, intersect_y);
        Intersection intersect_z;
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
        Intersection intersect_x, intersect_y, intersect_z;
        cube_x.rayIntersect(ray, intersect_x);
        cube_y.rayIntersect(ray, intersect_y);
        cube_z.rayIntersect(ray, intersect_z);

        Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);

        Intersection intersect_sx, intersect_sy, intersect_sz;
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
        Intersection intersect_x, intersect_y, intersect_z;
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

void CoordinateComponentor::highlightHitComponent(Ray3f &ray) {
    Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);
        Intersection intersect_x, intersect_y, intersect_z;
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
        Intersection intersect_x, intersect_y, intersect_z;
        cube_x.rayIntersect(ray, intersect_x);
        cube_y.rayIntersect(ray, intersect_y);
        cube_z.rayIntersect(ray, intersect_z);

        Intersection intersect_c;
        cube_center.rayIntersect(ray, intersect_c);

        Intersection intersect_sx, intersect_sy, intersect_sz;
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
        Intersection intersect_x, intersect_y, intersect_z;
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

void CoordinateComponentor::addToScene(Scene *sc) {
    cube_center.addToScene(sc);
    cube_x.addToScene(sc);
    cube_y.addToScene(sc);
    cube_z.addToScene(sc);
    scale_x.addToScene(sc);
    scale_y.addToScene(sc);
    scale_z.addToScene(sc);
    // move_coord object
    move_x.addToScene(sc);
    move_y.addToScene(sc);
    move_z.addToScene(sc);
    // rotate_coord object
    rotate_x.addToScene(sc);
    rotate_y.addToScene(sc);
    rotate_z.addToScene(sc);

    scene = sc;
}

void CoordinateComponentor::render() {
    glClear(GL_DEPTH_BUFFER_BIT);
    Eigen::Matrix4f prev_mat = transform_mat;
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
    cube_center.primitiveScale(coord_scale_vec);
    move_x.primitiveScale(coord_scale_vec);
    move_y.primitiveScale(coord_scale_vec);
    move_z.primitiveScale(coord_scale_vec);

    cube_x.primitiveScale(coord_scale_vec);
    cube_y.primitiveScale(coord_scale_vec);
    cube_z.primitiveScale(coord_scale_vec);

    scale_x.primitiveScale(coord_scale_vec);
    scale_y.primitiveScale(coord_scale_vec);
    scale_z.primitiveScale(coord_scale_vec);

    rotate_x.primitiveScale(coord_scale_vec);
    rotate_y.primitiveScale(coord_scale_vec);
    rotate_z.primitiveScale(coord_scale_vec);
    coord_scale_vec.x() = factor;
    coord_scale_vec.y() = factor;
    coord_scale_vec.z() = factor;
    switch (mode) {
    case MOVE_MODE:
        if (active_component == COMPONENT_CENTER || hit_component == COMPONENT_CENTER)
            cube_center.renderSilhouette();
        else if (active_component == COMPONENT_X || hit_component == COMPONENT_X)
            move_x.renderSilhouette();
        else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y)
            move_y.renderSilhouette();
        else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z)
            move_z.renderSilhouette();
        cube_center.renderAsCoordinates(Eigen::Vector3f(1.0, 0.84, 0.0));
        move_x.renderFace();
        move_y.renderFace();
        move_z.renderFace();
        break;
    case SCALE_MODE:
        if (active_component == COMPONENT_CENTER || hit_component == COMPONENT_CENTER)
            cube_center.renderSilhouette();
        else if (active_component == COMPONENT_X || hit_component == COMPONENT_X) {
            cube_x.renderSilhouette();
            scale_x.renderSilhouette();
        } else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y) {
            cube_y.renderSilhouette();
            scale_y.renderSilhouette();
        } else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z) {
            cube_z.renderSilhouette();
            scale_z.renderSilhouette();
        }
        cube_center.renderAsCoordinates(Eigen::Vector3f(1.0, 0.84, 0.0));
        cube_x.renderAsCoordinates(Eigen::Vector3f(1.0, 0.0, 0.0));
        cube_y.renderAsCoordinates(Eigen::Vector3f(0.0, 1.0, 0.0));
        cube_z.renderAsCoordinates(Eigen::Vector3f(0.0, 0.0, 1.0));
        scale_x.renderAsCoordinates(Eigen::Vector3f(1.0, 0.84, 0.0));
        scale_y.renderAsCoordinates(Eigen::Vector3f(1.0, 0.84, 0.0));
        scale_z.renderAsCoordinates(Eigen::Vector3f(1.0, 0.84, 0.0));
        break;
    case ROTATE_MODE:
        if (active_component == COMPONENT_X || hit_component == COMPONENT_X)
            rotate_x.renderSilhouette();
        else if (active_component == COMPONENT_Y || hit_component == COMPONENT_Y)
            rotate_y.renderSilhouette();
        else if (active_component == COMPONENT_Z || hit_component == COMPONENT_Z)
            rotate_z.renderSilhouette();
        rotate_x.renderFace();
        rotate_y.renderFace();
        rotate_z.renderFace();
        break;
    }
}

} // namespace Vernon
