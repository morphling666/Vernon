#include "coordinate.h"
#include "Scene.h"
using namespace std;
using namespace Eigen;

namespace Vernon {

Coordinator::Coordinator(): PolygonMesh() {
    faceShader.shaderDelete();
    faceShader.shaderInit(vernon_base_dir + "shaders/coordinate.vert",
                          vernon_base_dir + "shaders/coordinate.frag");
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
    for(int i = 0; i < total_size; ++i) {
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

    color = Eigen::Vector3f(1.0, 0.0, 0.0);

}

void Coordinator::setColor(const Eigen::Vector3f &rgb) {
    color = rgb;
}

void Coordinator::renderFace() {
    faceShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = viewers->getView();
    faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    faceShader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
    prepareForRender();
    Texture tex;

    for(auto mg = mesh_group.begin(); mg != mesh_group.end(); ++mg) {
        unsigned int EBO;
        glGenBuffers(1, &EBO);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        glBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            triangle_index_buffer[mg->first][mg->second.material].size() * sizeof(int),
            triangle_index_buffer[mg->first][mg->second.material].data(),
            GL_STATIC_DRAW);
        glDrawElements(
            GL_TRIANGLES,
            triangle_index_buffer[mg->first][mg->second.material].size(),
            GL_UNSIGNED_INT, 0);
        glDeleteBuffers(1, &EBO);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);

    faceShader.shaderRelease();

}

Rotator::Rotator(): PolygonMesh() {
    faceShader.shaderDelete();
    faceShader.shaderInit(vernon_base_dir + "shaders/coordinate.vert",
                          vernon_base_dir + "shaders/coordinate.frag");
    vector<Vector3f> obj_vertex;
    float inner_radius = 0.2;
    float outer_radius = 0.3;

    float theta_stride = PI / 12;
    int arc_points = 7;
    for(int i = 0; i < arc_points; ++i) {
        float theta = i * theta_stride;
        obj_vertex.emplace_back(Vector3f(inner_radius * cos(theta), inner_radius * sin(theta), 0.0));
        obj_vertex.emplace_back(Vector3f(outer_radius * cos(theta), outer_radius * sin(theta), 0.0));
    }
    int total_size = obj_vertex.size();
    for(int i = 0; i < total_size; ++i) {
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

    color = Eigen::Vector3f(1.0, 0.0, 0.0);
}

void Rotator::setColor(const Eigen::Vector3f &rgb) {
    color = rgb;
}

void Rotator::renderFace() {
    faceShader.shaderBind();
    glm::mat4x4 projection = viewers->getProjection();
    glm::mat4x4 model(1.0);
    glm::mat4x4 view = viewers->getView();
    faceShader.SetUniformLocation(glm::value_ptr(projection), MATRIX4x4, 1,
                                    "projection");
    faceShader.SetUniformLocation(glm::value_ptr(model), MATRIX4x4, 1,
                                    "model");
    faceShader.SetUniformLocation(glm::value_ptr(view), MATRIX4x4, 1, "view");

    faceShader.SetUniformLocation(color.data(), VECTOR3, 1, "color");
    Texture tex;
    prepareForRender();

    for(auto mg = mesh_group.begin(); mg != mesh_group.end(); ++mg) {
        unsigned int EBO;
        glGenBuffers(1, &EBO);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
        glBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            triangle_index_buffer[mg->first][mg->second.material].size() * sizeof(int),
            triangle_index_buffer[mg->first][mg->second.material].data(),
            GL_STATIC_DRAW);
        glDrawElements(
            GL_TRIANGLES,
            triangle_index_buffer[mg->first][mg->second.material].size(),
            GL_UNSIGNED_INT, 0);
        glDeleteBuffers(1, &EBO);
    }
    glDeleteVertexArrays(1, &VAO);
    glDeleteBuffers(1, &VBO);
    faceShader.shaderRelease();
}

CoordinateComponentor::CoordinateComponentor()
    : cube_center(0.04, 0.04, 0.04), cube_x(0.28, 0.02, 0.02), cube_y(0.02, 0.28, 0.02), cube_z(0.02, 0.02, 0.28),
      scale_x(0.04, 0.04, 0.04), scale_y(0.04, 0.04, 0.04), scale_z(0.04, 0.04, 0.04), translate_mat(1.0),
      scale_mat(1.0), rotate_mat(1.0), transform_mat(1.0)
{
    mode = MOVE_MODE;
    origin.setZero();
    coord_scale_vec.setOnes();
    coord_x = Vector3f(1.0, 0.0, 0.0);
    coord_y = Vector3f(0.0, 1.0, 0.0);
    coord_z = Vector3f(0.0, 0.0, 1.0);

    move_x.objectRotate(-PI / 2.0, Eigen::Vector3f(0.0, 0.0, 1.0));
    move_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    move_z.objectRotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    move_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));
    rotate_x.objectRotate(-PI / 2.0, Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.setColor(Eigen::Vector3f(0.0, 1.0, 0.0));
    rotate_y.objectRotate(PI / 2.0, Eigen::Vector3f(1.0, 0.0, 0.0));
    rotate_z.setColor(Eigen::Vector3f(0.0, 0.0, 1.0));

    cube_x.changeToCoordinatesShader();
    cube_y.changeToCoordinatesShader();
    cube_z.changeToCoordinatesShader();

    cube_center.changeToCoordinatesShader();
    scale_x.changeToCoordinatesShader();
    scale_y.changeToCoordinatesShader();
    scale_z.changeToCoordinatesShader();

    cube_x.objectTranslate(Eigen::Vector3f(0.15, 0.0, 0.0));
    cube_y.objectTranslate(Eigen::Vector3f(0.0, 0.15, 0.0));
    cube_z.objectTranslate(Eigen::Vector3f(0.0, 0.0, 0.15));

    scale_x.objectTranslate(Eigen::Vector3f(0.3, 0.0, 0.0));
    scale_y.objectTranslate(Eigen::Vector3f(0.0, 0.3, 0.0));
    scale_z.objectTranslate(Eigen::Vector3f(0.0, 0.0, 0.3));
}

void CoordinateComponentor::updateOrigin(const Eigen::Vector3f &o, const BoundBox &box) {
    Eigen::Vector3f move_vector = o - origin;
    origin = o;
    float x_len = box.maxVertex.x() - box.minVertex.x();
    float y_len = box.maxVertex.y() - box.minVertex.y();
    float z_len = box.maxVertex.z() - box.minVertex.z();
    float avg_len = (x_len + y_len + z_len) / 3.0;
    glm::mat4 prev_mat = transform_mat;

    glm::mat4 coord_scale_mat = glm::scale(glm::mat4(1.0), glm::vec3(avg_len / coord_scale_vec.x(),
                                                                     avg_len / coord_scale_vec.y(),
                                                                     avg_len / coord_scale_vec.z()));
    coord_scale_vec = Eigen::Vector3f(avg_len, avg_len, avg_len);

    glm::mat4 trans = glm::translate(glm::mat4(1.0), glm::vec3(move_vector.x(), move_vector.y(), move_vector.z()));
    translate_mat = trans * translate_mat;
    transform_mat = translate_mat * rotate_mat * scale_mat;

    glm::mat4 coord_trans = transform_mat * coord_scale_mat * glm::inverse(prev_mat);
    // scale coordinate accoording ti boundbox size
    cube_center.objectTransform(coord_trans);
    move_x.objectTransform(coord_trans);
    move_y.objectTransform(coord_trans);
    move_z.objectTransform(coord_trans);

    cube_x.objectTransform(coord_trans);
    cube_y.objectTransform(coord_trans);
    cube_z.objectTransform(coord_trans);
    scale_x.objectTransform(coord_trans);
    scale_y.objectTransform(coord_trans);
    scale_z.objectTransform(coord_trans);

    rotate_x.objectTransform(coord_trans);
    rotate_y.objectTransform(coord_trans);
    rotate_z.objectTransform(coord_trans);

}

glm::mat4 CoordinateComponentor::updateMove(const Eigen::Vector2f &screen_offset) {
    float scale_factor = 1.0;
    Eigen::Vector3f move_vector(0.0, 0.0, 0.0);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);

    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToProjectionSpace(origin + coord_x);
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
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToProjectionSpace(origin + coord_y);
        Eigen::Vector3f tmp = coordy_proj - origin_proj;
        tmp.z() = 0.0;
        float len = tmp.norm();
        scale_factor = proj_space_vec.dot(tmp.normalized()) / len;
        move_vector = coord_y * scale_factor;
        break;
    }
    case COMPONENT_Z: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToProjectionSpace(origin + coord_z);
        Eigen::Vector3f tmp = coordz_proj - origin_proj;
        tmp.z() = 0.0;
        float len = tmp.norm();
        scale_factor = proj_space_vec.dot(tmp.normalized()) / len;
        move_vector = coord_z * scale_factor;
        cout<<"move="<<tmp<<endl;
        cout<<"sc="<<screen_offset<<endl;
        break;
    }
    case COMPONENT_CENTER:
        move_vector = -scene->getCamera().u * screen_offset.x() + scene->getCamera().v * screen_offset.y();
        break;
    default:
        break;
    }
    // update coordinates render object
    cube_center.objectTranslate(move_vector);
    move_x.objectTranslate(move_vector);
    move_y.objectTranslate(move_vector);
    move_z.objectTranslate(move_vector);

    cube_x.objectTranslate(move_vector);
    cube_y.objectTranslate(move_vector);
    cube_z.objectTranslate(move_vector);
    scale_x.objectTranslate(move_vector);
    scale_y.objectTranslate(move_vector);
    scale_z.objectTranslate(move_vector);

    rotate_x.objectTranslate(move_vector);
    rotate_y.objectTranslate(move_vector);
    rotate_z.objectTranslate(move_vector);

    glm::mat4 prev_mat = transform_mat;
    origin += move_vector;
    glm::mat4 trans = glm::translate(glm::mat4(1.0), glm::vec3(move_vector.x(), move_vector.y(), move_vector.z()));
    translate_mat = trans * translate_mat;
    transform_mat = translate_mat * rotate_mat * scale_mat;
    return trans;

}

glm::mat4 CoordinateComponentor::updateScale(const Eigen::Vector2f &screen_offset) {
    float scale_factor = 1.0;
    Eigen::Vector3f scale_vector(1.0, 1.0, 1.0);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);
    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToProjectionSpace(origin + coord_x);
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
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToProjectionSpace(origin + coord_y);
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
        Eigen::Vector3f origin_proj = scene->worldSpaceToProjectionSpace(origin);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToProjectionSpace(origin + coord_z);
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
    glm::mat4 prev_mat = transform_mat;
    scale_mat = glm::scale(scale_mat, glm::vec3(scale_vector.x(), scale_vector.y(), scale_vector.z()));
    transform_mat = translate_mat * rotate_mat * scale_mat;
    return transform_mat * glm::inverse(prev_mat);
}

glm::mat4 CoordinateComponentor::updateRotate(const Eigen::Vector2f &screen_offset) {
    float theta_stride = screen_offset.norm() * PI / std::sqrt(2);
    Eigen::Vector3f proj_space_vec(screen_offset.x(), screen_offset.y(), 0.0);
    Eigen::Vector3f axis;
    switch (active_component) {
    case COMPONENT_X: {
        Eigen::Vector3f coordy_proj = scene->worldSpaceToProjectionSpace(coord_y);
        Eigen::Vector3f coordz_proj = scene->worldSpaceToProjectionSpace(coord_z);
        Eigen::Vector3f tmp = coordy_proj - coordz_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_x;
        break;
    }
    case COMPONENT_Y: {
        Eigen::Vector3f coordz_proj = scene->worldSpaceToProjectionSpace(coord_z);
        Eigen::Vector3f coordx_proj = scene->worldSpaceToProjectionSpace(coord_x);
        Eigen::Vector3f tmp = coordz_proj - coordx_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_y;
        break;
    }
    case COMPONENT_Z: {
        Eigen::Vector3f coordx_proj = scene->worldSpaceToProjectionSpace(coord_x);
        Eigen::Vector3f coordy_proj = scene->worldSpaceToProjectionSpace(coord_y);
        Eigen::Vector3f tmp = coordx_proj - coordy_proj;
        tmp.z() = 0.0;
        if (proj_space_vec.dot(tmp) > 0)
            theta_stride = -theta_stride;
        axis = coord_z;
        break;
    }
    default:
        return glm::mat4(1.0);
        break;
    }
    // update coordinates
    glm::mat4 rot = glm::rotate(glm::mat4(1.0), theta_stride, glm::vec3(axis.x(), axis.y(), axis.z()));

    glm::mat4 prev_mat = transform_mat;
    rotate_mat = rot * rotate_mat;
    transform_mat = translate_mat * rotate_mat * scale_mat;

    glm::mat4 trans = transform_mat * glm::inverse(prev_mat);

    glm::vec4 tmp_coord = glm::vec4(coord_x.x(), coord_x.y(), coord_x.z(), 1.0);
    tmp_coord = rot * tmp_coord;
    coord_x = Eigen::Vector3f(tmp_coord.x, tmp_coord.y, tmp_coord.z);

    tmp_coord = glm::vec4(coord_y.x(), coord_y.y(), coord_y.z(), 1.0);
    tmp_coord = rot * tmp_coord;
    coord_y = Eigen::Vector3f(tmp_coord.x, tmp_coord.y, tmp_coord.z);

    tmp_coord = glm::vec4(coord_z.x(), coord_z.y(), coord_z.z(), 1.0);
    tmp_coord = rot * tmp_coord;
    coord_z = Eigen::Vector3f(tmp_coord.x, tmp_coord.y, tmp_coord.z);

    cube_center.objectTransform(trans);
    move_x.objectTransform(trans);
    move_y.objectTransform(trans);
    move_z.objectTransform(trans);
    cube_x.objectTransform(trans);
    cube_y.objectTransform(trans);
    cube_z.objectTransform(trans);
    scale_x.objectTransform(trans);
    scale_y.objectTransform(trans);
    scale_z.objectTransform(trans);

    rotate_x.objectTransform(trans);
    rotate_y.objectTransform(trans);
    rotate_z.objectTransform(trans);

    return trans;
}

glm::mat4 CoordinateComponentor::updatePosition(const Eigen::Vector2f &screen_offset) {
    glm::mat4 trans(1.0);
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

void CoordinateComponentor::updateActiveComponent(Ray &ray) {
    Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Intersection intersect_c = cube_center.rayIntersect(ray);
        Intersection intersect_x = move_x.rayIntersect(ray);
        Intersection intersect_y = move_y.rayIntersect(ray);
        Intersection intersect_z = move_z.rayIntersect(ray);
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
        Intersection intersect_c = cube_center.rayIntersect(ray);
        Intersection intersect_x = cube_x.rayIntersect(ray);
        Intersection intersect_y = cube_y.rayIntersect(ray);
        Intersection intersect_z = cube_z.rayIntersect(ray);

        Intersection intersect_sx = scale_x.rayIntersect(ray);
        Intersection intersect_sy = scale_y.rayIntersect(ray);
        Intersection intersect_sz = scale_z.rayIntersect(ray);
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
        Intersection intersect_x = rotate_x.rayIntersect(ray);
        Intersection intersect_y = rotate_y.rayIntersect(ray);
        Intersection intersect_z = rotate_z.rayIntersect(ray);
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

void CoordinateComponentor::highlightHitComponent(Ray &ray) {
    Intersection intersect;
    intersect.t = std::numeric_limits<float>::max();
    switch (mode) {
    case MOVE_MODE: {
        Intersection intersect_c = cube_center.rayIntersect(ray);
        Intersection intersect_x = move_x.rayIntersect(ray);
        Intersection intersect_y = move_y.rayIntersect(ray);
        Intersection intersect_z = move_z.rayIntersect(ray);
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
        Intersection intersect_c = cube_center.rayIntersect(ray);
        Intersection intersect_x = cube_x.rayIntersect(ray);
        Intersection intersect_y = cube_y.rayIntersect(ray);
        Intersection intersect_z = cube_z.rayIntersect(ray);

        Intersection intersect_sx = scale_x.rayIntersect(ray);
        Intersection intersect_sy = scale_y.rayIntersect(ray);
        Intersection intersect_sz = scale_z.rayIntersect(ray);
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
        Intersection intersect_x = rotate_x.rayIntersect(ray);
        Intersection intersect_y = rotate_y.rayIntersect(ray);
        Intersection intersect_z = rotate_z.rayIntersect(ray);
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

}
