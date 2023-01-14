#include "light.h"
#include <limits>
#include <iostream>
using namespace std;
using namespace Eigen;
using namespace glm;

namespace Vernon {

mat4 PointLight::getLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    vec3 light_pos(position.x(), position.y(), position.z());
    Vector3f direction = -position;
    vec3 light_target(position.x() + direction.x(),
                position.y() + direction.y(),
                position.z() + direction.z());
    mat4 light_view = lookAt(light_pos, light_target, vec3(0.0, 1.0, 0.0));
    //cout<<"l="<<left_bottom<<" r="<<right_top<<endl;
    vector<vec4> aabb(8);
    //bottom
    aabb[0] = vec4(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = vec4(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = vec4(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = vec4(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    //top
    aabb[4] = vec4(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = vec4(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = vec4(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = vec4(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;

    for(int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x < min_x ? aabb[i].x : min_x;
        min_y = aabb[i].y < min_y ? aabb[i].y : min_y;
        min_z = aabb[i].z < min_z ? aabb[i].z : min_z;

        max_x = aabb[i].x > max_x ? aabb[i].x : max_x;
        max_y = aabb[i].y > max_y ? aabb[i].y : max_y;
        max_z = aabb[i].z > max_z ? aabb[i].z : max_z;
    }
    float box_scale = 0.0;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;

    mat4x4 projection = glm::ortho<float>(min_x - box_scale * range_x,
                                          max_x + box_scale * range_x,
                                          min_y - box_scale * range_y,
                                          max_y + box_scale * range_y,
                                          -max_z - box_scale * range_z,
                                          -min_z + box_scale * range_z);
    return projection * light_view;
}


mat4 DirectionalLight::getLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    vec3 light_pos(position.x(), position.y(), position.z());
    vec3 light_target(position.x() + direction.x(),
                position.y() + direction.y(),
                position.z() + direction.z());
    mat4 light_view = lookAt(light_pos, light_target, vec3(0.0, 1.0, 0.0));
    vector<vec4> aabb(8);
    //bottom
    aabb[0] = vec4(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = vec4(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = vec4(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = vec4(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    //top
    aabb[4] = vec4(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = vec4(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = vec4(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = vec4(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    for(int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x < min_x ? aabb[i].x : min_x;
        min_y = aabb[i].y < min_y ? aabb[i].y : min_y;
        min_z = aabb[i].z < min_z ? aabb[i].z : min_z;

        max_x = aabb[i].x > max_x ? aabb[i].x : max_x;
        max_y = aabb[i].y > max_y ? aabb[i].y : max_y;
        max_z = aabb[i].z > max_z ? aabb[i].z : max_z;
    }
    float box_scale = 0.5;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;
    mat4x4 projection = glm::ortho<float>(min_x - box_scale * range_x,
                                          max_x + box_scale * range_x,
                                          min_y - box_scale * range_y,
                                          max_y + box_scale * range_y,
                                          -max_z - box_scale * range_z,
                                          -min_z + box_scale * range_z);
    return projection * light_view;
}

glm::mat4 SpotLight::getLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    vec3 light_pos(position.x(), position.y(), position.z());
    vec3 light_target(position.x() + direction.x(),
                position.y() + direction.y(),
                position.z() + direction.z());
    mat4 light_view = lookAt(light_pos, light_target, vec3(0.0, 1.0, 0.0));
    vector<vec4> aabb(8);
    //bottom
    aabb[0] = vec4(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = vec4(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = vec4(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = vec4(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    //top
    aabb[4] = vec4(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = vec4(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = vec4(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = vec4(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    for(int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x < min_x ? aabb[i].x : min_x;
        min_y = aabb[i].y < min_y ? aabb[i].y : min_y;
        min_z = aabb[i].z < min_z ? aabb[i].z : min_z;

        max_x = aabb[i].x > max_x ? aabb[i].x : max_x;
        max_y = aabb[i].y > max_y ? aabb[i].y : max_y;
        max_z = aabb[i].z > max_z ? aabb[i].z : max_z;
    }
    float box_scale = 0.5;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;
    mat4x4 projection = glm::ortho<float>(min_x - box_scale * range_x,
                                          max_x + box_scale * range_x,
                                          min_y - box_scale * range_y,
                                          max_y + box_scale * range_y,
                                          -max_z - box_scale * range_z,
                                          -min_z + box_scale * range_z);
    return projection * light_view;
}

}
