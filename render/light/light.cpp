#include "light.h"
#include "utils/transform.h"
#include <iostream>
#include <limits>
using namespace std;
using namespace Eigen;
using namespace glm;

namespace Vernon {

Eigen::Matrix4f &PointLight::calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    Vector3f direction = -position;
    Eigen::Vector3f light_target(position.x() + direction.x(), position.y() + direction.y(),
                                 position.z() + direction.z());

    Eigen::Matrix4f light_view = TransformUtils::lookAt(position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));
    // cout<<"l="<<left_bottom<<" r="<<right_top<<endl;
    vector<Eigen::Vector4f> aabb(8);
    // bottom
    aabb[0] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = Eigen::Vector4f(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = Eigen::Vector4f(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    // top
    aabb[4] = Eigen::Vector4f(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = Eigen::Vector4f(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = Eigen::Vector4f(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = Eigen::Vector4f(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;

    for (int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x() < min_x ? aabb[i].x() : min_x;
        min_y = aabb[i].y() < min_y ? aabb[i].y() : min_y;
        min_z = aabb[i].z() < min_z ? aabb[i].z() : min_z;

        max_x = aabb[i].x() > max_x ? aabb[i].x() : max_x;
        max_y = aabb[i].y() > max_y ? aabb[i].y() : max_y;
        max_z = aabb[i].z() > max_z ? aabb[i].z() : max_z;
    }
    float box_scale = 0.0;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;

    Eigen::Matrix4f projection =
        TransformUtils::ortho(min_x - box_scale * range_x, max_x + box_scale * range_x, min_y - box_scale * range_y,
                              max_y + box_scale * range_y, -max_z - box_scale * range_z, -min_z + box_scale * range_z);
    lightVP = projection * light_view;
    return lightVP;
}

Eigen::Matrix4f &DirectionalLight::calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    Eigen::Vector3f light_target(position.x() + direction.x(), position.y() + direction.y(),
                                 position.z() + direction.z());

    Eigen::Matrix4f light_view = TransformUtils::lookAt(position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));
    // cout<<"l="<<left_bottom<<" r="<<right_top<<endl;
    vector<Eigen::Vector4f> aabb(8);
    // bottom
    aabb[0] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = Eigen::Vector4f(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = Eigen::Vector4f(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    // top
    aabb[4] = Eigen::Vector4f(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = Eigen::Vector4f(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = Eigen::Vector4f(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = Eigen::Vector4f(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;

    for (int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x() < min_x ? aabb[i].x() : min_x;
        min_y = aabb[i].y() < min_y ? aabb[i].y() : min_y;
        min_z = aabb[i].z() < min_z ? aabb[i].z() : min_z;

        max_x = aabb[i].x() > max_x ? aabb[i].x() : max_x;
        max_y = aabb[i].y() > max_y ? aabb[i].y() : max_y;
        max_z = aabb[i].z() > max_z ? aabb[i].z() : max_z;
    }
    float box_scale = 0.0;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;

    Eigen::Matrix4f projection =
        TransformUtils::ortho(min_x - box_scale * range_x, max_x + box_scale * range_x, min_y - box_scale * range_y,
                              max_y + box_scale * range_y, -max_z - box_scale * range_z, -min_z + box_scale * range_z);
    lightVP = projection * light_view;
    return lightVP;
}

Eigen::Matrix4f &SpotLight::calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
    Eigen::Vector3f light_target(position.x() + direction.x(), position.y() + direction.y(),
                                 position.z() + direction.z());

    Eigen::Matrix4f light_view = TransformUtils::lookAt(position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));
    // cout<<"l="<<left_bottom<<" r="<<right_top<<endl;
    vector<Eigen::Vector4f> aabb(8);
    // bottom
    aabb[0] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[1] = Eigen::Vector4f(right_top.x(), left_bottom.y(), left_bottom.z(), 1.0);
    aabb[2] = Eigen::Vector4f(left_bottom.x(), left_bottom.y(), right_top.z(), 1.0);
    aabb[3] = Eigen::Vector4f(right_top.x(), left_bottom.y(), right_top.z(), 1.0);
    // top
    aabb[4] = Eigen::Vector4f(left_bottom.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[5] = Eigen::Vector4f(right_top.x(), right_top.y(), left_bottom.z(), 1.0);
    aabb[6] = Eigen::Vector4f(left_bottom.x(), right_top.y(), right_top.z(), 1.0);
    aabb[7] = Eigen::Vector4f(right_top.x(), right_top.y(), right_top.z(), 1.0);
    float min_x = numeric_limits<float>::max();
    float min_y = numeric_limits<float>::max();
    float min_z = numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;

    for (int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x() < min_x ? aabb[i].x() : min_x;
        min_y = aabb[i].y() < min_y ? aabb[i].y() : min_y;
        min_z = aabb[i].z() < min_z ? aabb[i].z() : min_z;

        max_x = aabb[i].x() > max_x ? aabb[i].x() : max_x;
        max_y = aabb[i].y() > max_y ? aabb[i].y() : max_y;
        max_z = aabb[i].z() > max_z ? aabb[i].z() : max_z;
    }
    float box_scale = 0.0;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;

    Eigen::Matrix4f projection =
        TransformUtils::ortho(min_x - box_scale * range_x, max_x + box_scale * range_x, min_y - box_scale * range_y,
                              max_y + box_scale * range_y, -max_z - box_scale * range_z, -min_z + box_scale * range_z);
    lightVP = projection * light_view;
    return lightVP;
}

} // namespace Vernon
