#include "light.h"
#include "utils/transform.h"
#include <limits>

namespace Vernon {

Eigen::Matrix4f PointLight::calcLightVPMatrix(const Geometry::BoundBox3f &bound, int width, int height) {
    Eigen::Vector3f direction = bound.center() - _position;
    Eigen::Vector3f light_target = _position + direction;

    Eigen::Matrix4f light_view = Utils::lookAt(_position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));
    Eigen::Vector3f left_bottom = bound.minVertex();
    Eigen::Vector3f right_top = bound.maxVertex();

    std::vector<Eigen::Vector4f> aabb(8);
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
    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    Eigen::Vector3f center(0, 0, 0);
    for (int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x() < min_x ? aabb[i].x() : min_x;
        min_y = aabb[i].y() < min_y ? aabb[i].y() : min_y;
        min_z = aabb[i].z() < min_z ? aabb[i].z() : min_z;

        max_x = aabb[i].x() > max_x ? aabb[i].x() : max_x;
        max_y = aabb[i].y() > max_y ? aabb[i].y() : max_y;
        max_z = aabb[i].z() > max_z ? aabb[i].z() : max_z;
        center += aabb[i].head<3>();
    }
    center /= 8.0;
    float scale = 0.6;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    float tmp_range_x = range_y * aspect;
    if (tmp_range_x < width)
        range_x = width;
    range_y = range_x / aspect;

    Eigen::Matrix4f projection = Utils::perspective(Utils::radians(90.f), aspect, 0.1f, 0.2f + range_z);
    return projection * light_view;
}

Eigen::Matrix4f DirectionalLight::calcLightVPMatrix(const Geometry::BoundBox3f &bound, int width, int height) {
    Eigen::Vector3f position = bound.center() - _direction;
    Eigen::Matrix4f light_view = Utils::lookAt(position, bound.center(), Eigen::Vector3f(0.0, 1.0, 0.0));
    Eigen::Vector3f left_bottom = bound.minVertex();
    Eigen::Vector3f right_top = bound.maxVertex();
    std::vector<Eigen::Vector4f> aabb(8);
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

    float min_x = std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float min_z = std::numeric_limits<float>::max();
    float max_x = -min_x;
    float max_y = -min_y;
    float max_z = -min_z;
    Eigen::Vector3f center(0, 0, 0);
    for (int i = 0; i < 8; ++i) {
        aabb[i] = light_view * aabb[i];
        min_x = aabb[i].x() < min_x ? aabb[i].x() : min_x;
        min_y = aabb[i].y() < min_y ? aabb[i].y() : min_y;
        min_z = aabb[i].z() < min_z ? aabb[i].z() : min_z;

        max_x = aabb[i].x() > max_x ? aabb[i].x() : max_x;
        max_y = aabb[i].y() > max_y ? aabb[i].y() : max_y;
        max_z = aabb[i].z() > max_z ? aabb[i].z() : max_z;
        center += aabb[i].head<3>();
    }
    center /= 8.0;
    float scale = 0.6;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    float tmp_range_x = range_y * aspect;
    if (tmp_range_x < width)
        range_x = width;
    range_y = range_x / aspect;

    position = center - (range_z / 2 + 0.1) * _direction.normalized();
    light_view = Utils::lookAt(position, bound.center(), Eigen::Vector3f(0.0, 1.0, 0.0));
    Eigen::Matrix4f projection =
        Utils::ortho(-range_x * scale, range_x * scale, -range_y * scale, range_y * scale, 0.1f, 0.2f + range_z);
    return projection * light_view;
}

} // namespace Vernon
