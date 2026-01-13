#include "light.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include "logger/logger.h"
#include <limits>

namespace vernon {

PointLight::PointLight(const Eigen::Vector3f &position, const Eigen::Vector3f &intensity,
                       const LightAttenuation &attenuation)
    : Light(LightType::POINT_LIGHT), _position(position), _intensity(intensity), attenuation_param(attenuation) {
    generateAttenuationGeometry(5.0 / 256.0);
    // generateAttenuationGeometry(1.4);
}

geometry::PolygonMesh *PointLight::attenuationGeometry() {
    return nullptr;
    /// TODO: change to a surface mesh
    // return mesh;
}

// limit_I = I_max / (constant + linear * distance + quadratic * distance ^ 2), limit_I should be a small value
// distance = -linear + sqrt(linear^2 - 4 * quadratic * (constant - I_max / limit_I)) / (2 * quadratic)
void PointLight::generateAttenuationGeometry(float limit_intensity) {
    float light_max = _intensity.maxCoeff();
    float radius =
        (-attenuation_param.linear +
         std::sqrt(attenuation_param.linear * attenuation_param.linear -
                   4 * attenuation_param.quadratic * (attenuation_param.constant - light_max / limit_intensity))) /
        (2 * attenuation_param.quadratic);
    utils::println("light max={}", light_max);
    utils::println("position={}, radius={}", _position, radius);
    // create attenuation geometry
    SphereMeshCreator sphere_creator(radius, _position);
    auto sphere = std::make_shared<NonDeformableMesh>();
    sphere_creator.build(sphere.get());
    comp = addGeometryComponent<NonDeformableMeshComponent>("Attenuation Geometry");
    comp->setMesh(sphere);
    comp->setMaterial(utils::makeCopyOnWrite<render::BlinnPhongMaterial>());
}

Eigen::Matrix4f PointLight::calcLightVPMatrix(const geometry::Frustum3f &field, int width, int height) {
    Eigen::Vector3f direction = field.center() - _position;
    Eigen::Vector3f light_target = _position + direction;

    Eigen::Matrix4f light_view = utils::lookAt(_position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));

    std::vector<Eigen::Vector4f> aabb(8);
    // bottom
    aabb[0] = Eigen::Vector4f(field.near_left_bottom.x(), field.near_left_bottom.y(), field.near_left_bottom.z(), 1.0);
    aabb[1] =
        Eigen::Vector4f(field.near_right_bottom.x(), field.near_right_bottom.y(), field.near_right_bottom.z(), 1.0);
    aabb[2] = Eigen::Vector4f(field.far_left_bottom.x(), field.far_left_bottom.y(), field.far_left_bottom.z(), 1.0);
    aabb[3] = Eigen::Vector4f(field.far_right_bottom.x(), field.far_right_bottom.y(), field.far_right_bottom.z(), 1.0);
    // top
    aabb[4] = Eigen::Vector4f(field.near_left_top.x(), field.near_left_top.y(), field.near_left_top.z(), 1.0);
    aabb[5] = Eigen::Vector4f(field.near_right_top.x(), field.near_right_top.y(), field.near_right_top.z(), 1.0);
    aabb[6] = Eigen::Vector4f(field.far_left_top.x(), field.far_left_top.y(), field.far_left_top.z(), 1.0);
    aabb[7] = Eigen::Vector4f(field.far_right_top.x(), field.far_right_top.y(), field.far_right_top.z(), 1.0);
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

    Eigen::Matrix4f projection = utils::perspective(utils::radians(90.f), aspect, 0.1f, 0.2f + range_z);
    return projection * light_view;
}

Eigen::Matrix4f PointLight::calcLightVPMatrix(const geometry::AxisAlignedBound3f &bound, int width, int height) {
    Eigen::Vector3f direction = bound.center() - _position;
    Eigen::Vector3f light_target = _position + direction;

    Eigen::Matrix4f light_view = utils::lookAt(_position, light_target, Eigen::Vector3f(0.0, 1.0, 0.0));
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

    Eigen::Matrix4f projection = utils::perspective(utils::radians(90.f), aspect, 0.1f, 0.2f + range_z);
    return projection * light_view;
}

Eigen::Matrix4f DirectionalLight::calcLightVPMatrix(const geometry::Frustum3f &field, int width, int height) {
    Eigen::Vector3f position = field.center() - _direction;
    utils::println("near_left_bottom={}", field.near_left_bottom);
    utils::println("near_left_top={}", field.near_left_top);
    utils::println("near_right_top={}", field.near_right_top);
    utils::println("near_right_bottom={}", field.near_right_bottom);

    utils::println("far_left_bottom={}", field.far_left_bottom);
    utils::println("far_left_top={}", field.far_left_top);
    utils::println("far_right_top={}", field.far_right_top);
    utils::println("far_right_bottom={}", field.far_right_bottom);
    Eigen::Matrix4f light_view = utils::lookAt(position, field.center(), Eigen::Vector3f(0.0, 1.0, 0.0));
    std::vector<Eigen::Vector4f> aabb(8);
    // bottom
    aabb[0] = Eigen::Vector4f(field.near_left_bottom.x(), field.near_left_bottom.y(), field.near_left_bottom.z(), 1.0);
    aabb[1] =
        Eigen::Vector4f(field.near_right_bottom.x(), field.near_right_bottom.y(), field.near_right_bottom.z(), 1.0);
    aabb[2] = Eigen::Vector4f(field.far_left_bottom.x(), field.far_left_bottom.y(), field.far_left_bottom.z(), 1.0);
    aabb[3] = Eigen::Vector4f(field.far_right_bottom.x(), field.far_right_bottom.y(), field.far_right_bottom.z(), 1.0);
    // top
    aabb[4] = Eigen::Vector4f(field.near_left_top.x(), field.near_left_top.y(), field.near_left_top.z(), 1.0);
    aabb[5] = Eigen::Vector4f(field.near_right_top.x(), field.near_right_top.y(), field.near_right_top.z(), 1.0);
    aabb[6] = Eigen::Vector4f(field.far_left_top.x(), field.far_left_top.y(), field.far_left_top.z(), 1.0);
    aabb[7] = Eigen::Vector4f(field.far_right_top.x(), field.far_right_top.y(), field.far_right_top.z(), 1.0);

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
    float scale = 0.5;
    float range_x = max_x - min_x;
    float range_y = max_y - min_y;
    float range_z = max_z - min_z;
    float aspect = static_cast<float>(width) / static_cast<float>(height);
    float tmp_range_x = range_y * aspect;
    if (tmp_range_x > range_x)
        range_x = tmp_range_x;
    range_y = range_x / aspect;
    utils::println("range_x={}, range_y={}, range_z={}", range_x, range_y, range_z);

    position = field.center() - (range_z / 2 + 0.1) * _direction.normalized();
    light_view = utils::lookAt(position, field.center(), Eigen::Vector3f(0.0, 1.0, 0.0));
    utils::println("position={}, field center={}", position, field.center());
    // utils::println("light_view={}", light_view);
    Eigen::Matrix4f projection =
        utils::ortho(-range_x * scale, range_x * scale, -range_y * scale, range_y * scale, 0.1f, 0.2f + range_z);

    return projection * light_view;
}

Eigen::Matrix4f DirectionalLight::calcLightVPMatrix(const geometry::AxisAlignedBound3f &bound, int width, int height) {
    Eigen::Vector3f position = bound.center() - _direction;

    Eigen::Matrix4f light_view = utils::lookAt(position, bound.center(), Eigen::Vector3f(0.0, 1.0, 0.0));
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
    if (tmp_range_x > range_x)
        range_x = tmp_range_x;
    range_y = range_x / aspect;
    // utils::println("range_x={}, range_y={}, range_z={}", range_x, range_y, range_z);
    Eigen::Vector3f new_center = light_view.inverse().block(0, 0, 3, 3) * center;
    position = new_center - (range_z / 2 + 0.1) * _direction.normalized();
    light_view = utils::lookAt(position, new_center, Eigen::Vector3f(0.0, 1.0, 0.0));
    // utils::println("position={}, bound center={}", position, new_center);
    // utils::println("light_view={}", light_view);
    Eigen::Matrix4f projection =
        utils::ortho(-range_x * scale, range_x * scale, -range_y * scale, range_y * scale, 0.1f, 0.1f + range_z);

    return projection * light_view;
}

} // namespace vernon
