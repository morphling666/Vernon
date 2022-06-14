#ifndef LIGHT_H
#define LIGHT_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

enum LightType { POINT_LIGHT, DIRECTIONAL_LIGHT };

class Light {
public:
    virtual glm::mat4 getLightVPMatrix(Eigen::Vector3f &left_bottom,
                                       Eigen::Vector3f &right_top) = 0;
    LightType type;
    Eigen::Vector3f position;
    virtual ~Light() {}
};

class PointLight : public Light {
public:
    PointLight() {
        position = Eigen::Vector3f(0, 100, 100);
        intensity = Eigen::Vector3f(10000, 10000, 10000);
        type = POINT_LIGHT;
    }
    PointLight(Eigen::Vector3f &inten, Eigen::Vector3f &pos) {
        intensity = inten;
        position = pos;
        type = POINT_LIGHT;
    }
    PointLight(const PointLight &l) {
        intensity = l.intensity;
        position = l.position;
        type = l.type;
    }
    PointLight &operator=(const PointLight &l) {
        intensity = l.intensity;
        position = l.position;
        type = l.type;
        return *this;
    }
    glm::mat4 getLightVPMatrix(Eigen::Vector3f &left_bottom,
                               Eigen::Vector3f &right_top);
    Eigen::Vector3f intensity;
    ~PointLight() {}
};

// class Light {
// public:
//    Light() {
//        intensity = Eigen::Vector3f::Zero();
//        position = Eigen::Vector3f::Zero();
//        type = POINT_LIGHT;
//    }
//    Light(Eigen::Vector3f &inten, Eigen::Vector3f &pos) {
//        intensity = inten;
//        position = pos;
//        type = POINT_LIGHT;
//    }
//    Light(const Light &l) {
//        intensity = l.intensity;
//        position = l.position;
//        type = l.type;
//    }
//    Eigen::Vector3f intensity;
//    Eigen::Vector3f position;
//    LightType type;
//};

class DirectionalLight : public Light {
public:
    DirectionalLight() {
        position = Eigen::Vector3f(0, 100, 100);
        direction = Eigen::Vector3f(0, -1, -1);
        radiance = Eigen::Vector3f(10, 10, 10);
        type = DIRECTIONAL_LIGHT;
    }
    DirectionalLight(Eigen::Vector3f &rad, Eigen::Vector3f &dir,
                     Eigen::Vector3f &pos) {
        direction = dir;
        radiance = rad;
        position = pos;
        type = DIRECTIONAL_LIGHT;
    }
    DirectionalLight(const DirectionalLight &dl) {
        direction = dl.direction;
        radiance = dl.radiance;
        position = dl.position;
        type = dl.type;
    }
    DirectionalLight &operator=(DirectionalLight &dl) {
        direction = dl.direction;
        radiance = dl.radiance;
        position = dl.position;
        type = dl.type;
        return *this;
    }
    glm::mat4 getLightVPMatrix(Eigen::Vector3f &left_bottom,
                               Eigen::Vector3f &right_top);
    Eigen::Vector3f direction;
    Eigen::Vector3f radiance;
    ~DirectionalLight() {}
};

#endif
