#ifndef LIGHT_H
#define LIGHT_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

enum LightType { POINT_LIGHT, DIRECTIONAL_LIGHT };

class Light {
public:
    Light() {
        intensity = Eigen::Vector3f::Zero();
        position = Eigen::Vector3f::Zero();
        type = POINT_LIGHT;
    }
    Light(Eigen::Vector3f &inten, Eigen::Vector3f &pos) {
        intensity = inten;
        position = pos;
        type = POINT_LIGHT;
    }
    Light(const Light &l) {
        intensity = l.intensity;
        position = l.position;
        type = l.type;
    }
    Eigen::Vector3f intensity;
    Eigen::Vector3f position;
    LightType type;
};

class DirectionalLight : public Light {
public:
    DirectionalLight() : Light() { type = DIRECTIONAL_LIGHT; }
    DirectionalLight(Eigen::Vector3f &inten, Eigen::Vector3f &pos,
                     Eigen::Vector3f &dir)
        : Light(inten, pos), direction(dir) {
        type = DIRECTIONAL_LIGHT;
    }
    DirectionalLight(const DirectionalLight &dl) {
        intensity = dl.intensity;
        direction = dl.intensity;
        position = dl.position;
        type = dl.type;
    }
    Eigen::Vector3f direction;
};

#endif
