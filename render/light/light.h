#ifndef LIGHT_H
#define LIGHT_H

#include <eigen3/Eigen/Eigen>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace Vernon {

enum LightType { POINT_LIGHT, DIRECTIONAL_LIGHT, SPOT_LIGHT };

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
        constant = 1.0;
        linear = 0.0014;
        quadratic = 0.000007;
        position = Eigen::Vector3f(0, 100, 100);
        intensity = Eigen::Vector3f(10000, 10000, 10000);
        type = POINT_LIGHT;
    }
    PointLight(Eigen::Vector3f &inten, Eigen::Vector3f &pos) {
        constant = 1.0;
        linear = 0.0014;
        quadratic = 0.000007;
        intensity = inten;
        position = pos;
        type = POINT_LIGHT;
    }
    PointLight(const PointLight &l) {
        constant = l.constant;
        linear = l.linear;
        quadratic = l.quadratic;
        intensity = l.intensity;
        position = l.position;
        type = l.type;
    }
    PointLight &operator=(const PointLight &l) {
        constant = l.constant;
        linear = l.linear;
        quadratic = l.quadratic;
        intensity = l.intensity;
        position = l.position;
        type = l.type;
        return *this;
    }
    glm::mat4 getLightVPMatrix(Eigen::Vector3f &left_bottom,
                               Eigen::Vector3f &right_top);
    Eigen::Vector3f intensity;
    // see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
    float constant;
    float linear;
    float quadratic;
    ~PointLight() {}
};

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

class SpotLight: public Light {
    SpotLight() {
        cuffoff = M_PI / 6.0;
        direction = Eigen::Vector3f(0.0f, -1.0f, 0.0f);
        position = Eigen::Vector3f(0.0f, 100.0f, 0.0f);
        type = SPOT_LIGHT;
    }
    SpotLight(const Eigen::Vector3f &pos, Eigen::Vector3f &dir, float angle) {
        direction = dir;
        position = pos;
        cuffoff = angle;
        type = SPOT_LIGHT;
    }
    SpotLight(const SpotLight &sl) {
        cuffoff = sl.cuffoff;
        direction = sl.direction;
        position = sl.position;
        type = sl.type;
    }
    SpotLight &operator=(const SpotLight &sl) {
        cuffoff = sl.cuffoff;
        direction = sl.direction;
        position = sl.position;
        type = sl.type;
        return *this;
    }
    glm::mat4 getLightVPMatrix(Eigen::Vector3f &left_bottom,
                               Eigen::Vector3f &right_top);
    Eigen::Vector3f direction;
    float cuffoff;
};

}

#endif
