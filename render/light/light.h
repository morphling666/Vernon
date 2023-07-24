#ifndef LIGHT_H
#define LIGHT_H

#include "geometry/primitive.h"

namespace Vernon {

enum LightType { POINT_LIGHT, DIRECTIONAL_LIGHT, SPOT_LIGHT };

class Light : public Primitive {
public:
    Light(Primitive *parent_ = nullptr) : Primitive(parent_) {}
    virtual Eigen::Matrix4f &calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top) {
        return lightVP;
    }
    Eigen::Matrix4f &getLightVPMatrix() { return lightVP; }
    LightType type;
    Eigen::Vector3f position;
    Eigen::Matrix4f lightVP;
    virtual ~Light() {}
};

class PointLight : public Light {
public:
    PointLight(Primitive *parent_ = nullptr) : Light(parent_) {
        constant = 1.0;
        linear = 0.09;
        quadratic = 0.032;
        position = Eigen::Vector3f(0, 100, 100);
        intensity = Eigen::Vector3f(10000, 10000, 10000);
        type = POINT_LIGHT;
    }
    PointLight(const Eigen::Vector3f &inten, const Eigen::Vector3f &pos, Primitive *parent_ = nullptr)
        : Light(parent_) {
        constant = 1.0;
        linear = 0.09;
        quadratic = 0.032;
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
    Eigen::Matrix4f &calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top);
    Eigen::Vector3f intensity;
    // see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
    float constant;
    float linear;
    float quadratic;
    ~PointLight() {}
};

class DirectionalLight : public Light {
public:
    DirectionalLight(Primitive *parent_ = nullptr) : Light(parent_) {
        position = Eigen::Vector3f(0, 100, 100);
        direction = Eigen::Vector3f(0, -1, -1);
        radiance = Eigen::Vector3f(10, 10, 10);
        type = DIRECTIONAL_LIGHT;
    }
    DirectionalLight(const Eigen::Vector3f &rad, const Eigen::Vector3f &dir, const Eigen::Vector3f &pos,
                     Primitive *parent_ = nullptr)
        : Light(parent_) {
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
    Eigen::Matrix4f &calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top);
    Eigen::Vector3f direction;
    Eigen::Vector3f radiance;
    ~DirectionalLight() {}
};

class SpotLight : public PointLight {
public:
    SpotLight(Primitive *parent_ = nullptr) : PointLight(parent_) {
        constant = 1.0;
        linear = 0.09;
        quadratic = 0.032;
        cutoff = std::cos(M_PI / 12.0);
        outer_cutoff = std::cos(M_PI / 4.0);
        direction = Eigen::Vector3f(0.0f, -1.0f, 0.0f);
        position = Eigen::Vector3f(0.0f, 100.0f, 0.0f);
        intensity = Eigen::Vector3f(10000, 10000, 10000);
        type = SPOT_LIGHT;
    }
    SpotLight(const Eigen::Vector3f &pos, const Eigen::Vector3f &dir, const Eigen::Vector3f &inten, float inner,
              float outer, Primitive *parent_ = nullptr)
        : PointLight(parent_) {
        constant = 1.0;
        linear = 0.09;
        quadratic = 0.032;
        intensity = inten;
        direction = dir;
        position = pos;
        cutoff = inner;
        outer_cutoff = outer;
        type = SPOT_LIGHT;
    }
    SpotLight(const SpotLight &sl) {
        constant = sl.constant;
        linear = sl.linear;
        quadratic = sl.quadratic;
        intensity = sl.intensity;
        cutoff = sl.cutoff;
        outer_cutoff = sl.outer_cutoff;
        direction = sl.direction;
        position = sl.position;
        type = sl.type;
    }
    SpotLight &operator=(const SpotLight &sl) {
        constant = sl.constant;
        linear = sl.linear;
        quadratic = sl.quadratic;
        intensity = sl.intensity;
        cutoff = sl.cutoff;
        outer_cutoff = sl.outer_cutoff;
        direction = sl.direction;
        position = sl.position;
        type = sl.type;
        return *this;
    }
    Eigen::Matrix4f &calcLightVPMatrix(Eigen::Vector3f &left_bottom, Eigen::Vector3f &right_top);
    Eigen::Vector3f direction;
    float cutoff;
    float outer_cutoff;
};

} // namespace Vernon

#endif
