#ifndef LIGHT_H
#define LIGHT_H

#include "macro.h"
#include "scene/object.h"
namespace Vernon {

enum class LightType { POINT_LIGHT, DIRECTIONAL_LIGHT, SPOT_LIGHT };

// see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
struct LightAttenuation {
    float constant = 1.0;
    float linear = 0.09;
    float quadratic = 0.032;
};

class Light : public Geometry::Object {
public:
    Light() : Geometry::Object() {}
    virtual Eigen::Matrix4f calcLightVPMatrix(const Geometry::ViewField &field, int width, int height) = 0;
    virtual Eigen::Matrix4f calcLightVPMatrix(const Geometry::BoundBox3f &bound, int width, int height) = 0;
    LightType type() const { return _type; }
    virtual ~Light() = default;

protected:
    LightType _type;
};

class PointLight : public Light {
public:
    PointLight(const LightAttenuation &attenuation = LightAttenuation{})
        : Light(), _position(0, 100, 100), _intensity(10000, 10000, 10000), attenuation_param(attenuation) {
        _type = LightType::POINT_LIGHT;
    }
    PointLight(const Eigen::Vector3f &position, const Eigen::Vector3f &intensity,
               const LightAttenuation &attenuation = LightAttenuation{})
        : _position(position), _intensity(intensity), attenuation_param(attenuation) {
        _type = LightType::POINT_LIGHT;
    }
    Eigen::Vector3f &position() { return _position; }
    Eigen::Vector3f &intensity() { return _intensity; }
    LightAttenuation &attenuation() { return attenuation_param; }
    Eigen::Matrix4f calcLightVPMatrix(const Geometry::ViewField &field, int width, int height) override;
    Eigen::Matrix4f calcLightVPMatrix(const Geometry::BoundBox3f &bound, int width, int height) override;

protected:
    Eigen::Vector3f _position;
    Eigen::Vector3f _intensity;
    // see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
    LightAttenuation attenuation_param;
};

class DirectionalLight : public Light {
public:
    DirectionalLight() : Light(), _direction(0, -1, -1), _radiance(10, 10, 10) { _type = LightType::DIRECTIONAL_LIGHT; }
    DirectionalLight(const Eigen::Vector3f &direction, const Eigen::Vector3f &radiance)
        : _direction(direction), _radiance(radiance) {
        _type = LightType::DIRECTIONAL_LIGHT;
    }
    Eigen::Vector3f &direction() { return _direction; }
    Eigen::Vector3f &radiance() { return _radiance; }
    Eigen::Matrix4f calcLightVPMatrix(const Geometry::ViewField &field, int width, int height) override;
    Eigen::Matrix4f calcLightVPMatrix(const Geometry::BoundBox3f &bound, int width, int height) override;

protected:
    Eigen::Vector3f _direction;
    Eigen::Vector3f _radiance;
};

class SpotLight : public PointLight {
public:
    SpotLight(const LightAttenuation &attenuation = LightAttenuation{})
        : PointLight(Eigen::Vector3f(0.0f, 100.0f, 0.0f), Eigen::Vector3f(10000, 10000, 10000), attenuation),
          _direction(0.0f, -1.0f, 0.0f), cutoff(std::cos(M_PI / 12.0)), outer_cutoff(std::cos(M_PI / 4.0)) {
        _type = LightType::SPOT_LIGHT;
    }
    SpotLight(const Eigen::Vector3f &position, const Eigen::Vector3f &direction, const Eigen::Vector3f &intensity,
              float inner, float outer, const LightAttenuation &attenuation = LightAttenuation{})
        : PointLight(position, intensity, attenuation), _direction(direction), cutoff(inner), outer_cutoff(outer) {
        _type = LightType::SPOT_LIGHT;
    }
    Eigen::Vector3f &direction() { return _direction; }
    float &inner() { return cutoff; }
    float &outer() { return outer_cutoff; }

protected:
    Eigen::Vector3f _direction;
    float cutoff;
    float outer_cutoff;
};

} // namespace Vernon

#endif
