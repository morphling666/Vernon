#ifndef LIGHT_H
#define LIGHT_H

#include "macro.h"
#include "scene/object.h"

namespace vernon {

namespace geometry {
class PolygonMesh;
}
enum class LightType { POINT_LIGHT, DIRECTIONAL_LIGHT, SPOT_LIGHT };

// see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
struct LightAttenuation {
    float constant = 1.0;
    float linear = 0.09;
    float quadratic = 0.032;
};

class Light : public Object {
public:
    Light(LightType type) : Object(), _type(type) {}
    virtual Eigen::Matrix4f calcLightVPMatrix(const geometry::Frustum3f &field, int width, int height) = 0;
    virtual Eigen::Matrix4f calcLightVPMatrix(const geometry::AxisAlignedBound3f &bound, int width, int height) = 0;
    LightType type() const { return _type; }
    virtual ~Light() = default;

protected:
    LightType _type;
};

class PointLight : public Light {
public:
    PointLight(const LightAttenuation &attenuation = LightAttenuation{})
        : PointLight(Eigen::Vector3f(0, 100, 100), Eigen::Vector3f(10000, 10000, 10000), attenuation) {}
    PointLight(const Eigen::Vector3f &position, const Eigen::Vector3f &intensity,
               const LightAttenuation &attenuation = LightAttenuation{});
    geometry::PolygonMesh *attenuationGeometry();
    virtual void generateAttenuationGeometry(float limit_intensity);
    Eigen::Vector3f &position() { return _position; }
    Eigen::Vector3f &intensity() { return _intensity; }
    LightAttenuation &attenuation() { return attenuation_param; }
    Eigen::Matrix4f calcLightVPMatrix(const geometry::Frustum3f &field, int width, int height) override;
    Eigen::Matrix4f calcLightVPMatrix(const geometry::AxisAlignedBound3f &bound, int width, int height) override;

protected:
    Eigen::Vector3f _position;
    Eigen::Vector3f _intensity;
    // see https://wiki.ogre3d.org/tiki-index.php?page=-Point+Light+Attenuation for information
    LightAttenuation attenuation_param;
    geometry::SurfaceMesh *mesh;
};

class DirectionalLight : public Light {
public:
    DirectionalLight() : DirectionalLight(Eigen::Vector3f(0, -1, -1), Eigen::Vector3f(10, 10, 10)) {}
    DirectionalLight(const Eigen::Vector3f &direction, const Eigen::Vector3f &radiance)
        : Light(LightType::DIRECTIONAL_LIGHT), _direction(direction), _radiance(radiance) {}
    Eigen::Vector3f &direction() { return _direction; }
    Eigen::Vector3f &radiance() { return _radiance; }
    Eigen::Matrix4f calcLightVPMatrix(const geometry::Frustum3f &field, int width, int height) override;
    Eigen::Matrix4f calcLightVPMatrix(const geometry::AxisAlignedBound3f &bound, int width, int height) override;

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

} // namespace vernon

#endif
