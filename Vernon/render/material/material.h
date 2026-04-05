#ifndef MATERIAL_H
#define MATERIAL_H

#include "macro.h"
#include "render/shader.h"
#include "render/texture.h"
#include "utils/copy_on_write.hpp"

namespace vernon::render {

enum class MaterialKind : u8 { ColorMaterial, BlinnPhongMaterial, PBRMaterial, GenericMaterial };
enum class RenderQueue : u8 { Opaque = 0, Transparent = 1 };

class Material {
public:
    const std::string &name() const;

    void setName(const std::string &name);

    MaterialKind kind() const;

    virtual void loadUniformData(Shader &shader) const;

    RenderQueue queue() const { return queue_; }
    void setRenderQueue(RenderQueue queue) { queue_ = queue; }

    bool doubleSided() const { return double_sided_; }
    void setDoubleSided(bool ds) { double_sided_ = ds; }

    virtual const ShaderFeatureSet &features() const { return features_; }

    virtual ~Material();

protected:
    Material(std::string name, MaterialKind kind);

private:
    std::string name_;
    MaterialKind kind_;
    RenderQueue queue_{RenderQueue::Opaque};
    bool double_sided_{false};
    ShaderFeatureSet features_;
};

class ColorMaterial : public Material {
public:
    ColorMaterial();
    void setColor(const Eigen::Vector4f &rgba);
    void loadUniformData(Shader &shader) const override;

private:
    Eigen::Vector4f color_{1, 0, 0, 1};
};

// see http://devernay.free.fr/cours/opengl/materials.html get information

class BlinnPhongMaterial : public Material {
public:
    BlinnPhongMaterial();
    BlinnPhongMaterial(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse, Eigen::Vector3f &specular);
    void loadUniformData(Shader &shader) const override;
    /// getters
    f32 shininess() const { return shininess_; }
    f32 Ni() const { return Ni_; }
    f32 transparency() const { return d_; }
    const Eigen::Vector3f &ambientColor() const { return ambient_color_; }
    const Eigen::Vector3f &diffuseColor() const { return diffuse_color_; }
    const Eigen::Vector3f &specularColor() const { return specular_color_; }
    const Eigen::Vector3f &emissiveColor() const { return emissive_color_; }

    const render::Texture2D &diffuseMap() const { return diffuse_map_; }
    const render::Texture2D &specularMap() const { return specular_map_; }
    const render::Texture2D &ambientMap() const { return ambient_map_; }
    const render::Texture2D &normalMap() const { return normal_map_; }
    const render::Texture2D &emissiveMap() const { return emissive_map_; }
    const render::Texture2D &occlusionMap() const { return occlusion_map_; }
    f32 strength() const { return strength_; }
    i32 illumination() const { return illum_; }
    /// setters
    void setShininess(float ns) { shininess_ = ns; }
    void setNi(float ni) { Ni_ = ni; }
    void setAmbientColor(const Eigen::Vector3f &Ka);
    void setDiffuseColor(const Eigen::Vector3f &Kd);
    void setSpecularColor(const Eigen::Vector3f &Ks);
    void setEmissiveColor(const Eigen::Vector3f &Ke);
    void setTransparency(float alpha) {
        d_ = alpha;
        setRenderQueue(alpha < 1.0f ? RenderQueue::Transparent : RenderQueue::Opaque);
    }
    void setIllumModel(int illumin) { illum_ = illumin; }

    void setDiffuseMap(const render::Texture2D &diffuse_map) { diffuse_map_ = diffuse_map; }
    void setSpecularMap(const render::Texture2D &specular_map) { specular_map_ = specular_map; }
    void setAmbientMap(const render::Texture2D &ambient_map) { ambient_map_ = ambient_map; }
    void setNormalMap(const render::Texture2D &normal_map) { normal_map_ = normal_map; }
    void setEmissiveMap(const render::Texture2D &emissive_map) { emissive_map_ = emissive_map; }
    void setOcclusionMap(const render::Texture2D &occlusion_map) { occlusion_map_ = occlusion_map; }
    void setStrength(float strength) { strength_ = strength; }

    void setDiffuseMap(const std::string &filename) {
        map_kd_ = filename;
        diffuse_map_.createTexture(map_kd_, true);
    }
    void setSpecularMap(const std::string &filename) {
        map_ks_ = filename;
        specular_map_.createTexture(map_ks_, true);
    }
    ~BlinnPhongMaterial() {}

private:
    Eigen::Vector3f diffuse_color_{Eigen::Vector3f::Ones()};
    Eigen::Vector3f specular_color_{Eigen::Vector3f::Ones()};
    Eigen::Vector3f ambient_color_{Eigen::Vector3f::Ones()};
    // color of the emissive around the surface
    Eigen::Vector3f emissive_color_{Eigen::Vector3f::Zero()};
    /* optical density (aka index of refraction) in the current material. The
    values can range
    from 0.001 to 10. A value of 1.0 means that light does not bend as it passes
    through an object.*/
    f32 Ni_{1.0};
    /* focus of specular highlights in the material. Ns values normally range
    from 0 to 1000, with a high value resulting in a tight, concentrated
    highlight. */
    f32 shininess_{32.0};
    /* factor for dissolve, how much this material dissolves into the
    background. A factor of 1.0 is fully opaque. A factor of 0.0 is completely
    transparent.    */
    f32 d_{1};
    /* illum model
    0. Color on and Ambient off
    1. Color on and Ambient on
    2. Highlight on
    3. Reflection on and Ray trace on
    4. Transparency: Glass on, Reflection: Ray trace on
    5. Reflection: Fresnel on and Ray trace on
    6. Transparency: Refraction on, Reflection: Fresnel off and Ray trace on
    7. Transparency: Refraction on, Reflection: Fresnel on and Ray trace on
    8. Reflection on and Ray trace off
    9. Transparency: Glass on, Reflection: Ray trace off
    10. Casts shadows onto invisible surfaces */
    i32 illum_{1};
    std::string map_kd_; // color texture file to be applied to the diffuse
                         // reflectivity of the material
    std::string map_ks_; // color texture file to be applied to the specular
    // reflectivity of the material
    Texture2D diffuse_map_;
    Texture2D specular_map_;
    Texture2D ambient_map_;

    Texture2D normal_map_;
    // occlusion strength
    float strength_{1.0};

    Texture2D emissive_map_;
    Texture2D occlusion_map_;
};

class PBRMaterial : public Material {
public:
    PBRMaterial();
    PBRMaterial(f32 rough, f32 metallic);
    void loadUniformData(Shader &shader) const override;
    // getters
    f32 roughness() const { return roughness_; }
    f32 metallic() const { return metallic_; }
    const Eigen::Vector4f &baseColorFactor() const { return base_color_factor_; }
    const render::Texture2D &albedoMap() const { return albedo_map_; }
    const render::Texture2D &normalMap() const { return normal_map_; }
    const render::Texture2D &emissiveMap() const { return emissive_map_; }
    // setters
    void setAlbedoMap(const std::string &filename);
    void setNormalMap(const std::string &filename);
    void setRoughnessMetallic(f32 roughness, f32 metallic);
    void setRoughnessMetallic(const Texture2D &roughness_metallic);
    /// \brief if albedo map not exist, color = base_color_factor; if albedo map exists,
    /// color = base_color_factor*albedo_map
    void setBaseColorFactor(const Eigen::Vector4f &base_color_factor);
    void setAlbedoMap(const render::Texture2D &albedo_map) { albedo_map_ = albedo_map; }
    void setNormalMap(const render::Texture2D &normal_map) { normal_map_ = normal_map; }
    void setEmissiveMap(const render::Texture2D &emissive_map) { emissive_map_ = emissive_map; }
    void setOcclusionMap(const render::Texture2D &occlusion_map) { occlusion_map_ = occlusion_map; }
    void setStrength(float strength) { strength_ = strength; }
    void setEmissiveFactor(const Eigen::Vector3f &emissive_factor) { emissive_factor_ = emissive_factor; }
    void setAlphaCutoff(f32 cutoff) { alpha_cutoff_ = cutoff; }
    // clearcoat
    void setClearcoatFactor(f32 factor) { clearcoat_factor_ = factor; }
    void setClearcoatRoughness(f32 roughness) { clearcoat_roughness_ = roughness; }
    void setClearcoatMap(const render::Texture2D &map) { clearcoat_map_ = map; }
    void setClearcoatNormalMap(const render::Texture2D &map) { clearcoat_normal_map_ = map; }
    // transmission
    void setTransmissionFactor(f32 factor) { transmission_factor_ = factor; }
    void setTransmissionMap(const render::Texture2D &map) { transmission_map_ = map; }
    ~PBRMaterial() = default;

private:
    f32 roughness_{1.0};
    f32 metallic_{1.0};

    Eigen::Vector4f base_color_factor_{Eigen::Vector4f::Ones()};
    Texture2D albedo_map_;
    Texture2D normal_map_;

    Texture2D roughness_metallic_map_;

    Eigen::Vector3f emissive_factor_{Eigen::Vector3f::Zero()};
    float strength_{1.0};
    f32 alpha_cutoff_{0.0};

    Texture2D emissive_map_;
    Texture2D occlusion_map_;
    // energy conservation
    Texture2D emu_map_;
    Texture2D eavg_map_;
    // clearcoat
    f32 clearcoat_factor_{0.0f};
    f32 clearcoat_roughness_{0.0f};
    Texture2D clearcoat_map_;
    Texture2D clearcoat_normal_map_;
    // transmission
    f32 transmission_factor_{0.0f};
    Texture2D transmission_map_;
};

using MaterialId = size_t;
// copy on write on material (polymorphsim version)
using MaterialCOW = utils::CopyOnWrite<Material>;

class MaterialLibrary {
public:
    MaterialLibrary();
    template <typename T, typename... Args> MaterialCOW registerMaterial(Args &&...args) {
        MaterialCOW cow = utils::makeCopyOnWrite<T>(std::forward<Args>(args)...);
        materials_[cow.read()->name()] = cow;
        return cow;
    }
    MaterialCOW getMaterialByName(const std::string &name);

    void clear();

    ~MaterialLibrary();

private:
    std::unordered_map<std::string, MaterialCOW> materials_;
};

} // namespace vernon::render

#endif
