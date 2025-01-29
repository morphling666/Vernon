#ifndef MATERIAL_H
#define MATERIAL_H

#include "macro.h"
#include "reflection/reflection.h"
#include "render/render_pass.h"
#include "render/texture.h"
#include "utils/container.h"
#include "utils/copy_on_write.hpp"

#include <optional>

namespace Vernon {
namespace Render {

enum MaterialType { GENERIC_MATERIAL, BLINPHONG_MATERIAL, PBR_MATERIAL };

class MaterialTrait {
public:
    /// \brief render group need to classify transparent and opaque
    virtual bool isTransparent() const { return false; }
    std::string &name() { return _name; }
    const std::string &name() const { return _name; }

private:
    std::string _name;
};

class Material : public MaterialTrait {
public:
    Material();
    void setShader(const std::string &mat_shader);
    void releaseShader() { shader.shaderDelete(); }
    virtual void loadUniformData();
    virtual ~Material();

    Eigen::Vector4f base_color_factor;
    Eigen::Vector3f emissive_factor;
    float strength = 1.0;

    Texture2D diffuseTexture;
    Texture2D normalTexture;
    Texture2D emissiveTexture;
    Texture2D occlusionTexture;

    MaterialType type;

    Shader shader;
    std::vector<UniformAttribute> uniform_attrs;

    Texture2D basicEmuTexture;
    Texture2D basicEavgTexture;
};

class ColorMaterial : public Material {
public:
    ColorMaterial();
    void setColor(const Eigen::Vector4f &rgba);
    void loadUniformData() override;

private:
    // default use red color
    Eigen::Vector4f _color{1, 0, 0, 1};
};

// see http://devernay.free.fr/cours/opengl/materials.html get information

class BlinnPhongMaterial : public Material {
public:
    BlinnPhongMaterial();
    BlinnPhongMaterial(const Eigen::Vector3f &ambient, const Eigen::Vector3f &diffuse, const Eigen::Vector3f &specular);
    void loadUniformData() override;
    void setShininess(float ns) { shininess = ns; }
    void setNi(float ni) { Ni = ni; }
    void setAmbientColor(const Eigen::Vector3f &Ka);
    void setDiffuseColor(const Eigen::Vector3f &Kd);
    void setSpecularColor(const Eigen::Vector3f &Ks);
    void setEmissiveColor(const Eigen::Vector3f &Ke);
    void setTransparency(float alpha) { d = alpha; }
    void setIllumModel(int illumin) { illum = illumin; }
    void setDiffuseMap(const std::string &filename) {
        map_Kd = filename;
        diffuseTexture.createTexture(map_Kd, true);
    }
    void setSpecularMap(const std::string &filename) {
        map_Ks = filename;
        specularTexture.createTexture(map_Ks, true);
    }
    ~BlinnPhongMaterial() {}
    // color of the surface under diffuse lighting.
    Eigen::Vector3f diffuse_color;
    // color of the specular highlight on the surface
    Eigen::Vector3f specular_color;
    // color of the surface reflects under ambient lighting
    Eigen::Vector3f ambient_color;
    // color of the emissive around the surface
    Eigen::Vector3f emissive_color;
    /* optical density (aka index of refraction) in the current material. The
    values can range
    from 0.001 to 10. A value of 1.0 means that light does not bend as it passes
    through an object.*/
    float Ni;
    /* focus of specular highlights in the material. Ns values normally range
    from 0 to 1000, with a high value resulting in a tight, concentrated
    highlight. */
    float shininess;
    /* factor for dissolve, how much this material dissolves into the
    background. A factor of 1.0 is fully opaque. A factor of 0.0 is completely
    transparent.    */
    float d;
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
    int illum;
    std::string map_Kd; // color texture file to be applied to the diffuse
                        // reflectivity of the material
    std::string map_Ks; // color texture file to be applied to the specular
                        // reflectivity of the material
    Texture2D specularTexture;
    Texture2D ambientTexture;
};

class PBRMaterial : public Material {
public:
    PBRMaterial();
    PBRMaterial(float rough, float metallic);
    void loadUniformData() override;
    void setAlbedoMap(const std::string &filename) { diffuseTexture.createTexture(filename, true); }
    void setNormalMap(const std::string &filename) { normalTexture.createTexture(filename, true); }
    float &getRoughness() { return roughness; }
    float &getMetallic() { return metallic; }

    ~PBRMaterial() {}
    float roughness;
    float metallic;

    Texture2D EmuTexture;
    Texture2D EavgTexture;
};

using MaterialId = size_t;
// copy on write on material (polymorphsim version)
using MaterialCOW = Utils::CopyOnWrite<Material>;

class MaterialLibrary {
public:
    MaterialLibrary();
    // template<typename T, typename...Args>
    // MaterialCOW registerMaterial(Args&&... args) {
    //     MaterialCOW cow;
    //     cow.create<T>(std::forward<Args>(args)...);
    //     materials[cow.identifier().value()] = cow;
    //     return cow;
    // }
    // void registerMaterial(const MaterialCOW &material);
    // MaterialCOW getMaterialById(MaterialId id) const;
    MaterialId registerMaterial(const std::shared_ptr<Material> &material);
    std::optional<MaterialId> getMaterialId(const std::shared_ptr<Material> &material) const {
        if (name_to_id.count(material->name())) {
            return name_to_id.at(material->name());
        }
        return std::nullopt;
    }
    std::shared_ptr<Material> getMaterialById(MaterialId id) const;
    std::shared_ptr<Material> getMaterialByName(const std::string &name) const {
        if (name_to_id.count(name)) {
            return getMaterialById(name_to_id.at(name));
        }
        return nullptr;
    }
    void clear();
    friend std::ostream &operator<<(std::ostream &o, const MaterialLibrary &lib) {
        // for (auto &material : lib.materials) {
        //     o << "material id: " << material.first;
        //     o << ", name: " << material.second.read<Material>()->name() << std::endl;
        // }
        for (auto &material : lib.materials) {
            o << "material id: " << lib.name_to_id.at(material->name());
            o << ", name: " << material->name() << std::endl;
        }
        return o;
    }
    ~MaterialLibrary();

private:
    Utils::Container<std::shared_ptr<Material>> materials;
    std::unordered_map<std::string, MaterialId> name_to_id;
    // std::unordered_map<MaterialId, MaterialCOW> materials;
};

} // namespace Render
CLASS_REFLECTION(Render::BlinnPhongMaterial)
FIELD_BEGIN(Render::BlinnPhongMaterial)
FIELD(diffuse_color, Render::BlinnPhongMaterial, PROPERTY("Hint", "diffuse color"))
FIELD(specular_color, Render::BlinnPhongMaterial, PROPERTY("Hint", "specular color"))
FIELD(ambient_color, Render::BlinnPhongMaterial, PROPERTY("Hint", "ambient color"))
FIELD(emissive_color, Render::BlinnPhongMaterial, PROPERTY("Hint", "emissive color"))
FIELD(Ni, Render::BlinnPhongMaterial, PROPERTY("Range Value", Range(0.001, 10.0)), PROPERTY("Hint", "optical density"))
FIELD(shininess, Render::BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1000.0)),
      PROPERTY("Hint", "focus of specular"))
FIELD(d, Render::BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1.0)), PROPERTY("Hint", "dissolve factor"))
FIELD(illum, Render::BlinnPhongMaterial, PROPERTY("List value", Range(0.0, 1.0)), PROPERTY("Hint", "illum model"))
FIELD(base_color_factor, Render::BlinnPhongMaterial, PROPERTY("Hint", "base color factor"))
FIELD(emissive_factor, Render::BlinnPhongMaterial, PROPERTY("Hint", "emissive factor"))
FIELD(strength, Render::BlinnPhongMaterial, PROPERTY("Hint", "strength"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

CLASS_REFLECTION(Render::PBRMaterial)
FIELD_BEGIN(Render::PBRMaterial)
FIELD(roughness, Render::PBRMaterial, PROPERTY("Hint", "rouphness"))
FIELD(metallic, Render::PBRMaterial, PROPERTY("Hint", "metallic"))
FIELD(base_color_factor, Render::PBRMaterial, PROPERTY("Hint", "base color factor"))
FIELD(emissive_factor, Render::PBRMaterial, PROPERTY("Hint", "emissive factor"))
FIELD(strength, Render::PBRMaterial, PROPERTY("Hint", "strength"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

} // namespace Vernon

#endif
