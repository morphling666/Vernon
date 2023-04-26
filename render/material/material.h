#ifndef MATERIAL_H
#define MATERIAL_H

// #include "physical_engine/physical_element.h"
#include "reflection/reflection.h"
#include "render/render.h"
#include "render/texture.h"
#include "utils/sample_algorithm.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>

namespace Vernon {

struct NormalDistributionFunction {
    virtual double compute(Eigen::Vector3f &n, Eigen::Vector3f &h, double rough) = 0;
};

struct GGX : public NormalDistributionFunction {
    double compute(Eigen::Vector3f &n, Eigen::Vector3f &h, double rough) {
        double alpha_2 = pow(rough, 4);
        double n_dot_h = std::max(n.dot(h), 0.0f);
        return alpha_2 / std::max(M_PI * pow(pow(n_dot_h, 2) * (alpha_2 - 1) + 1, 2), 0.0001);
    }
};

class MicrofacetBRDF {
public:
    MicrofacetBRDF();
    MicrofacetBRDF(double rough, double metal, NormalDistributionFunction *f);
    Eigen::Vector3f computeBRDF(Eigen::Vector3f &incident, Eigen::Vector3f &outgoing, Eigen::Vector3f &normal);
    Eigen::Vector3f computeFresnelTerm(double h_dot_n);
    double computeShadowMaskingTerm(double l_dot_n, double v_dot_n);
    double computeNormalDistribution(Eigen::Vector3f &n, Eigen::Vector3f &h);

protected:
    double metallic = 0.0;
    double roughness = 1.0;
    Eigen::Vector3f F0;
    NormalDistributionFunction *NDF;
};

class DisneyBRDF {};

enum MaterialType { GENERIC_MATERIAL, BLINPHONG_MATERIAL, PBR_MATERIAL };

class Material {
public:
    Material();
    Material(const Material &material);
    Material &operator=(const Material &material);
    void setName(const std::string &name) { material_name = name; }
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
    std::string material_name;
    std::vector<UniformAttribute> uniform_attrs;

    Texture2D basicEmuTexture;
    Texture2D basicEavgTexture;
};

// see http://devernay.free.fr/cours/opengl/materials.html get information

class BlinnPhongMaterial : public Material {
public:
    BlinnPhongMaterial();
    BlinnPhongMaterial(const Eigen::Vector3f &ambient, const Eigen::Vector3f &diffuse, const Eigen::Vector3f &specular);
    BlinnPhongMaterial(const BlinnPhongMaterial &material);
    BlinnPhongMaterial &operator=(const BlinnPhongMaterial &material);
    void loadUniformData() override;
    void setShininess(float ns) { shininess = ns; }
    void setNi(float ni) { Ni = ni; }
    void setAmbientColor(const Eigen::Vector3f &Ka) { ambient_color = Ka; }
    void setDiffuseColor(const Eigen::Vector3f &Kd) { diffuse_color = Kd; }
    void setSpecularColor(const Eigen::Vector3f &Ks) { specular_color = Ks; }
    void setEmissiveColor(const Eigen::Vector3f &Ke) { emissive_color = Ke; }
    void setTransparency(float alpha) { d = alpha; }
    void setIllumModel(int illumin) { illum = illumin; }
    void setDiffuseMap(const std::string &filename) {
        map_Kd = filename;
        diffuseTexture.createTexture(map_Kd, GL_RGB, GL_UNSIGNED_BYTE);
    }
    void setSpecularMap(const std::string &filename) {
        map_Ks = filename;
        specularTexture.createTexture(map_Ks, GL_RGB, GL_UNSIGNED_BYTE);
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
};

CLASS_REFLECTION(BlinnPhongMaterial)
FIELD_BEGIN(BlinnPhongMaterial, "BlinnPhongMaterial")
FIELD(diffuse_color, BlinnPhongMaterial, PROPERTY("Hint", "diffuse color"))
FIELD(specular_color, BlinnPhongMaterial, PROPERTY("Hint", "specular color"))
FIELD(ambient_color, BlinnPhongMaterial, PROPERTY("Hint", "ambient color"))
FIELD(emissive_color, BlinnPhongMaterial, PROPERTY("Hint", "emissive color"))
FIELD(Ni, BlinnPhongMaterial, PROPERTY("Range Value", Range(0.001, 10.0)), PROPERTY("Hint", "optical density"))
FIELD(shininess, BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1000.0)), PROPERTY("Hint", "focus of specular"))
FIELD(d, BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1.0)), PROPERTY("Hint", "dissolve factor"))
FIELD(illum, BlinnPhongMaterial, PROPERTY("List value", Range(0.0, 1.0)), PROPERTY("Hint", "illum model"))
FIELD(base_color_factor, BlinnPhongMaterial, PROPERTY("Hint", "base color factor"))
FIELD(emissive_factor, BlinnPhongMaterial, PROPERTY("Hint", "emissive factor"))
FIELD(strength, BlinnPhongMaterial, PROPERTY("Hint", "strength"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

class PBRMaterial : public Material {
public:
    PBRMaterial();
    PBRMaterial(float rough, float metallic);
    PBRMaterial(const PBRMaterial &material);
    PBRMaterial &operator=(const PBRMaterial &material);
    void loadUniformData() override;
    void setAlbedoMap(const std::string &filename) { diffuseTexture.createTexture(filename, GL_RGB, GL_UNSIGNED_BYTE); }
    void setNormalMap(const std::string &filename) { normalTexture.createTexture(filename, GL_RGB, GL_UNSIGNED_BYTE); }
    float &getRoughness() { return roughness; }
    float &getMetallic() { return metallic; }

    ~PBRMaterial() {}
    float roughness;
    float metallic;

    Texture2D EmuTexture;
    Texture2D EavgTexture;
};

CLASS_REFLECTION(PBRMaterial)
FIELD_BEGIN(PBRMaterial, "PBRMaterial")
FIELD(roughness, PBRMaterial, PROPERTY("Hint", "rouphness"))
FIELD(metallic, PBRMaterial, PROPERTY("Hint", "metallic"))
FIELD(base_color_factor, PBRMaterial, PROPERTY("Hint", "base color factor"))
FIELD(emissive_factor, PBRMaterial, PROPERTY("Hint", "emissive factor"))
FIELD(strength, PBRMaterial, PROPERTY("Hint", "strength"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

/*class MaterialFactory {
public:
    static void initMaterialFactory();
    static void registerMaterial(const std::string &name, const std::shared_ptr<Material> &material);
    static void printMaterials();
    static Material *makeInstance(const std::string &name);
    static Material *makeInstance(Material *material);
    static std::unordered_map<std::string, std::shared_ptr<Material>> material_library;
};*/

class MaterialLibrary {
public:
    static MaterialLibrary &instance() {
        static MaterialLibrary ml;
        return ml;
    }
    void initMaterialLibrary();
    void registerMaterial(const std::string &name, const std::shared_ptr<Material> &material);
    void printMaterials();
    std::shared_ptr<Material> getMaterial(const std::string &name);
    void clearMaterialLibrary();
    ~MaterialLibrary();

private:
    MaterialLibrary();
    std::unordered_map<std::string, std::shared_ptr<Material>> material_library;
};

} // namespace Vernon

#endif
