#ifndef MATERIAL_H
#define MATERIAL_H

#include "physical_engine/physical_element.h"
#include "render/texture.h"
#include "utils/sample_algorithm.h"
#include "reflection/serialization.h"
#include "render/render.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>

namespace Vernon {

struct NormalDistributionFunction {
    virtual double compute(Eigen::Vector3f &n, Eigen::Vector3f &h,
                           double rough) = 0;
};

struct GGX : public NormalDistributionFunction {
    double compute(Eigen::Vector3f &n, Eigen::Vector3f &h, double rough) {
        double alpha_2 = pow(rough, 4);
        double n_dot_h = std::max(n.dot(h), 0.0f);
        return alpha_2 /
               std::max(M_PI * pow(pow(n_dot_h, 2) * (alpha_2 - 1) + 1, 2),
                        0.0001);
    }
};

class MicrofacetBRDF {
public:
    MicrofacetBRDF();
    MicrofacetBRDF(double rough, double metal, NormalDistributionFunction *f);
    Eigen::Vector3f computeBRDF(Eigen::Vector3f &incident,
                                Eigen::Vector3f &outgoing,
                                Eigen::Vector3f &normal);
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
enum IllumModel { CONSTANT_ILLUM, DIFFUSE_ILLUM, DIFFUSE_SPECULAR_ILLUM };

class Material {
public:
    Material();
    Material(const Material &material);
    Material &operator=(const Material &material);

    void setShader(const std::string &mat_shader);
    void loadUniformData();

    virtual ~Material() {}
    int normTextureId = -1;

    int diffuseTextureId = -1;
    Eigen::Vector4f base_color_factor;

    int emissiveTextureId = -1;
    Eigen::Vector3f emissive_factor;

    int occlusionTextureId = -1;
    float strength = 1.0;
    MaterialType type;

    Shader shader;
    std::string material_name;
    std::vector<UniformAttribute> uniform_attrs;
};

class MaterialSerializer: public Serializer {
public:
    MaterialSerializer(const std::string &name, SerializeFormat format_ = SerializeJson): Serializer(name, format_) {
    }
    void serialize(Material *mat) {

    }
};

class MaterialDeserializer: public Deserializer {
public:
    MaterialDeserializer(const std::string &name, SerializeFormat format_ = SerializeJson): Deserializer(name, format_) {
    }
    Material *deserialize() {
        return new Material();
    }
};

class BlinnPhongMaterial: public Material {
public:
    BlinnPhongMaterial();
    BlinnPhongMaterial(const Eigen::Vector3f &ambient, const Eigen::Vector3f &diffuse,
             const Eigen::Vector3f &specular);
    BlinnPhongMaterial(const BlinnPhongMaterial &material);
    BlinnPhongMaterial &operator=(const BlinnPhongMaterial &material);

    void setNs(float ns) { Ns = ns; }
    void setNi(float ni) { Ni = ni; }
    void setAmbientFactor(const Eigen::Vector3f &Ka) { ka = Ka; }
    void setDiffuseFactor(const Eigen::Vector3f &Kd) { kd = Kd; }
    void setSpecularFactor(const Eigen::Vector3f &Ks) { ks = Ks; }
    void setEmissiveFactor(const Eigen::Vector3f &Ke) { ke = Ke; }
    void setTransparency(float alpha) { d = alpha; }
    void setIllumModel(int illumin) { illum = static_cast<IllumModel>(illumin); }
    void setDiffuseMap(const std::string &filename) {
        map_Kd = filename;
        Texture tex;
        diffuseTextureId = tex.loadTexture(map_Kd);
    }

    Eigen::Vector3f &getKa() { return ka; }
    Eigen::Vector3f &getKd() { return kd; }
    Eigen::Vector3f &getKs() { return ks; }
    ~BlinnPhongMaterial() {}

    Eigen::Vector3f ka;
    Eigen::Vector3f kd;
    Eigen::Vector3f ks;
    Eigen::Vector3f ke;
    /* optical density (aka index of refraction) in the current material. The
    values can range
    from 0.001 to 10. A value of 1.0 means that light does not bend as it passes
    through an object.*/
    float Ni;
    /* focus of specular highlights in the material. Ns values normally range
    from 0 to 1000, with a high value resulting in a tight, concentrated
    highlight. */
    float Ns;
    /* factor for dissolve, how much this material dissolves into the
    background. A factor of 1.0 is fully opaque. A factor of 0.0 is completely
    transparent.    */
    float d;
    /* illum model
    illum 0: a constant color illumination model, using the Kd for the material
    illum 1: a diffuse illumination model using Lambertian shading, taking into
    account Ka, Kd, the intensity and position of each light source and the
    angle at which it strikes the surface. illum 2: a diffuse and specular
    illumination model using Lambertian shading and Blinn's interpretation of
    Phong's specular illumination model, taking into account Ka, Kd, Ks, and the
    intensity and position of each light source and the angle at which it
    strikes the surface.   */
    int illum;
    std::string map_Kd; // color texture file to be applied to the diffuse
                        // reflectivity of the material
};

CLASS_REFLECTION(BlinnPhongMaterial)
FIELD_BEGIN(BlinnPhongMaterial, "BlinnPhongMaterial")
    FIELD(ka, BlinnPhongMaterial, PROPERTY("Hint", "ambient factor"))
    FIELD(kd, BlinnPhongMaterial, PROPERTY("Hint", "diffuse factor"))
    FIELD(ks, BlinnPhongMaterial, PROPERTY("Hint", "specular factor"))
    FIELD(ke, BlinnPhongMaterial, PROPERTY("Hint", "emissive factor"))
    FIELD(Ni, BlinnPhongMaterial, PROPERTY("Range Value", Range(0.001, 10.0)), PROPERTY("Hint", "optical density"))
    FIELD(Ns, BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1000.0)), PROPERTY("Hint", "focus of specular"))
    FIELD(d, BlinnPhongMaterial, PROPERTY("Range value", Range(0.0, 1.0)), PROPERTY("Hint", "dissolve factor"))
    FIELD(illum, BlinnPhongMaterial, PROPERTY("List value", Range(0.0, 1.0)), PROPERTY("Hint", "illum model"))
    FIELD(base_color_factor, BlinnPhongMaterial, PROPERTY("Hint", "base color factor"))
    FIELD(emissive_factor, BlinnPhongMaterial, PROPERTY("Hint", "emissive factor"))
    FIELD(strength, BlinnPhongMaterial, PROPERTY("Hint", "strength"))
FIELD_END
    REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

class PBRMaterial: public Material {
public:
    PBRMaterial();
    PBRMaterial(float rough, float metallic);
    PBRMaterial(const PBRMaterial &material);
    PBRMaterial &operator=(const PBRMaterial &material);
    void setNs(float ns) = delete;
    void setNi(float ni) = delete;
    void setAmbientFactor(const Eigen::Vector3f &Ka) = delete;
    void setDiffuseFactor(const Eigen::Vector3f &Kd) = delete;
    void setSpecularFactor(const Eigen::Vector3f &Ks) = delete;
    void setEmissiveFactor(const Eigen::Vector3f &Ke) = delete;
    void setTransparency(float alpha) = delete;
    void setIllumModel(int illumin) = delete;
    void setDiffuseMap(const std::string &filename) = delete;
    // void setDiffuseTexture(const std::string &filename);
    float &getRoughness() { return roughness; }
    float &getMetallic() { return metallic; }
    GLuint &getEmuTextureId() { return EmuTextureId; }
    GLuint &getEavgTextureId() { return EavgTextureId; }
    ~PBRMaterial() {}
    float roughness;
    float metallic;
    GLuint EmuTextureId;
    GLuint EavgTextureId;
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

class MaterialFactory {
public:
    static void initMaterialFactory();
    static void registerMaterial(const std::string &name, const std::shared_ptr<Material> &material);
    static void printMaterials();
    static std::unordered_map<std::string, std::shared_ptr<Material>> material_library;
};

}

#endif
