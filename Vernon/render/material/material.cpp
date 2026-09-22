#include "material.h"

#include "backends/OpenGL/opengl_impl.h"

#include "asset/asset_service.h"
#include "env.h"
#include "logger/logger.h"
#include "render/asset/texture/texture_asset_provider.h"

namespace vernon::render {

Material::Material(std::string name, MaterialKind kind) : name_(std::move(name)), kind_(kind) {}

void Material::loadUniformData(Shader &shader) const {
    i32 ds = double_sided_ ? 1 : 0;
    shader.SetUniformLocation(&ds, UniformType::Int, 1, "double_sided");
}

void Material::setName(const std::string &name) { name_ = name; }

const std::string &Material::name() const { return name_; }

MaterialKind Material::kind() const { return kind_; }

Material::~Material() {}

ColorMaterial::ColorMaterial() : Material("Pure Color", MaterialKind::ColorMaterial) {}

void ColorMaterial::setColor(const Eigen::Vector4f &rgba) { color_ = rgba; }

void ColorMaterial::loadUniformData(Shader &shader) const {
    shader.SetUniformLocation(color_.data(), UniformType::Vector3, 1, "color");
}

static void initBlinnPhongFallbackTextures(Texture2D &diffuse, Texture2D &specular, Texture2D &ambient,
                                           Texture2D &emissive, Texture2D &normal, Texture2D &occlusion) {
    diffuse.createTexture(Eigen::Vector3f::Ones());
    specular.createTexture(Eigen::Vector3f::Ones());
    ambient.createTexture(Eigen::Vector3f::Ones());
    emissive.createTexture(Eigen::Vector3f::Ones());
    normal.createTexture(Eigen::Vector3f(0.5f, 0.5f, 1.0f));
    occlusion.createTexture(Eigen::Vector3f::Ones());
}

BlinnPhongMaterial::BlinnPhongMaterial() : Material("BlinnPhong", MaterialKind::BlinnPhongMaterial) {
    initBlinnPhongFallbackTextures(diffuse_map_, specular_map_, ambient_map_, emissive_map_, normal_map_,
                                   occlusion_map_);
}

BlinnPhongMaterial::BlinnPhongMaterial(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse, Eigen::Vector3f &specular)
    : Material("BlinnPhong", MaterialKind::BlinnPhongMaterial), diffuse_color_(std::move(diffuse)),
      specular_color_(std::move(specular)), ambient_color_(std::move(ambient)) {
    initBlinnPhongFallbackTextures(diffuse_map_, specular_map_, ambient_map_, emissive_map_, normal_map_,
                                   occlusion_map_);
}

void BlinnPhongMaterial::setAmbientColor(const Eigen::Vector3f &Ka) { ambient_color_ = Ka; }

void BlinnPhongMaterial::setDiffuseColor(const Eigen::Vector3f &Kd) { diffuse_color_ = Kd; }

void BlinnPhongMaterial::setSpecularColor(const Eigen::Vector3f &Ks) { specular_color_ = Ks; }

void BlinnPhongMaterial::setEmissiveColor(const Eigen::Vector3f &Ke) { emissive_color_ = Ke; }

void BlinnPhongMaterial::loadUniformData(Shader &shader) const {
    Material::loadUniformData(shader);
    i32 diffuse_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&diffuse_sampler, UniformType::Sampler2D, 1, "diffuseMap");

    i32 specular_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&specular_sampler, UniformType::Sampler2D, 1, "specularMap");

    i32 ambient_smapler = shader.allocateSamplerID();
    shader.SetUniformLocation(&ambient_smapler, UniformType::Sampler2D, 1, "ambientMap");

    i32 normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");

    i32 emissive_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&emissive_sampler, UniformType::Sampler2D, 1, "emissiveMap");

    i32 occlusion_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&occlusion_sampler, UniformType::Sampler2D, 1, "occlusionMap");

    shader.SetUniformLocation(&shininess_, UniformType::Float, 1, "shininess");

    shader.SetUniformLocation(&d_, UniformType::Float, 1, "alpha");
    shader.SetUniformLocation(diffuse_color_.data(), UniformType::Vector3, 1, "diffuse_factor");
    shader.SetUniformLocation(specular_color_.data(), UniformType::Vector3, 1, "specular_factor");
    shader.SetUniformLocation(ambient_color_.data(), UniformType::Vector3, 1, "ambient_factor");
    shader.SetUniformLocation(&strength_, UniformType::Float, 1, "strength");
    shader.SetUniformLocation(emissive_color_.data(), UniformType::Vector3, 1, "emissive_factor");

    diffuse_map_.bindTexture(GL_TEXTURE0 + diffuse_sampler);
    specular_map_.bindTexture(GL_TEXTURE0 + specular_sampler);
    ambient_map_.bindTexture(GL_TEXTURE0 + ambient_smapler);
    normal_map_.bindTexture(GL_TEXTURE0 + normal_sampler);
    emissive_map_.bindTexture(GL_TEXTURE0 + emissive_sampler);
    occlusion_map_.bindTexture(GL_TEXTURE0 + occlusion_sampler);
}

static void initPBRFallbackTextures(Texture2D &albedo, Texture2D &normal, Texture2D &emissive, Texture2D &occlusion,
                                    Texture2D &roughness_metallic, Texture2D &emu, Texture2D &eavg) {
    auto texture_provider = asset::AssetService::provider<Texture2DProvider>();
    if (texture_provider) {
        auto &provider = texture_provider.unwrap().get();
        auto loaded_emu = provider.import(vernon_base_dir + "assets/builtin/textures/pbr_lut/Eu.png", {}, true,
                                          TextureColorSpace::Linear);
        auto loaded_eavg = provider.import(vernon_base_dir + "assets/builtin/textures/pbr_lut/Eavg.png", {}, true,
                                           TextureColorSpace::Linear);
        if (!loaded_emu || !loaded_eavg) {
            VERNON_PANIC("Failed to import built-in PBR lookup textures");
        }
        emu = *std::move(loaded_emu).unwrap();
        eavg = *std::move(loaded_eavg).unwrap();
    } else {
        emu.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
        eavg.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
    }
    albedo.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
    normal.createTexture(Eigen::Vector3f(0.5f, 0.5f, 1.0f));
    emissive.createTexture(Eigen::Vector3f(0.0f, 0.0f, 0.0f));
    occlusion.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
    roughness_metallic.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
}

static void initClearcoatFallbackTextures(Texture2D &clearcoat_map, Texture2D &clearcoat_normal) {
    clearcoat_map.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
    clearcoat_normal.createTexture(Eigen::Vector3f(0.5f, 0.5f, 1.0f));
}

static void initTransmissionFallbackTexture(Texture2D &transmission_map) {
    transmission_map.createTexture(Eigen::Vector3f(1.0f, 1.0f, 1.0f));
}

PBRMaterial::PBRMaterial() : Material("PBR", MaterialKind::PBRMaterial) {
    initPBRFallbackTextures(albedo_map_, normal_map_, emissive_map_, occlusion_map_, roughness_metallic_map_, emu_map_,
                            eavg_map_);
    initClearcoatFallbackTextures(clearcoat_map_, clearcoat_normal_map_);
    initTransmissionFallbackTexture(transmission_map_);
}

PBRMaterial::PBRMaterial(f32 roughness, f32 metallic)
    : Material("PBR", MaterialKind::PBRMaterial), roughness_(roughness), metallic_(metallic) {
    initPBRFallbackTextures(albedo_map_, normal_map_, emissive_map_, occlusion_map_, roughness_metallic_map_, emu_map_,
                            eavg_map_);
    initClearcoatFallbackTextures(clearcoat_map_, clearcoat_normal_map_);
    initTransmissionFallbackTexture(transmission_map_);
}

void PBRMaterial::setBaseColorFactor(const Eigen::Vector4f &base_color_factor) {
    base_color_factor_ = base_color_factor;
}

void PBRMaterial::setRoughnessMetallic(f32 roughness, f32 metallic) {
    roughness_ = roughness;
    metallic_ = metallic;
}

void PBRMaterial::setRoughnessMetallic(const Texture2D &roughness_metallic) {
    roughness_metallic_map_ = roughness_metallic;
}

void PBRMaterial::loadUniformData(Shader &shader) const {
    Material::loadUniformData(shader);
    i32 albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, UniformType::Sampler2D, 1, "albedoMap");

    i32 normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");

    i32 mr_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&mr_sampler, UniformType::Sampler2D, 1, "metallicRoughnessMap");

    i32 emissive_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&emissive_sampler, UniformType::Sampler2D, 1, "emissiveMap");

    i32 occlusion_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&occlusion_sampler, UniformType::Sampler2D, 1, "occlusionMap");

    i32 emu_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&emu_sampler, UniformType::Sampler2D, 1, "EmuMap");

    i32 eavg_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&eavg_sampler, UniformType::Sampler2D, 1, "EavgMap");

    shader.SetUniformLocation(&metallic_, UniformType::Float, 1, "metallic");
    shader.SetUniformLocation(&roughness_, UniformType::Float, 1, "roughness");
    shader.SetUniformLocation(base_color_factor_.data(), UniformType::Vector4, 1, "base_color_factor");
    shader.SetUniformLocation(emissive_factor_.data(), UniformType::Vector3, 1, "emissive_factor");
    shader.SetUniformLocation(&strength_, UniformType::Float, 1, "strength");
    shader.SetUniformLocation(&alpha_cutoff_, UniformType::Float, 1, "alpha_cutoff");

    i32 cc_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cc_sampler, UniformType::Sampler2D, 1, "clearcoatMap");
    i32 cc_normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&cc_normal_sampler, UniformType::Sampler2D, 1, "clearcoatNormalMap");
    shader.SetUniformLocation(&clearcoat_factor_, UniformType::Float, 1, "clearcoat_factor");
    shader.SetUniformLocation(&clearcoat_roughness_, UniformType::Float, 1, "clearcoat_roughness");

    i32 tr_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&tr_sampler, UniformType::Sampler2D, 1, "transmissionMap");
    shader.SetUniformLocation(&transmission_factor_, UniformType::Float, 1, "transmission_factor");

    albedo_map_.bindTexture(GL_TEXTURE0 + albedo_sampler);
    normal_map_.bindTexture(GL_TEXTURE0 + normal_sampler);
    roughness_metallic_map_.bindTexture(GL_TEXTURE0 + mr_sampler);
    emissive_map_.bindTexture(GL_TEXTURE0 + emissive_sampler);
    occlusion_map_.bindTexture(GL_TEXTURE0 + occlusion_sampler);
    emu_map_.bindTexture(GL_TEXTURE0 + emu_sampler);
    eavg_map_.bindTexture(GL_TEXTURE0 + eavg_sampler);
    clearcoat_map_.bindTexture(GL_TEXTURE0 + cc_sampler);
    clearcoat_normal_map_.bindTexture(GL_TEXTURE0 + cc_normal_sampler);
    transmission_map_.bindTexture(GL_TEXTURE0 + tr_sampler);
}

MaterialLibrary::MaterialLibrary() {
    registerMaterial<BlinnPhongMaterial>();
    registerMaterial<PBRMaterial>();
}

MaterialCOW MaterialLibrary::getMaterialByName(const std::string &name) {
    auto iter = materials_.find(name);
    if (iter == materials_.end()) {
        return MaterialCOW();
    }
    return materials_[name];
}

MaterialLibrary::~MaterialLibrary() {
    /// TODO: serialize materials in libraries
    VLogging.getLogger("MaterialLib").VDebug("material deconstruct");
}

void MaterialLibrary::clear() { materials_.clear(); }

} // namespace vernon::render
