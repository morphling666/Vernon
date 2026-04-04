#include "env.h"
#include "logger/logger.h"
#include "scene/assets.h"
#include <fstream>

namespace vernon::render {

Material::Material(std::string name, MaterialKind kind) : name_(std::move(name)), kind_(kind) {}

RenderQueue Material::queue() const { return RenderQueue::Opaque; }

void Material::loadUniformData(Shader &shader) const {}

void Material::setName(const std::string &name) { name_ = name; }

const std::string &Material::name() const { return name_; }

MaterialKind Material::kind() const { return kind_; }

Material::~Material() {}

ColorMaterial::ColorMaterial() : Material("Pure Color", MaterialKind::ColorMaterial) {}

void ColorMaterial::setColor(const Eigen::Vector4f &rgba) { color_ = rgba; }

void ColorMaterial::loadUniformData(Shader &shader) const {
    shader.SetUniformLocation(color_.data(), UniformType::Vector3, 1, "color");
}

BlinnPhongMaterial::BlinnPhongMaterial() : Material("BlinnPhong", MaterialKind::BlinnPhongMaterial) {
    diffuse_map_.createTexture(diffuse_color_);
    specular_map_.createTexture(specular_color_);
    ambient_map_.createTexture(ambient_color_);
    emissive_map_.createTexture(emissive_color_);
    normal_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

BlinnPhongMaterial::BlinnPhongMaterial(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse, Eigen::Vector3f &specular)
    : Material("BlinnPhong", MaterialKind::BlinnPhongMaterial), diffuse_color_(std::move(diffuse)),
      specular_color_(std::move(specular)), ambient_color_(std::move(ambient)) {
    diffuse_map_.createTexture(diffuse_color_);
    specular_map_.createTexture(specular_color_);
    ambient_map_.createTexture(ambient_color_);
    emissive_map_.createTexture(emissive_color_);
    normal_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

void BlinnPhongMaterial::setAmbientColor(const Eigen::Vector3f &Ka) {
    ambient_color_ = Ka;
    ambient_map_.createTexture(Ka);
}

void BlinnPhongMaterial::setDiffuseColor(const Eigen::Vector3f &Kd) {
    diffuse_color_ = Kd;
    diffuse_map_.createTexture(Kd);
}

void BlinnPhongMaterial::setSpecularColor(const Eigen::Vector3f &Ks) {
    specular_color_ = Ks;
    specular_map_.createTexture(Ks);
}

void BlinnPhongMaterial::setEmissiveColor(const Eigen::Vector3f &Ke) {
    emissive_color_ = Ke;
    emissive_map_.createTexture(Ke);
}

RenderQueue BlinnPhongMaterial::queue() const { return d_ < 1.0 ? RenderQueue::Transparent : RenderQueue::Opaque; }

void BlinnPhongMaterial::loadUniformData(Shader &shader) const {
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

    shader.SetUniformLocation(&strength_, UniformType::Float, 1, "strength");
    shader.SetUniformLocation(emissive_factor_.data(), UniformType::Vector3, 1, "emissive_factor");

    diffuse_map_.bindTexture(GL_TEXTURE0 + diffuse_sampler);
    specular_map_.bindTexture(GL_TEXTURE0 + specular_sampler);
    ambient_map_.bindTexture(GL_TEXTURE0 + ambient_smapler);
    normal_map_.bindTexture(GL_TEXTURE0 + normal_sampler);
    emissive_map_.bindTexture(GL_TEXTURE0 + emissive_sampler);
    occlusion_map_.bindTexture(GL_TEXTURE0 + occlusion_sampler);
}

PBRMaterial::PBRMaterial() : Material("PBR", MaterialKind::PBRMaterial) {
    std::string emu_path = vernon_base_dir + "assets/models/pbr/Eu.png";
    emu_map_.createTexture(emu_path, true);
    emu_path = vernon_base_dir + "assets/models/pbr/Eavg.png";
    eavg_map_.createTexture(emu_path, true);
    albedo_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 0.5));
    normal_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
}

PBRMaterial::PBRMaterial(f32 roughness, f32 metallic)
    : Material("PBR", MaterialKind::PBRMaterial), roughness_(roughness), metallic_(metallic) {
    std::string emu_path = vernon_base_dir + "assets/models/pbr/Eu.png";
    emu_map_.createTexture(emu_path, true);
    emu_path = vernon_base_dir + "assets/models/pbr/Eavg.png";
    eavg_map_.createTexture(emu_path, true);
    albedo_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 0.5));
    normal_map_.createTexture(Eigen::Vector3f(0.5, 0.5, 1.0));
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

void PBRMaterial::setAlbedoColor(const Eigen::Vector3f &albedo_color) { albedo_map_.createTexture(albedo_color); }

void PBRMaterial::setAlbedoMap(const std::string &filename) { albedo_map_.createTexture(filename, true); }

void PBRMaterial::setNormalMap(const std::string &filename) { normal_map_.createTexture(filename, true); }

void PBRMaterial::loadUniformData(Shader &shader) const {
    i32 albedo_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&albedo_sampler, UniformType::Sampler2D, 1, "albedoMap");

    i32 normal_sampler = shader.allocateSamplerID();
    shader.SetUniformLocation(&normal_sampler, UniformType::Sampler2D, 1, "normalMap");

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

    albedo_map_.bindTexture(GL_TEXTURE0 + albedo_sampler);
    normal_map_.bindTexture(GL_TEXTURE0 + normal_sampler);
    emissive_map_.bindTexture(GL_TEXTURE0 + emissive_sampler);
    occlusion_map_.bindTexture(GL_TEXTURE0 + occlusion_sampler);

    emu_map_.bindTexture(GL_TEXTURE0 + emu_sampler);
    eavg_map_.bindTexture(GL_TEXTURE0 + eavg_sampler);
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
