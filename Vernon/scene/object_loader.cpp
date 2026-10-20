#include "object_loader.h"
#include "logger/logger.h"
#include "scene/material_import.h"

#include <map>

using namespace vernon::geometry;

namespace vernon {

namespace {

Eigen::Vector3f readColor(std::stringstream &ss) {
    Eigen::Vector3f color = Eigen::Vector3f::Zero();
    std::string value;
    for (int i = 0; i < 3 && ss >> value; ++i) {
        color(i) = stof(value);
    }
    return color;
}

std::filesystem::path mapPath(const std::filesystem::path &mtl_path, std::string value) {
    std::replace(value.begin(), value.end(), '\\', '/');
    return mtl_path.parent_path().append(value);
}

} // namespace

std::unordered_map<std::string, MaterialRef> loadMtlMaterials(const std::filesystem::path &mtl_path) {
    std::unordered_map<std::string, MaterialRef> materials;
    std::ifstream mtl_stream(mtl_path);
    if (!mtl_stream.is_open()) {
        VLogging.getLogger("Render").VWarning("material file {} open failed", mtl_path);
        return materials;
    }
    struct Phong {
        Eigen::Vector4f diffuse{Eigen::Vector4f::Ones()};
        f32 exponent{32.0F};
        Eigen::Vector3f emissive{Eigen::Vector3f::Zero()};
        Option<render::material::MaterialTexture> diffuse_map;
    };
    std::map<std::string, Phong> phongs;
    Phong *current = nullptr;
    std::string line;
    while (getline(mtl_stream, line)) {
        std::string value;
        std::stringstream ss(line);
        if (!(ss >> value) || value == "#") {
            continue;
        }
        if (value == "newmtl") {
            ss >> value;
            current = &phongs[value];
        } else if (current == nullptr) {
            VLogging.getLogger("Render").VWarning(".mtl keyword {} precedes newmtl", value);
        } else if (value == "Kd") {
            current->diffuse.head<3>() = readColor(ss);
        } else if (value == "d" && ss >> value) {
            current->diffuse.w() = stof(value);
        } else if (value == "Ns" && ss >> value) {
            current->exponent = stof(value);
        } else if (value == "Ke") {
            current->emissive = readColor(ss);
        } else if (value == "map_Kd" && ss >> value) {
            current->diffuse_map = importTextureFile(mapPath(mtl_path, value), render::TextureContent::Color);
        } else if (value == "Ka" || value == "Ks" || value == "Ni" || value == "illum" || value == "map_Ks" ||
                   value == "map_Bump") {
            // These Phong terms have no counterpart in the metallic-roughness model.
        } else {
            VLogging.getLogger("Render").VWarning(".mtl keyword {} do not support yet", value);
        }
    }
    for (const auto &[name, phong] : phongs) {
        render::material::LitMaterialDesc desc = render::material::phongLitMaterial(phong.diffuse, phong.exponent);
        desc.emissive = phong.emissive;
        desc.base_color_map = phong.diffuse_map;
        materials[name] = importedMaterial(render::material::makeLitMaterial(desc), name);
    }
    return materials;
}

ObjectLoader::ObjectLoader(std::filesystem::path file_path) : path_(std::move(file_path)) {}

} // namespace vernon
