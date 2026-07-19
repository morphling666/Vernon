#include "object_loader.h"
#include "asset/asset_service.h"
#include "logger/logger.h"
#include "render/asset/texture/texture_asset_provider.h"

using namespace vernon::geometry;

namespace vernon {
namespace render {

namespace {
Texture2D importTexture(const std::filesystem::path &path, TextureColorSpace color_space) {
    auto provider = asset::AssetService::provider<Texture2DProvider>();
    if (!provider) {
        VERNON_PANIC("Failed to query Texture2DProvider: {}", provider.unwrap_err());
    }
    auto imported = provider.unwrap().get().import(path, {}, true, color_space);
    if (!imported) {
        VERNON_PANIC("Failed to import MTL Texture2D '{}': {}", path.string(), imported.unwrap_err());
    }
    return *std::move(imported).unwrap();
}
} // namespace

MaterialLoader::MaterialLoader(const std::filesystem::path &mtl_path) { parser(mtl_path); }

void MaterialLoader::parser(const std::filesystem::path &mtl_path) {
    std::fstream mtl_stream(mtl_path);
    if (!mtl_stream.is_open()) {
        VLogging.getLogger("Render").VWarning("material file {} open failed", mtl_path);
        return;
    }
    std::string line;
    std::string cur_mtl_name;
    /// TODO: handle PBR extension
    while (getline(mtl_stream, line)) {
        std::string value;
        std::stringstream ss(line);
        if (ss >> value) {
            if (value == "newmtl") {
                ss >> value;
                std::cout << "newmtl:" << value << std::endl;
                mtls_[value] = utils::makeCopyOnWrite<BlinnPhongMaterial>();
                mtls_[value].sharedWrite()->setName(value);
                cur_mtl_name = value;
            } else if (value == "Ns") {
                ss >> value;
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setShininess(stof(value));
                }
            } else if (value == "Ni") {
                ss >> value;
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setNi(stof(value));
                }
            } else if (value == "Ka") {
                int i = 0;
                Eigen::Vector3f ka;
                while (ss >> value) {
                    ka(i++) = stof(value);
                }
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setAmbientColor(ka);
                }
            } else if (value == "Kd") {
                int i = 0;
                Eigen::Vector3f kd;
                while (ss >> value) {
                    kd(i++) = stof(value);
                }
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setDiffuseColor(kd);
                }
            } else if (value == "Ks") {
                int i = 0;
                Eigen::Vector3f ks;
                while (ss >> value) {
                    ks(i++) = stof(value);
                }
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setSpecularColor(ks);
                }
            } else if (value == "Ke") {
                int i = 0;
                Eigen::Vector3f ke;
                while (ss >> value) {
                    ke(i++) = stof(value);
                }
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setSpecularColor(ke);
                }
            } else if (value == "d") {
                ss >> value;
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setTransparency(stof(value));
                }
            } else if (value == "illum") {
                ss >> value;
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setIllumModel(stoi(value));
                }
            } else if (value == "map_Kd") {
                ss >> value;
                // normalize path
                std::replace(value.begin(), value.end(), '\\', '/');
                std::filesystem::path diffuse_texture = mtl_path.parent_path().append(value);
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setDiffuseMap(importTexture(diffuse_texture, TextureColorSpace::SRGB));
                }
            } else if (value == "map_Ks") {
                ss >> value;
                // normalize path
                std::replace(value.begin(), value.end(), '\\', '/');
                std::filesystem::path specular_texture = mtl_path.parent_path().append(value);
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    mtl.sharedWrite()->setSpecularMap(importTexture(specular_texture, TextureColorSpace::Linear));
                }
            } else if (value == "map_Bump") {
                ss >> value;
                // normalize path
                std::replace(value.begin(), value.end(), '\\', '/');
                std::filesystem::path bump_texture = mtl_path.parent_path().append(value);
                if (auto mtl = mtls_[cur_mtl_name].dynamicCast<BlinnPhongMaterial>()) {
                    /// TODO: add bump texture support
                }
            } else if (value == "#") {
                // comment in mtl file, skip it
            } else {
                VLogging.getLogger("Render").VWarning(".mtl keyword {} do not support yet", value);
            }
        }
    }
    mtl_stream.close();
}

} // namespace render

ObjectLoader::ObjectLoader(std::filesystem::path file_path) : path_(std::move(file_path)) {}

} // namespace vernon