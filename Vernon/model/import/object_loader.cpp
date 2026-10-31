#include "object_loader.h"
#include "model/import/imported_mesh.h"
#include "model/mesh_build.h"
#include "utils/log.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>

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

/// Up to `N` numbers of the rest of the line; missing ones stay 0.
template <int N> Eigen::Matrix<f32, N, 1> readFloats(std::stringstream &ss) {
    Eigen::Matrix<f32, N, 1> values = Eigen::Matrix<f32, N, 1>::Zero();
    std::string value;
    for (int i = 0; i < N && ss >> value; ++i) {
        values(i) = std::strtof(value.c_str(), nullptr);
    }
    return values;
}

/// The element an OBJ index names among `count`: 1-based, or counting back from the latest when negative. None when
/// the token is empty, not a number, or out of range.
Option<usize> objIndex(const std::string &token, usize count) {
    i64 value = 0;
    const auto [end, error] = std::from_chars(token.data(), token.data() + token.size(), value);
    if (token.empty() || error != std::errc() || end != token.data() + token.size()) {
        return none;
    }
    const i64 index = value > 0 ? value - 1 : static_cast<i64>(count) + value;
    if (value == 0 || index < 0 || index >= static_cast<i64>(count)) {
        return none;
    }
    return static_cast<usize>(index);
}

/// An `o` block; its points are the OBJ positions its faces use, in first-use order.
struct ObjBlock {
    std::string name;
    ImportedMesh mesh;
    std::map<usize, u32> point_of;
};

} // namespace

std::unordered_map<std::string, ImportedMaterial> loadMtlMaterials(const std::filesystem::path &mtl_path) {
    std::unordered_map<std::string, ImportedMaterial> materials;
    std::ifstream mtl_stream(mtl_path);
    if (!mtl_stream.is_open()) {
        VLogging.getLogger("Render").VWarning("material file {} open failed", mtl_path);
        return materials;
    }
    struct Phong {
        Eigen::Vector4f diffuse{Eigen::Vector4f::Ones()};
        f32 exponent{32.0F};
        Eigen::Vector3f emissive{Eigen::Vector3f::Zero()};
        Option<ImportedTexture> diffuse_map;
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
            current->diffuse_map = ImportedTexture::file(mapPath(mtl_path, value), render::TextureContent::Color);
        } else if (value == "Ka" || value == "Ks" || value == "Ni" || value == "illum" || value == "map_Ks" ||
                   value == "map_Bump") {
            // These Phong terms have no counterpart in the metallic-roughness model.
        } else {
            VLogging.getLogger("Render").VWarning(".mtl keyword {} do not support yet", value);
        }
    }
    for (const auto &[name, phong] : phongs) {
        ImportedMaterial &material = materials[name];
        material.name = name;
        material.desc = render::material::phongLitMaterial(phong.diffuse, phong.exponent);
        material.desc.emissive = phong.emissive;
        material.maps.base_color = phong.diffuse_map;
    }
    return materials;
}

Result<ImportedScene, std::string> importObj(const std::filesystem::path &path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        return Err("cannot open " + path.string());
    }
    std::vector<Eigen::Vector3f> positions;
    std::vector<Option<Eigen::Vector4f>> position_colors;
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector2f> uvs;
    std::unordered_map<std::string, ImportedMaterial> materials;
    std::vector<ObjBlock> blocks;
    std::string object_name;
    std::string material;
    bool block_open = false;
    std::string line;
    for (usize line_number = 1; getline(file, line); ++line_number) {
        std::stringstream ss(line);
        std::string keyword;
        if (!(ss >> keyword)) {
            continue;
        }
        if (keyword == "v") {
            positions.emplace_back(readFloats<3>(ss));
            // The MeshLab, ZBrush and Blender extension appends r g b to a position; a lone fourth number is the
            // rational weight, which meshes ignore.
            std::vector<f32> rest;
            for (std::string value; ss >> value;) {
                rest.push_back(std::strtof(value.c_str(), nullptr));
            }
            Option<Eigen::Vector4f> &color = position_colors.emplace_back();
            if (rest.size() >= 3) {
                color = Eigen::Vector4f(rest[0], rest[1], rest[2], 1.0F);
            }
        } else if (keyword == "vn") {
            normals.emplace_back(readFloats<3>(ss));
        } else if (keyword == "vt") {
            uvs.emplace_back(readFloats<2>(ss));
        } else if (keyword == "f") {
            if (!block_open) {
                blocks.push_back({object_name, {}, {}});
                block_open = true;
            }
            ObjBlock &block = blocks.back();
            std::vector<std::string> &slots = block.mesh.slot_names;
            const usize slot = std::find(slots.begin(), slots.end(), material) - slots.begin();
            if (slot == slots.size()) {
                slots.push_back(material);
            }
            std::vector<ImportedMesh::Corner> face;
            std::string corner;
            while (ss >> corner) {
                std::array<std::string, 3> tokens;
                std::stringstream fields(corner);
                for (std::string &token : tokens) {
                    std::getline(fields, token, '/');
                }
                const Option<usize> position = objIndex(tokens[0], positions.size());
                if (!position) {
                    return Err(path.string() + ":" + std::to_string(line_number) + ": face corner '" + corner +
                               "' names no position");
                }
                const auto [point, added] =
                    block.point_of.emplace(*position, static_cast<u32>(block.mesh.points.size()));
                if (added) {
                    block.mesh.points.push_back(positions[*position]);
                }
                ImportedMesh::Corner imported{point->second, none, none, position_colors[*position]};
                if (const Option<usize> uv = objIndex(tokens[1], uvs.size())) {
                    imported.uv = uvs[*uv];
                }
                if (const Option<usize> normal = objIndex(tokens[2], normals.size())) {
                    imported.normal = normals[*normal];
                }
                face.push_back(imported);
            }
            block.mesh.addFace(std::move(face), static_cast<u32>(slot));
        } else if (keyword == "usemtl") {
            material.clear();
            ss >> material;
        } else if (keyword == "mtllib") {
            std::string value;
            ss >> value;
            materials = loadMtlMaterials(path.has_parent_path() ? path.parent_path().append(value) : value);
        } else if (keyword == "o") {
            object_name.clear();
            ss >> object_name;
            material.clear();
            block_open = false;
        }
    }

    ImportedScene scene;
    ImportedNode &node = scene.nodes.emplace_back();
    node.name = path.stem().string();
    // {mtl material name, imported material}
    std::unordered_map<std::string, usize> imported_materials;
    for (ObjBlock &block : blocks) {
        const std::string source = path.string() + " object '" + block.name + "'";
        auto description = describeImportedMesh(block.mesh, source);
        if (!description) {
            return Err(std::move(description).unwrap_err());
        }
        auto geometry = buildGeometry(std::move(description).unwrap());
        if (!geometry) {
            return Err(source + ": " + std::move(geometry).unwrap_err());
        }
        ImportedRenderer &renderer = node.renderers.emplace_back();
        renderer.name = block.name;
        renderer.mesh = scene.meshes.size();
        scene.meshes.push_back({block.name, std::move(geometry).unwrap()});
        const std::vector<std::string> &slots = block.mesh.slot_names;
        for (usize slot = 0; slot < slots.size(); ++slot) {
            const auto found = materials.find(slots[slot]);
            if (found == materials.end()) {
                continue;
            }
            const auto [index, added] = imported_materials.try_emplace(found->first, scene.materials.size());
            if (added) {
                scene.materials.push_back(found->second);
            }
            renderer.materials[static_cast<u32>(slot)] = index->second;
        }
    }
    return Ok(std::move(scene));
}

} // namespace vernon
