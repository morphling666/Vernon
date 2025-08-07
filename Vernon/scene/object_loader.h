#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "object.h"
#include "render/material/material.h"
#include <filesystem>

namespace vernon {

namespace render {

/// \brief .mtl file loader, include blinnphong and pbr material
class MaterialLoader {
public:
    MaterialLoader(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> &materials() { return mtls; }

private:
    void parser(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> mtls;
};

} // namespace render

/// \brief .obj file loader, include point, line, curve, surface and surface mesh
class ObjectLoader {
public:
    ObjectLoader(std::filesystem::path file_path);
    /// \brief load obj file
    std::vector<DeformableMeshComponent *> operator>>(Object &object);
    /// \brief save obj file
    void operator<<(Object &object);

private:
    std::vector<DeformableMeshComponent *> parser(Object &object);
    std::filesystem::path _path;
};

} // namespace vernon

#endif