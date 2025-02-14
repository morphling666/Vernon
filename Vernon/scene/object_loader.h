#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "object.h"
#include "render/material/material.h"
#include <filesystem>

namespace Vernon {

namespace Render {

/// \brief .mtl file loader, include blinnphong and pbr material
class MaterialLoader {
public:
    MaterialLoader(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> &materials() { return mtls; }

private:
    void parser(const std::filesystem::path &mtl_path);
    std::unordered_map<std::string, MaterialCOW> mtls;
};

} // namespace Render

/// \brief .obj file loader, include point, line, curve, surface and surface mesh
class ObjectLoader {
public:
    ObjectLoader(std::filesystem::path file_path);
    /// \brief load obj file
    std::vector<Geometry::SurfaceMesh *> operator>>(Object &object);
    /// \brief save obj file
    void operator<<(Object &object);

private:
    std::vector<Geometry::SurfaceMesh *> parser(Object &object);
    std::filesystem::path _path;
};

} // namespace Vernon

#endif