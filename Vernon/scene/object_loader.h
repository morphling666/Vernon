#ifndef VERNON_OBJECT_LOADER_H
#define VERNON_OBJECT_LOADER_H

#include "object.h"
#include "render/material/material.h"

namespace Vernon {

namespace Render {

/// \brief .mtl file loader, include blinnphong and pbr material
class MaterialLoader {
public:
    MaterialLoader(const std::string &dir_name, const std::string &filename);
    std::unordered_map<std::string, MaterialCOW> &materials() { return mtls; }

private:
    void parser(const std::string &dir_name, const std::string &filename);
    std::unordered_map<std::string, MaterialCOW> mtls;
};

} // namespace Render

/// \brief .obj file loader, include point, line, curve, surface and surface mesh
class ObjectLoader {
public:
    ObjectLoader(const std::string &filename);
    std::shared_ptr<Object> &object() { return _object; }

private:
    void parser(const std::string &filename);
    std::shared_ptr<Object> _object;
};

} // namespace Vernon

#endif