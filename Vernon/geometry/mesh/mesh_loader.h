#ifndef MESH_LOADER
#define MESH_LOADER

#include <fstream>
#include <string>
#include <unordered_map>

namespace vernon {

namespace render {

class BlinnPhongMaterial;

class MtlLoader {
public:
    MtlLoader(const std::string &dir, const std::string &name);
    void operator>>(std::unordered_map<std::string, std::shared_ptr<BlinnPhongMaterial>> &mtl);
    void operator<<(std::unordered_map<std::string, std::shared_ptr<BlinnPhongMaterial>> &mtl);

private:
    std::string mtl_dir;
    std::string mtl_filename;
};

} // namespace render

namespace geometry {

class PolygonMesh;

class ObjLoader {
public:
    ObjLoader(const std::string &filename_);
    void operator>>(PolygonMesh &obj);
    void operator<<(PolygonMesh &obj);

private:
    std::string filename;
};

} // namespace geometry
} // namespace vernon

#endif
