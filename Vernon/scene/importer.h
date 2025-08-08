#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "utils/result.hpp"
#include <filesystem>

struct aiNode;
struct aiScene;
namespace vernon {

class Object;
class Scene;

enum class MeshFileFormat { AUTO, OBJ, GLTF, STL, DAE, FBX };

class Importer {
public:
    enum MeshKind { NonDeformableKind, DeformableKind, EditableKind };
    enum Flag { Triangulate = 1, FlipUV = 2 };
    Importer(std::filesystem::path path, MeshKind kind = DeformableKind, MeshFileFormat format = MeshFileFormat::AUTO,
             Flag flags = Triangulate);
    /// \brief success when only one object
    Result<bool, std::string> operator>>(std::vector<std::shared_ptr<Object>> &objects);

private:
    void processNode(std::vector<std::shared_ptr<Object>> &objects, const aiNode *node, const aiScene *scene,
                     Object *parent_obj = nullptr);
    int obj_num_{0};
    MeshKind kind_;
    MeshFileFormat format_;
    Flag flags_;
    std::filesystem::path path_;
};

} // namespace vernon

#endif