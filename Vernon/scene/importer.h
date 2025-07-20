#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "utils/result.hpp"
#include <filesystem>

class aiNode;
class aiScene;
namespace vernon {

class Object;

class Importer {
public:
    enum Flag { Triangulate = 1, FlipUV = 2 };
    Importer() = default;
    Result<bool, std::string> load(std::filesystem::path path, Flag flags = Triangulate);
    [[nodiscard]] const std::vector<std::shared_ptr<Object>> &objects() const;

private:
    void processNode(const aiNode *node, const aiScene *scene, Object *parent_obj = nullptr);
    std::vector<std::shared_ptr<Object>> objects_;
    std::filesystem::path path_;
};

} // namespace vernon

#endif