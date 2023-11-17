#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

#include "utils/boundbox.h"
#include <unordered_map>

namespace Vernon {
namespace Geometry {
class Object;
}
namespace PhysicsEngine {

enum PhysicalTraits { NONE_TRAIT, RIGID_BODY, CLOTH, ELASTIC_BODY, FLUID };

class PhysicalElement {
public:
    PhysicalElement() {}
    void bindObject(Geometry::Object *o);
    virtual void resetStatus() {}
    virtual void preprocessStatus(float delta_t) {}
    virtual void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {}
    virtual void postprocessStatus() {}
    virtual void initStatus() {}
    virtual ~PhysicalElement() {}
    Geometry::Object *obj;
    PhysicalTraits trait;
    Utils::BoundBoxType box_type;
    std::unique_ptr<Utils::BoundBox3f> bound_box;
};

class PhysicalElementFactory {
public:
    void registerPhysicalElement(const std::string &name, const std::shared_ptr<PhysicalElement> &pe);
    static void printPhysicalElements();
    static std::unordered_map<std::string, std::shared_ptr<PhysicalElement>> physical_element_library;
};

} // namespace PhysicsEngine
} // namespace Vernon

#endif
