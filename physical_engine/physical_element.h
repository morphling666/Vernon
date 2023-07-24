#ifndef PHYSICAL_ELEMENT_H
#define PHYSICAL_ELEMENT_H

//#include "utils/sphere_boundbox.h"
#include "utils/boundbox_new.h"
#include <unordered_map>

namespace Vernon {

enum PhysicalTraits { NONE_TRAIT, RIGID_BODY, CLOTH, ELASTIC_BODY, FLUID };

class Object;

class PhysicalElement {
public:
    PhysicalElement() {}
    void bindObject(Object *o);
    virtual void resetStatus() {}
    virtual void preprocessStatus(float delta_t) {}
    virtual void collisionHandle(std::shared_ptr<PhysicalElement> &pe, float delta_t) {}
    virtual void postprocessStatus() {}
    virtual void initStatus() {}
    virtual ~PhysicalElement() {}
    Object *obj;
    PhysicalTraits trait;
    BoundBoxType box_type;
    std::unique_ptr<BoundBox3f> bound_box;
};

class PhysicalElementFactory {
public:
    void registerPhysicalElement(const std::string &name, const std::shared_ptr<PhysicalElement> &pe);
    static void printPhysicalElements();
    static std::unordered_map<std::string, std::shared_ptr<PhysicalElement>> physical_element_library;
};

} // namespace Vernon

#endif
