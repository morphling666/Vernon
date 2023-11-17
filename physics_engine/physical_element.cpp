#include "physical_element.h"
#include "geometry/object.h"
#include "logger/logger.h"

namespace Vernon {
namespace PhysicsEngine {

void PhysicalElement::bindObject(Geometry::Object *o) { obj = o; }

std::unordered_map<std::string, std::shared_ptr<PhysicalElement>> PhysicalElementFactory::physical_element_library;

void PhysicalElementFactory::registerPhysicalElement(const std::string &name,
                                                     const std::shared_ptr<PhysicalElement> &pe) {
    physical_element_library[name] = pe;
}

void PhysicalElementFactory::printPhysicalElements() {
    for (auto it = physical_element_library.begin(); it != physical_element_library.end(); ++it) {
        VernonLogging.getLogger("physicalElementLib")
            .VDebug("physical name: {}, physcial type: ", it->first, it->second->trait);
    }
}

} // namespace PhysicsEngine
} // namespace Vernon
