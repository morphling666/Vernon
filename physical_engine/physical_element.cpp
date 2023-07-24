#include "physical_element.h"
#include "geometry/object.h"
#include <iostream>
using namespace std;

namespace Vernon {

void PhysicalElement::bindObject(Object *o) { obj = o; }

std::unordered_map<std::string, std::shared_ptr<PhysicalElement>> PhysicalElementFactory::physical_element_library;

void PhysicalElementFactory::registerPhysicalElement(const std::string &name,
                                                     const std::shared_ptr<PhysicalElement> &pe) {
    physical_element_library[name] = pe;
}

void PhysicalElementFactory::printPhysicalElements() {
    for (auto it = physical_element_library.begin(); it != physical_element_library.end(); ++it) {
        cout << "physical name: " << it->first << ", physcial type: " << it->second->trait << endl;
    }
}

} // namespace Vernon
