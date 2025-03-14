#pragma once
#include "entity_manager.h"
namespace vernon {
namespace ecs {

class System {
public:
    System(EntityManager *manager = nullptr) : _manager(manager) {}
    virtual ~System() {}

protected:
    EntityManager *_manager;
};

} // namespace ecs
} // namespace vernon