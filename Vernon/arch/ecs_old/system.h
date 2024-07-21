#pragma once
#include "entity_manager.h"
namespace Vernon {
namespace ECS {

class System {
public:
    System(EntityManager *manager = nullptr) : _manager(manager) {}
    virtual ~System() {}

protected:
    EntityManager *_manager;
};

} // namespace ECS
} // namespace Vernon