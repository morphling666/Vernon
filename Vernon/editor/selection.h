#ifndef VERNON_EDITOR_SELECTION_H
#define VERNON_EDITOR_SELECTION_H

#include "scene/render_components.h"
#include "world/access.h"

#include <vector>

namespace vernon {

/// The editor's selection is the entities holding a `Selected`, ordered by it.
using SelectionAccess = world::Access<world::Reads<>, world::Writes<Selected>>;

/// The selected entities, the last selected last.
std::vector<world::Entity> selection(world::Access<world::Reads<const Selected>> world);
/// Selects exactly the living ones of `entities`, in their order.
void select(SelectionAccess world, const std::vector<world::Entity> &entities);
/// Selects `entity` last, also when it is selected already; a dead one is ignored.
void addToSelection(SelectionAccess world, world::Entity entity);

} // namespace vernon

#endif
