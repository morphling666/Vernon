#include "editor/selection.h"

#include <algorithm>
#include <utility>

namespace vernon {
namespace {

std::vector<std::pair<u64, world::Entity>> ordered(world::Access<world::Reads<const Selected>> world) {
    std::vector<std::pair<u64, world::Entity>> found;
    world.each<Selected>(
        [&found](world::Entity entity, const Selected &selected) { found.emplace_back(selected.order, entity); });
    std::sort(found.begin(), found.end(), [](const auto &left, const auto &right) { return left.first < right.first; });
    return found;
}

} // namespace

std::vector<world::Entity> selection(world::Access<world::Reads<const Selected>> world) {
    std::vector<world::Entity> entities;
    for (const auto &[order, entity] : ordered(world)) {
        entities.push_back(entity);
    }
    return entities;
}

void select(SelectionAccess world, const std::vector<world::Entity> &entities) {
    for (const world::Entity entity : selection(world)) {
        world.remove<Selected>(entity).expect("a selected entity is alive");
    }
    for (const world::Entity entity : entities) {
        addToSelection(world, entity);
    }
}

void addToSelection(SelectionAccess world, world::Entity entity) {
    if (!world.alive(entity)) {
        return;
    }
    const auto found = ordered(world);
    const u64 order = found.empty() ? 0 : found.back().first + 1;
    world.set(entity, Selected{order}).expect("a living entity takes a tag");
}

} // namespace vernon
