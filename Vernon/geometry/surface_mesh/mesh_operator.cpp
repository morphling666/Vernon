#include "mesh_operator.h"

#include <algorithm>
#include <functional>
#include <set>

namespace vernon::geometry {

Result<Unit, std::string> MeshOperatorRegistry::add(std::shared_ptr<const MeshOperator> op) {
    for (const AttributeKey &key : op->writes()) {
        auto producer = producers_.find(key);
        if (producer != producers_.end()) {
            return Err(op->name() + " and " + operators_[producer->second]->name() + " both produce " + describe(key));
        }
    }
    for (const AttributeKey &key : op->writes()) {
        producers_.emplace(key, operators_.size());
    }
    operators_.push_back(std::move(op));
    return Ok(unit);
}

Result<std::vector<std::shared_ptr<const MeshOperator>>, std::string>
MeshOperatorRegistry::plan(const SurfaceMesh &mesh, const std::vector<MeshRequirement> &requirements) const {
    enum class State : u8 { Unvisited, Visiting, Planned };
    std::vector<State> states(operators_.size(), State::Unvisited);
    std::vector<std::shared_ptr<const MeshOperator>> order;
    std::set<AttributeKey> planned_writes;

    // Depth-first: an operator is appended only after every producer of what it reads, so `order` is topological;
    // reaching an operator that is still Visiting means two operators need each other's output.
    std::function<Result<Unit, std::string>(const AttributeKey &, const std::string &)> need =
        [&](const AttributeKey &key, const std::string &consumer) -> Result<Unit, std::string> {
        if (planned_writes.count(key)) {
            return Ok(unit);
        }
        if (auto domain = mesh.attributes().domain(key.name)) {
            if (domain.unwrap() != key.domain) {
                return Err(consumer + " needs the " + describe(key) + ", but the mesh holds '" + key.name +
                           "' on another domain");
            }
            if (mesh.attributes().isFresh(key.name)) {
                return Ok(unit);
            }
        }
        auto producer = producers_.find(key);
        if (producer == producers_.end()) {
            return Err("no operator produces the " + describe(key) + " that " + consumer + " needs");
        }
        const usize index = producer->second;
        if (states[index] == State::Visiting) {
            return Err(operators_[index]->name() + " depends on its own output through the " + describe(key));
        }
        states[index] = State::Visiting;
        for (const AttributeKey &read : operators_[index]->reads()) {
            auto needed = need(read, operators_[index]->name());
            if (!needed) {
                return needed;
            }
        }
        states[index] = State::Planned;
        order.push_back(operators_[index]);
        for (const AttributeKey &write : operators_[index]->writes()) {
            planned_writes.insert(write);
        }
        return Ok(unit);
    };

    for (const MeshRequirement &requirement : requirements) {
        auto needed = need(requirement.attribute, requirement.consumer);
        if (!needed) {
            return Err(std::move(needed).unwrap_err());
        }
    }
    return Ok(std::move(order));
}

Result<Unit, std::string> MeshOperatorRegistry::resolve(SurfaceMesh &mesh,
                                                        const std::vector<MeshRequirement> &requirements) const {
    auto planned = plan(mesh, requirements);
    if (!planned) {
        return Err(std::move(planned).unwrap_err());
    }
    const std::vector<std::shared_ptr<const MeshOperator>> &order = planned.unwrap();
    const bool had_adjacency = mesh.hasRadialEdgeAdjacency();
    if (std::any_of(order.begin(), order.end(), [](const auto &op) { return op->navigatesAdjacency(); })) {
        mesh.buildRadialEdgeAdjacency();
    }
    auto run = [&]() -> Result<Unit, std::string> {
        for (const auto &op : order) {
            MeshAttributes::Production production = mesh.attributes().produce(op->writes(), op->reads());
            auto ran = op->run(mesh);
            if (!ran) {
                return Err(op->name() + ": " + ran.unwrap_err());
            }
            for (const AttributeKey &key : op->writes()) {
                auto domain = mesh.attributes().domain(key.name);
                if (!domain || domain.unwrap() != key.domain) {
                    return Err(op->name() + " did not produce the " + describe(key) + " it declares");
                }
            }
            production.commit();
        }
        return Ok(unit);
    };
    auto result = run();
    if (!had_adjacency) {
        mesh.releaseRadialEdgeAdjacency();
    }
    return result;
}

} // namespace vernon::geometry
