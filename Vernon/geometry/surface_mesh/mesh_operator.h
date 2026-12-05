#ifndef VERNON_GEOMETRY_MESH_OPERATOR_H
#define VERNON_GEOMETRY_MESH_OPERATOR_H

#include "geometry/surface_mesh/surface_mesh.h"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief A step of mesh processing that declares the attributes it needs and the attributes it produces, so
/// requirement resolution can order operators without running them.
class MeshOperator {
public:
    virtual ~MeshOperator() = default;

    virtual std::string name() const = 0;
    /// \brief attributes that must exist before `run`
    virtual std::vector<AttributeKey> reads() const = 0;
    /// \brief attributes `run` creates or overwrites
    virtual std::vector<AttributeKey> writes() const = 0;
    /// \brief `run` reads `mesh.radialEdgeAdjacency()`, which resolution builds for it
    virtual bool navigatesAdjacency() const = 0;
    virtual Result<Unit, std::string> run(SurfaceMesh &mesh) const = 0;
};

/// \brief An attribute a consumer (a geometry kind, a material, a collision shape) needs, named in errors.
struct MeshRequirement {
    AttributeKey attribute;
    std::string consumer;
};

class MeshOperatorRegistry {
public:
    /// \brief rejects an operator that writes an attribute another registered operator writes, so every attribute
    /// has at most one producer
    Result<Unit, std::string> add(std::shared_ptr<const MeshOperator> op);

    /// \brief the operators that produce the requirements `mesh` lacks or holds stale (derived from inputs that
    /// changed since), each after the producers of what it reads. Errors name the missing attribute and who needs it.
    Result<std::vector<std::shared_ptr<const MeshOperator>>, std::string>
    plan(const SurfaceMesh &mesh, const std::vector<MeshRequirement> &requirements) const;

    /// \brief runs `plan`, each operator's outputs becoming derived from its reads, and checks that each produced
    /// what it declared. The adjacency is built when a planned operator navigates it and released afterwards unless
    /// it was present before.
    Result<Unit, std::string> resolve(SurfaceMesh &mesh, const std::vector<MeshRequirement> &requirements) const;

private:
    std::vector<std::shared_ptr<const MeshOperator>> operators_;
    std::map<AttributeKey, usize> producers_;
};

} // namespace vernon::geometry

#endif
