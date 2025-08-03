#ifndef VERNON_GEOMETRY_H
#define VERNON_GEOMETRY_H

#include "curve.h"
#include "surface_mesh/surface_mesh.h"

namespace vernon {
namespace geometry {

/// \brief Mesh component
template <typename... GeoTs> class GeometryGroup {
    using value_iter_t = typename utils::TypeContainer<std::unique_ptr<GeoTs>...>::iterator;
    using const_value_iter_t = typename utils::TypeContainer<std::unique_ptr<GeoTs>...>::const_iterator;

public:
    template <typename GeoTy, typename... Args> GeoTy *addGeometry(Args &&...args) {
        static_assert(is_any_same_v<GeoTy, GeoTs...>, "geometry type should in types");
        auto id =
            container_.template insert<std::unique_ptr<GeoTy>>(std::make_unique<GeoTy>(std::forward<Args>(args)...));
        GeoTy *geo = container_.template get<std::unique_ptr<GeoTy>>(id).get();
        ptr_to_id_[geo] = id;
        return geo;
    }
    template <typename GeoTy> void removeGeometry(GeoTy *geo) {
        static_assert(is_any_same_v<GeoTy, GeoTs...>, "geometry type should in types");
        auto it = ptr_to_id_.find(geo);
        if (it != ptr_to_id_.end()) {
            container_.erase(it->second);
        }
    }
    template <typename Func> void visit(Func &&func) {
        for (auto &comp : container_) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, comp);
        }
    }
    bool empty() const { return !container_.size(); }
    size_t size() const { return container_.size(); }

private:
    std::unordered_map<void *, int> ptr_to_id_;
    utils::TypeContainer<std::unique_ptr<GeoTs>...> container_;
};

using Geometries = GeometryGroup<Curve, NonDeformableMesh, DeformableMesh, EditableMesh>;

class GeometryLibrary {
public:
    template <typename GeoTy, typename... Args> GeoTy *create(Args &&...args) {
        auto geo = geometries_.addGeometry<GeoTy>(std::forward<Args>(args)...);
        return geo;
    }
    template <typename GeoTy> void remove(GeoTy *geometry) { geometries_.removeGeometry(geometry); }

private:
    Geometries geometries_;
};

} // namespace geometry
} // namespace vernon

#endif