#ifndef VERNON_SCENE_PRIMITIVE_H
#define VERNON_SCENE_PRIMITIVE_H

#include "geometry/common/bound.hpp"
#include "geometry/common/common.hpp"
#include "utils/event.h"
#include "utils/rec_base.hpp"
#include "utils/transform.hpp"
#include "utils/type_trait.hpp"

#include <memory>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <variant>

namespace vernon {

template <typename T, int DIM> class Primitive : public utils::Transform<T, DIM>, public utils::EventBundle {
    using TransformBase = utils::Transform<T, DIM>;

public:
    class TransformUpdate {};
    Primitive(const std::string name = "") : name_(std::move(name)) {}
    // define copy and move because evenbundle delete all
    Primitive(const Primitive &primitive) noexcept { *this = primitive; }
    Primitive(Primitive &&primitive) noexcept { *this = std::move(primitive); }
    Primitive &operator=(const Primitive &primitive) noexcept {
        TransformBase::operator=(primitive);
        name_ = primitive.name_;
        coord_mode_ = primitive.coord_mode_;
        return *this;
    }
    Primitive &operator=(Primitive &&primitive) noexcept {
        TransformBase::operator=(std::move(primitive));
        name_ = std::move(primitive.name_);
        coord_mode_ = primitive.coord_mode_;
        return *this;
    }
    std::string &name() { return name_; }
    [[nodiscard]] const std::string &name() const { return name_; }
    utils::TransformCoordinate &coordMode() { return coord_mode_; }
    [[nodiscard]] utils::TransformCoordinate coordMode() const { return coord_mode_; }

    utils::Frame<T, DIM> worldFrame() const {
        return utils::Frame<T, DIM>(TransformBase::worldOrigin(), Eigen::Matrix<T, DIM, DIM>::Identity());
    }
    utils::Frame<T, DIM> parentFrame() const {
        if (TransformBase::_parent) {
            return TransformBase::_parent->frame();
        }
        return worldFrame();
    }
    const utils::Frame<T, DIM> &localFrame() const { return TransformBase::frame(); }

    void frameUpdate() override {
        // emit transform update
        publish(TransformUpdate{});
    }

    virtual Eigen::Vector<T, DIM> center() const { return Eigen::Vector<T, DIM>::Zero(); }
    virtual geometry::SphereBound<T, DIM> getSphereBound() const { return geometry::SphereBound<T, DIM>(); }
    virtual geometry::AxisAlignedBound<T, DIM> getAxisAlignedBound() const {
        return geometry::AxisAlignedBound<T, DIM>();
    }

    virtual ~Primitive() = default;

private:
    std::string name_;
    utils::TransformCoordinate coord_mode_{utils::WorldCoordinate};
};

template <typename T> using Primitive2 = Primitive<T, 2>;
template <typename T> using Primitive3 = Primitive<T, 3>;

using Primitive2f = Primitive2<float>;
using Primitive3f = Primitive3<float>;

/// \brief Mesh component
template <typename... CompTs> class ComponentGroup {
    using value_iter_t = typename utils::TypeContainer<std::unique_ptr<CompTs>...>::iterator;
    using const_value_iter_t = typename utils::TypeContainer<std::unique_ptr<CompTs>...>::const_iterator;

public:
    template <typename CompTy, typename... Args> CompTy *addComponent(Args &&...args) {
        static_assert(is_any_same_v<CompTy, CompTs...>, "geometry type should in types");
        auto id =
            container_.template insert<std::unique_ptr<CompTy>>(std::make_unique<CompTy>(std::forward<Args>(args)...));
        CompTy *comp = container_.template get<std::unique_ptr<CompTy>>(id).get();
        ptr_to_id_[comp] = id;
        return comp;
    }
    template <typename CompTy> void removeComponent(CompTy *component) {
        static_assert(is_any_same_v<CompTy, CompTs...>, "geometry type should in types");
        auto it = ptr_to_id_.find(component);
        if (it != ptr_to_id_.end()) {
            container_.erase(it->second);
            /// TODO: update bounds here
        }
    }

    template <typename Func> void visit(Func &&func) {
        for (auto &comp : container_) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, comp);
        }
    }
    bool empty() const { return !container_.size(); }
    size_t size() const { return container_.size(); }
    template <typename Func> void visit(Func &&func) const {
        for (auto &comp : container_) {
            std::visit([&](auto &&arg) { std::forward<Func>(func)(arg.get()); }, comp);
        }
    }
    /// Visits only the components of type `CompTy`.
    template <typename CompTy, typename Func> void visitOf(Func &&func) {
        visit([&](auto *comp) {
            if constexpr (std::is_same_v<std::remove_pointer_t<decltype(comp)>, CompTy>) {
                func(comp);
            }
        });
    }
    template <typename CompTy, typename Func> void visitOf(Func &&func) const {
        visit([&](const auto *comp) {
            if constexpr (std::is_same_v<std::remove_cv_t<std::remove_pointer_t<decltype(comp)>>, CompTy>) {
                func(comp);
            }
        });
    }

private:
    std::unordered_map<void *, int> ptr_to_id_;
    utils::TypeContainer<std::unique_ptr<CompTs>...> container_;
};

} // namespace vernon

#endif