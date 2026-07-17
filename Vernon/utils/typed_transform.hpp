#ifndef VERNON_UTILS_TYPED_TRANSFORM_HPP
#define VERNON_UTILS_TYPED_TRANSFORM_HPP

#include "option.hpp"
#include "result.hpp"
#include "types.h"

#include <Eigen/Core>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace vernon {
namespace utils {

enum class TransformError : u8 {
    InvalidRotation,
    NonFiniteTranslation,
    NonFiniteScale,
    NonPositiveScale,
    NonFiniteLinear,
    NonFiniteDeterminant,
    NonPositiveDeterminant,
};

enum class FrameGraphError : u8 {
    SelfParent,
    CycleDetected,
};

template <typename T, int N> class AffineTransform;

namespace detail {

template <typename Transform, typename... Args> Transform makeUnchecked(Args &&...args) {
    return Transform(std::forward<Args>(args)...);
}

template <typename T, int N>
Eigen::Vector<T, N> mapPoint(const Eigen::Matrix<T, N, N> &linear, const Eigen::Vector<T, N> &translation,
                             const Eigen::Vector<T, N> &point) {
    return (linear * point) + translation;
}

template <typename T, int N>
Eigen::Vector<T, N> mapVector(const Eigen::Matrix<T, N, N> &linear, const Eigen::Vector<T, N> &vector) {
    return linear * vector;
}

template <typename T, int N>
Eigen::Matrix<T, N + 1, N + 1> homogeneousMatrix(const Eigen::Matrix<T, N, N> &linear,
                                                 const Eigen::Vector<T, N> &translation) {
    Eigen::Matrix<T, N + 1, N + 1> result = Eigen::Matrix<T, N + 1, N + 1>::Identity();
    result.template block<N, N>(0, 0) = linear;
    result.template block<N, 1>(0, N) = translation;
    return result;
}

} // namespace detail

template <typename T, int N> class Rotation {
    static_assert(std::is_floating_point_v<T>, "Rotation requires a floating-point scalar");
    static_assert(N > 0, "Rotation dimension must be positive");

public:
    using Matrix = Eigen::Matrix<T, N, N>;

    Rotation() = default;

    [[nodiscard]] static Result<Rotation, TransformError> from(Matrix matrix) {
        Rotation result = detail::makeUnchecked<Rotation>(std::move(matrix));
        if (!result.validate()) {
            return Err(TransformError::InvalidRotation);
        }
        return Ok(std::move(result));
    }

    const Matrix &matrix() const { return matrix_; }

    bool validate(T tolerance = defaultTolerance()) const {
        if (!matrix_.allFinite()) {
            return false;
        }
        const Matrix identity = Matrix::Identity();
        return (matrix_.transpose() * matrix_).isApprox(identity, tolerance) &&
               std::abs(matrix_.determinant() - T(1)) <= tolerance;
    }

    Rotation inverse() const { return detail::makeUnchecked<Rotation>(matrix_.transpose()); }

    friend Rotation operator*(const Rotation &left, const Rotation &right) {
        return detail::makeUnchecked<Rotation>(left.matrix_ * right.matrix_);
    }

    static constexpr T defaultTolerance() {
        constexpr int tolerance_multiplier = 100;
        return T(tolerance_multiplier * N) * std::numeric_limits<T>::epsilon();
    }

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    explicit Rotation(Matrix matrix) : matrix_(std::move(matrix)) {}

    Matrix matrix_{Matrix::Identity()};
};

template <typename T, int N> class RigidTransform {
public:
    using Scalar = T;
    static constexpr int dimension = N;
    using Vector = Eigen::Vector<T, N>;
    using LinearMatrix = Eigen::Matrix<T, N, N>;
    using HomogeneousMatrix = Eigen::Matrix<T, N + 1, N + 1>;

    RigidTransform() = default;

    [[nodiscard]] static Result<RigidTransform, TransformError> from(Rotation<T, N> rotation,
                                                                     Vector translation = Vector::Zero()) {
        RigidTransform result = detail::makeUnchecked<RigidTransform>(std::move(rotation), std::move(translation));
        if (!result.translation_.allFinite()) {
            return Err(TransformError::NonFiniteTranslation);
        }
        if (!result.rotation_.validate()) {
            return Err(TransformError::InvalidRotation);
        }
        return Ok(std::move(result));
    }

    const Rotation<T, N> &rotation() const { return rotation_; }
    const Vector &translation() const { return translation_; }
    const LinearMatrix &linear() const { return rotation_.matrix(); }

    Vector mapPoint(const Vector &point) const { return detail::mapPoint<T, N>(linear(), translation_, point); }
    Vector mapVector(const Vector &vector) const { return detail::mapVector<T, N>(linear(), vector); }
    HomogeneousMatrix matrix() const { return detail::homogeneousMatrix<T, N>(linear(), translation_); }

    bool validate() const { return rotation_.validate() && translation_.allFinite(); }

    RigidTransform inverse() const {
        Rotation<T, N> inverse_rotation = rotation_.inverse();
        return detail::makeUnchecked<RigidTransform>(inverse_rotation, -(inverse_rotation.matrix() * translation_));
    }

    AffineTransform<T, N> toAffine() const;

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    RigidTransform(Rotation<T, N> rotation, Vector translation)
        : rotation_(std::move(rotation)), translation_(std::move(translation)) {}

    Rotation<T, N> rotation_{};
    Vector translation_{Vector::Zero()};
};

template <typename T, int N> class SimilarityTransform {
public:
    using Scalar = T;
    static constexpr int dimension = N;
    using Vector = Eigen::Vector<T, N>;
    using LinearMatrix = Eigen::Matrix<T, N, N>;
    using HomogeneousMatrix = Eigen::Matrix<T, N + 1, N + 1>;

    SimilarityTransform() = default;

    [[nodiscard]] static Result<SimilarityTransform, TransformError> from(Rotation<T, N> rotation, T scale,
                                                                          Vector translation = Vector::Zero()) {
        SimilarityTransform result =
            detail::makeUnchecked<SimilarityTransform>(std::move(rotation), scale, std::move(translation));
        if (!result.rotation_.validate()) {
            return Err(TransformError::InvalidRotation);
        }
        if (!std::isfinite(result.scale_)) {
            return Err(TransformError::NonFiniteScale);
        }
        if (result.scale_ <= T(0)) {
            return Err(TransformError::NonPositiveScale);
        }
        if (!result.translation_.allFinite()) {
            return Err(TransformError::NonFiniteTranslation);
        }
        return Ok(std::move(result));
    }

    const Rotation<T, N> &rotation() const { return rotation_; }
    T scale() const { return scale_; }
    const Vector &translation() const { return translation_; }
    LinearMatrix linear() const { return scale_ * rotation_.matrix(); }

    Vector mapPoint(const Vector &point) const { return detail::mapPoint<T, N>(linear(), translation_, point); }
    Vector mapVector(const Vector &vector) const { return detail::mapVector<T, N>(linear(), vector); }
    HomogeneousMatrix matrix() const { return detail::homogeneousMatrix<T, N>(linear(), translation_); }

    bool validate() const {
        return rotation_.validate() && std::isfinite(scale_) && scale_ > T(0) && translation_.allFinite();
    }

    SimilarityTransform inverse() const {
        Rotation<T, N> inverse_rotation = rotation_.inverse();
        const T inverse_scale = T(1) / scale_;
        return detail::makeUnchecked<SimilarityTransform>(inverse_rotation, inverse_scale,
                                                          -(inverse_scale * inverse_rotation.matrix() * translation_));
    }

    AffineTransform<T, N> toAffine() const;

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    SimilarityTransform(Rotation<T, N> rotation, T scale, Vector translation)
        : rotation_(std::move(rotation)), scale_(scale), translation_(std::move(translation)) {}

    Rotation<T, N> rotation_{};
    T scale_{T(1)};
    Vector translation_{Vector::Zero()};
};

// R * diag(scale) has orthogonal columns and is useful for editable local state,
// but this set is not closed under composition or inversion.
template <typename T, int N> class VectorScaleTransform {
public:
    using Scalar = T;
    static constexpr int dimension = N;
    using Vector = Eigen::Vector<T, N>;
    using LinearMatrix = Eigen::Matrix<T, N, N>;
    using HomogeneousMatrix = Eigen::Matrix<T, N + 1, N + 1>;

    VectorScaleTransform() = default;

    [[nodiscard]] static Result<VectorScaleTransform, TransformError> from(Rotation<T, N> rotation, Vector scale,
                                                                           Vector translation = Vector::Zero()) {
        VectorScaleTransform result =
            detail::makeUnchecked<VectorScaleTransform>(std::move(rotation), std::move(scale), std::move(translation));
        if (!result.rotation_.validate()) {
            return Err(TransformError::InvalidRotation);
        }
        if (!result.scale_.allFinite()) {
            return Err(TransformError::NonFiniteScale);
        }
        if (!(result.scale_.array() > T(0)).all()) {
            return Err(TransformError::NonPositiveScale);
        }
        if (!result.translation_.allFinite()) {
            return Err(TransformError::NonFiniteTranslation);
        }
        return Ok(std::move(result));
    }

    const Rotation<T, N> &rotation() const { return rotation_; }
    const Vector &scale() const { return scale_; }
    const Vector &translation() const { return translation_; }
    LinearMatrix linear() const { return rotation_.matrix() * scale_.asDiagonal(); }

    Vector mapPoint(const Vector &point) const { return detail::mapPoint<T, N>(linear(), translation_, point); }
    Vector mapVector(const Vector &vector) const { return detail::mapVector<T, N>(linear(), vector); }
    HomogeneousMatrix matrix() const { return detail::homogeneousMatrix<T, N>(linear(), translation_); }

    bool validate() const {
        return rotation_.validate() && scale_.allFinite() && (scale_.array() > T(0)).all() && translation_.allFinite();
    }

    AffineTransform<T, N> inverse() const;
    AffineTransform<T, N> toAffine() const;

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    VectorScaleTransform(Rotation<T, N> rotation, Vector scale, Vector translation)
        : rotation_(std::move(rotation)), scale_(std::move(scale)), translation_(std::move(translation)) {}

    Rotation<T, N> rotation_{};
    Vector scale_{Vector::Ones()};
    Vector translation_{Vector::Zero()};
};

template <typename T, int N> class AffineTransform {
public:
    using Scalar = T;
    static constexpr int dimension = N;
    using Vector = Eigen::Vector<T, N>;
    using LinearMatrix = Eigen::Matrix<T, N, N>;
    using HomogeneousMatrix = Eigen::Matrix<T, N + 1, N + 1>;

    AffineTransform() = default;

    [[nodiscard]] static Result<AffineTransform, TransformError> from(LinearMatrix linear,
                                                                      Vector translation = Vector::Zero()) {
        AffineTransform result = detail::makeUnchecked<AffineTransform>(std::move(linear), std::move(translation));
        if (!result.linear_.allFinite()) {
            return Err(TransformError::NonFiniteLinear);
        }
        if (!result.translation_.allFinite()) {
            return Err(TransformError::NonFiniteTranslation);
        }
        const T determinant = result.linear_.determinant();
        if (!std::isfinite(determinant)) {
            return Err(TransformError::NonFiniteDeterminant);
        }
        if (determinant <= T(0)) {
            return Err(TransformError::NonPositiveDeterminant);
        }
        return Ok(std::move(result));
    }

    const LinearMatrix &linear() const { return linear_; }
    const Vector &translation() const { return translation_; }

    Vector mapPoint(const Vector &point) const { return detail::mapPoint<T, N>(linear_, translation_, point); }
    Vector mapVector(const Vector &vector) const { return detail::mapVector<T, N>(linear_, vector); }
    HomogeneousMatrix matrix() const { return detail::homogeneousMatrix<T, N>(linear_, translation_); }

    bool validate() const {
        const T determinant = linear_.determinant();
        return linear_.allFinite() && translation_.allFinite() && std::isfinite(determinant) && determinant > T(0);
    }

    AffineTransform inverse() const {
        const LinearMatrix inverse_linear = linear_.inverse();
        return detail::makeUnchecked<AffineTransform>(inverse_linear, -(inverse_linear * translation_));
    }

    const AffineTransform &toAffine() const { return *this; }

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    AffineTransform(LinearMatrix linear, Vector translation)
        : linear_(std::move(linear)), translation_(std::move(translation)) {}

    LinearMatrix linear_{LinearMatrix::Identity()};
    Vector translation_{Vector::Zero()};
};

template <typename T, int N> AffineTransform<T, N> RigidTransform<T, N>::toAffine() const {
    return detail::makeUnchecked<AffineTransform<T, N>>(linear(), translation_);
}

template <typename T, int N> AffineTransform<T, N> SimilarityTransform<T, N>::toAffine() const {
    return detail::makeUnchecked<AffineTransform<T, N>>(linear(), translation_);
}

template <typename T, int N> AffineTransform<T, N> VectorScaleTransform<T, N>::toAffine() const {
    return detail::makeUnchecked<AffineTransform<T, N>>(linear(), translation_);
}

template <typename T, int N> AffineTransform<T, N> VectorScaleTransform<T, N>::inverse() const {
    const LinearMatrix inverse_linear = scale_.cwiseInverse().asDiagonal() * rotation_.matrix().transpose();
    return detail::makeUnchecked<AffineTransform<T, N>>(inverse_linear, -(inverse_linear * translation_));
}

template <typename Transform> struct TransformTraits;

template <typename Transform> struct IsTypedTransform : std::false_type {};

template <typename T, int N> struct IsTypedTransform<RigidTransform<T, N>> : std::true_type {};

template <typename T, int N> struct IsTypedTransform<SimilarityTransform<T, N>> : std::true_type {};

template <typename T, int N> struct IsTypedTransform<VectorScaleTransform<T, N>> : std::true_type {};

template <typename T, int N> struct IsTypedTransform<AffineTransform<T, N>> : std::true_type {};

template <typename Transform> inline constexpr bool is_typed_transform_v = IsTypedTransform<Transform>::value;

template <typename T, int N> struct TransformTraits<RigidTransform<T, N>> {
    using Scalar = T;
    static constexpr int dimension = N;
};

template <typename T, int N> struct TransformTraits<SimilarityTransform<T, N>> {
    using Scalar = T;
    static constexpr int dimension = N;
};

template <typename T, int N> struct TransformTraits<VectorScaleTransform<T, N>> {
    using Scalar = T;
    static constexpr int dimension = N;
};

template <typename T, int N> struct TransformTraits<AffineTransform<T, N>> {
    using Scalar = T;
    static constexpr int dimension = N;
};

template <typename Left, typename Right> struct ComposeResult {
    static_assert(std::is_same_v<typename TransformTraits<Left>::Scalar, typename TransformTraits<Right>::Scalar>,
                  "Transform scalar types must match");
    static_assert(TransformTraits<Left>::dimension == TransformTraits<Right>::dimension,
                  "Transform dimensions must match");
    using type = AffineTransform<typename TransformTraits<Left>::Scalar, TransformTraits<Left>::dimension>;
};

template <typename T, int N> struct ComposeResult<RigidTransform<T, N>, RigidTransform<T, N>> {
    using type = RigidTransform<T, N>;
};

template <typename T, int N> struct ComposeResult<RigidTransform<T, N>, SimilarityTransform<T, N>> {
    using type = SimilarityTransform<T, N>;
};

template <typename T, int N> struct ComposeResult<SimilarityTransform<T, N>, RigidTransform<T, N>> {
    using type = SimilarityTransform<T, N>;
};

template <typename T, int N> struct ComposeResult<SimilarityTransform<T, N>, SimilarityTransform<T, N>> {
    using type = SimilarityTransform<T, N>;
};

template <typename T, int N> struct ComposeResult<RigidTransform<T, N>, VectorScaleTransform<T, N>> {
    using type = VectorScaleTransform<T, N>;
};

template <typename T, int N> struct ComposeResult<SimilarityTransform<T, N>, VectorScaleTransform<T, N>> {
    using type = VectorScaleTransform<T, N>;
};

template <typename Left, typename Right> using compose_result_t = typename ComposeResult<Left, Right>::type;

template <typename Left, typename Right,
          std::enable_if_t<is_typed_transform_v<Left> && is_typed_transform_v<Right>, int> = 0>
compose_result_t<Left, Right> compose(const Left &left, const Right &right) {
    using Result = compose_result_t<Left, Right>;
    using T = typename TransformTraits<Left>::Scalar;
    constexpr int transform_dimension = TransformTraits<Left>::dimension;

    static_assert(std::is_same_v<T, typename TransformTraits<Right>::Scalar>, "Transform scalar types must match");
    static_assert(transform_dimension == TransformTraits<Right>::dimension, "Transform dimensions must match");

    const Eigen::Vector<T, transform_dimension> translation = left.mapPoint(right.translation());

    if constexpr (std::is_same_v<Result, RigidTransform<T, transform_dimension>>) {
        return detail::makeUnchecked<Result>(left.rotation() * right.rotation(), translation);
    } else if constexpr (std::is_same_v<Result, SimilarityTransform<T, transform_dimension>>) {
        T scale = T(1);
        if constexpr (std::is_same_v<Left, SimilarityTransform<T, transform_dimension>>) {
            scale *= left.scale();
        }
        if constexpr (std::is_same_v<Right, SimilarityTransform<T, transform_dimension>>) {
            scale *= right.scale();
        }
        return detail::makeUnchecked<Result>(left.rotation() * right.rotation(), scale, translation);
    } else if constexpr (std::is_same_v<Result, VectorScaleTransform<T, transform_dimension>>) {
        Eigen::Vector<T, transform_dimension> scale = right.scale();
        if constexpr (std::is_same_v<Left, SimilarityTransform<T, transform_dimension>>) {
            scale *= left.scale();
        }
        return detail::makeUnchecked<Result>(left.rotation() * right.rotation(), scale, translation);
    } else {
        return detail::makeUnchecked<Result>(left.linear() * right.linear(), translation);
    }
}

template <typename Left, typename Right,
          std::enable_if_t<is_typed_transform_v<Left> && is_typed_transform_v<Right>, int> = 0>
compose_result_t<Left, Right> operator*(const Left &left, const Right &right) {
    return compose(left, right);
}

template <typename T, int N>
using TransformVariant =
    std::variant<RigidTransform<T, N>, SimilarityTransform<T, N>, VectorScaleTransform<T, N>, AffineTransform<T, N>>;

template <typename T, int N>
TransformVariant<T, N> compose(const TransformVariant<T, N> &left, const TransformVariant<T, N> &right) {
    return std::visit(
        [](const auto &left_value, const auto &right_value) -> TransformVariant<T, N> {
            return compose(left_value, right_value);
        },
        left, right);
}

template <typename T, int N> TransformVariant<T, N> inverse(const TransformVariant<T, N> &transform) {
    return std::visit([](const auto &value) -> TransformVariant<T, N> { return value.inverse(); }, transform);
}

template <typename T, int N> Eigen::Matrix<T, N + 1, N + 1> matrix(const TransformVariant<T, N> &transform) {
    return std::visit([](const auto &value) { return value.matrix(); }, transform);
}

template <typename T, int N>
Eigen::Vector<T, N> mapPoint(const TransformVariant<T, N> &transform, const Eigen::Vector<T, N> &point) {
    return std::visit([&point](const auto &value) { return value.mapPoint(point); }, transform);
}

template <typename T, int N>
Eigen::Vector<T, N> mapVector(const TransformVariant<T, N> &transform, const Eigen::Vector<T, N> &vector) {
    return std::visit([&vector](const auto &value) { return value.mapVector(vector); }, transform);
}

template <typename T, int N> bool validate(const TransformVariant<T, N> &transform) {
    return std::visit([](const auto &value) { return value.validate(); }, transform);
}

// A node is the coordinate frame. These transforms are directed edges:
// parentFromLocal maps this frame's coordinates to its parent's coordinates,
// while worldFromLocal is the same relationship composed to the root.
template <typename T, int N> class FrameNode {
public:
    using Transform = TransformVariant<T, N>;

    FrameNode() = default;
    explicit FrameNode(Transform parent_from_local) : parent_from_local_(std::move(parent_from_local)) {
        recomputeWorldSubtree();
    }

    FrameNode(const FrameNode &) = delete;
    FrameNode &operator=(const FrameNode &) = delete;
    FrameNode(FrameNode &&) = delete;
    FrameNode &operator=(FrameNode &&) = delete;

    ~FrameNode() {
        detachFromParent();
        const std::vector<FrameNode *> children = children_;
        children_.clear();
        for (FrameNode *child : children) {
            child->parent_ = nullptr;
            child->recomputeWorldSubtree();
        }
    }

    FrameNode *parent() { return parent_; }
    const FrameNode *parent() const { return parent_; }
    const std::vector<FrameNode *> &children() const { return children_; }

    const Transform &parentFromLocal() const { return parent_from_local_; }
    const Transform &worldFromLocal() const { return world_from_local_; }

    template <typename TransformType> [[nodiscard]] ConstOptionRef<TransformType> localAs() const {
        if (const TransformType *value = std::get_if<TransformType>(&parent_from_local_)) {
            return std::cref(*value);
        }
        return none;
    }

    template <typename TransformType> [[nodiscard]] ConstOptionRef<TransformType> worldAs() const {
        if (const TransformType *value = std::get_if<TransformType>(&world_from_local_)) {
            return std::cref(*value);
        }
        return none;
    }

    template <typename TransformType> bool localIs() const {
        return std::holds_alternative<TransformType>(parent_from_local_);
    }

    template <typename TransformType> bool worldIs() const {
        return std::holds_alternative<TransformType>(world_from_local_);
    }

    void setParentFromLocal(Transform transform) {
        parent_from_local_ = std::move(transform);
        recomputeWorldSubtree();
    }

    [[nodiscard]] Result<Unit, FrameGraphError> setParent(FrameNode *new_parent) {
        if (new_parent == parent_) {
            return Ok(unit);
        }
        if (new_parent == this) {
            return Err(FrameGraphError::SelfParent);
        }
        for (FrameNode *ancestor = new_parent; ancestor != nullptr; ancestor = ancestor->parent_) {
            if (ancestor == this) {
                return Err(FrameGraphError::CycleDetected);
            }
        }

        detachFromParent();
        parent_ = new_parent;
        if (parent_ != nullptr) {
            parent_->children_.push_back(this);
        }
        recomputeWorldSubtree();
        return Ok(unit);
    }

    bool validate() const {
        if (!utils::validate(parent_from_local_) || !utils::validate(world_from_local_)) {
            return false;
        }
        const Transform expected =
            parent_ == nullptr ? parent_from_local_ : compose(parent_->world_from_local_, parent_from_local_);
        if (!matrix(expected).isApprox(matrix(world_from_local_), comparisonTolerance())) {
            return false;
        }
        if (parent_ != nullptr) {
            const auto count = std::count(parent_->children_.begin(), parent_->children_.end(), this);
            if (count != 1) {
                return false;
            }
        }
        std::unordered_set<const FrameNode *> unique_children;
        for (const FrameNode *child : children_) {
            if (child == nullptr || child->parent_ != this || !unique_children.insert(child).second) {
                return false;
            }
        }
        return true;
    }

    bool validateSubtree() const {
        std::unordered_set<const FrameNode *> visited;
        return validateSubtree(visited);
    }

private:
    static constexpr T comparisonTolerance() {
        constexpr int tolerance_multiplier = 500;
        return T(tolerance_multiplier * N) * std::numeric_limits<T>::epsilon();
    }

    void detachFromParent() {
        if (parent_ == nullptr) {
            return;
        }
        auto &siblings = parent_->children_;
        siblings.erase(std::remove(siblings.begin(), siblings.end(), this), siblings.end());
        parent_ = nullptr;
    }

    void recomputeWorldSubtree() {
        world_from_local_ =
            parent_ == nullptr ? parent_from_local_ : compose(parent_->world_from_local_, parent_from_local_);
        for (FrameNode *child : children_) {
            child->recomputeWorldSubtree();
        }
    }

    bool validateSubtree(std::unordered_set<const FrameNode *> &visited) const {
        if (!visited.insert(this).second || !validate()) {
            return false;
        }
        for (const FrameNode *child : children_) {
            if (!child->validateSubtree(visited)) {
                return false;
            }
        }
        return true;
    }

    FrameNode *parent_{nullptr};
    std::vector<FrameNode *> children_;
    Transform parent_from_local_{RigidTransform<T, N>{}};
    Transform world_from_local_{RigidTransform<T, N>{}};
};

template <typename T, int N>
TransformVariant<T, N> coordinateTransform(const FrameNode<T, N> &destination, const FrameNode<T, N> &source) {
    return compose(inverse(destination.worldFromLocal()), source.worldFromLocal());
}

} // namespace utils
} // namespace vernon

#endif
