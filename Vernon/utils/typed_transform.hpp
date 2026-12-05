#ifndef VERNON_UTILS_TYPED_TRANSFORM_HPP
#define VERNON_UTILS_TYPED_TRANSFORM_HPP

#include "result.hpp"
#include "types.h"

#include <Eigen/Core>
#include <Eigen/LU>
#include <Eigen/SVD>

#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>
#include <variant>

namespace vernon {
namespace utils {

template <typename T> constexpr T radians(T degrees) {
    static_assert(std::is_floating_point_v<T>, "radians requires a floating-point angle");
    return degrees * static_cast<T>(EIGEN_PI) / T(180);
}

enum class TransformError : u8 {
    InvalidRotation,
    NonFiniteTranslation,
    NonFiniteScale,
    NonPositiveScale,
    ZeroScale,
    NonFiniteLinear,
    NonFiniteDeterminant,
    SingularLinear,
};

inline const char *describe(TransformError error) {
    switch (error) {
    case TransformError::InvalidRotation:
        return "the rotation is not orthonormal with determinant 1";
    case TransformError::NonFiniteTranslation:
        return "the translation is not finite";
    case TransformError::NonFiniteScale:
        return "the scale is not finite";
    case TransformError::NonPositiveScale:
        return "the scale is not positive";
    case TransformError::ZeroScale:
        return "a scale is zero";
    case TransformError::NonFiniteLinear:
        return "the linear map is not finite";
    case TransformError::NonFiniteDeterminant:
        return "the linear map's determinant is not finite";
    case TransformError::SingularLinear:
        return "the linear map is singular";
    }
    return "an unknown transform error";
}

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

    /// The rotation nearest `matrix` in the Frobenius norm, for a matrix that holds one up to rounding or a scale. A
    /// mirroring or singular matrix holds none.
    [[nodiscard]] static Result<Rotation, TransformError> nearest(const Matrix &matrix) {
        if (!matrix.allFinite() || !(matrix.determinant() > T(0))) {
            return Err(TransformError::InvalidRotation);
        }
        const Eigen::JacobiSVD<Matrix> svd(matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);
        return from(svd.matrixU() * svd.matrixV().transpose());
    }

    /// Roll `rpy.x()` about x, then pitch `rpy.y()` about y, then yaw `rpy.z()` about z, in radians, all about the
    /// fixed axes: Rz(yaw) Ry(pitch) Rx(roll), as URDF's `rpy`. Non-finite angles are an error.
    template <int M = N, std::enable_if_t<M == 3, int> = 0>
    [[nodiscard]] static Result<Rotation, TransformError> fromRollPitchYaw(const Eigen::Vector<T, 3> &rpy) {
        const T cr = std::cos(rpy.x());
        const T sr = std::sin(rpy.x());
        const T cp = std::cos(rpy.y());
        const T sp = std::sin(rpy.y());
        const T cy = std::cos(rpy.z());
        const T sy = std::sin(rpy.z());
        Matrix matrix;
        matrix << cy * cp, (cy * sp * sr) - (sy * cr), (cy * sp * cr) + (sy * sr), //
            sy * cp, (sy * sp * sr) + (cy * cr), (sy * sp * cr) - (cy * sr),       //
            -sp, cp * sr, cp * cr;
        return from(std::move(matrix));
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
// but this set is not closed under composition or inversion. A negative scale mirrors; a zero scale is no affine map,
// since it has no inverse. Signs are canonical, so equal maps store equal values: only the first scale may be
// negative, and `from` moves other signs into the rotation.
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
        if (!result.invertible()) {
            return Err(TransformError::ZeroScale);
        }
        if (!result.translation_.allFinite()) {
            return Err(TransformError::NonFiniteTranslation);
        }
        result.canonicalizeSigns();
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
        return rotation_.validate() && scale_.allFinite() && invertible() && translation_.allFinite() &&
               (scale_.tail(N - 1).array() > T(0)).all();
    }

    AffineTransform<T, N> inverse() const;
    AffineTransform<T, N> toAffine() const;

private:
    template <typename Transform, typename... Args> friend Transform detail::makeUnchecked(Args &&...args);

    VectorScaleTransform(Rotation<T, N> rotation, Vector scale, Vector translation)
        : rotation_(std::move(rotation)), scale_(std::move(scale)), translation_(std::move(translation)) {}

    // `Eigen::FullPivLU`'s default rank threshold, so a vector-scale transform is accepted exactly when its affine
    // form is.
    bool invertible() const {
        const Vector magnitude = scale_.cwiseAbs();
        return magnitude.minCoeff() > T(N) * std::numeric_limits<T>::epsilon() * magnitude.maxCoeff();
    }

    // Negating column `axis` of the rotation and `scale_[axis]` keeps the map; negating it with column 0 keeps the
    // rotation proper, so the first axis ends up holding the parity of the mirrors.
    void canonicalizeSigns() {
        typename Rotation<T, N>::Matrix rotation = rotation_.matrix();
        for (int axis = 1; axis < N; ++axis) {
            if (scale_[axis] > T(0)) {
                continue;
            }
            scale_[axis] = -scale_[axis];
            scale_[0] = -scale_[0];
            rotation.col(axis) = -rotation.col(axis);
            rotation.col(0) = -rotation.col(0);
        }
        rotation_ = detail::makeUnchecked<Rotation<T, N>>(std::move(rotation));
    }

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
        if (!std::isfinite(result.linear_.determinant())) {
            return Err(TransformError::NonFiniteDeterminant);
        }
        if (!Eigen::FullPivLU<LinearMatrix>(result.linear_).isInvertible()) {
            return Err(TransformError::SingularLinear);
        }
        return Ok(std::move(result));
    }

    const LinearMatrix &linear() const { return linear_; }
    const Vector &translation() const { return translation_; }

    Vector mapPoint(const Vector &point) const { return detail::mapPoint<T, N>(linear_, translation_, point); }
    Vector mapVector(const Vector &vector) const { return detail::mapVector<T, N>(linear_, vector); }
    HomogeneousMatrix matrix() const { return detail::homogeneousMatrix<T, N>(linear_, translation_); }

    bool validate() const {
        return linear_.allFinite() && translation_.allFinite() && std::isfinite(linear_.determinant()) &&
               Eigen::FullPivLU<LinearMatrix>(linear_).isInvertible();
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

/// `transform` itself when it is a vector-scale transform; otherwise the rotation nearest its linear map, after a
/// mirror moves to the first axis, with the scales that map has along the rotated axes. A shear is dropped.
template <typename T, int N>
Result<VectorScaleTransform<T, N>, TransformError> nearestVectorScale(const TransformVariant<T, N> &transform) {
    if (const auto *vector_scale = std::get_if<VectorScaleTransform<T, N>>(&transform)) {
        return Ok(*vector_scale);
    }
    const Eigen::Matrix<T, N + 1, N + 1> homogeneous = matrix(transform);
    const Eigen::Matrix<T, N, N> linear = homogeneous.template block<N, N>(0, 0);
    Eigen::Vector<T, N> mirror = Eigen::Vector<T, N>::Ones();
    if (linear.determinant() < T(0)) {
        mirror[0] = T(-1);
    }
    const Eigen::Matrix<T, N, N> unmirrored = linear * mirror.asDiagonal();
    auto rotation = Rotation<T, N>::nearest(unmirrored);
    if (!rotation) {
        return Err(rotation.unwrap_err());
    }
    Eigen::Vector<T, N> scale = (rotation.unwrap().matrix().transpose() * unmirrored).diagonal().cwiseProduct(mirror);
    return VectorScaleTransform<T, N>::from(std::move(rotation).unwrap(), std::move(scale),
                                            homogeneous.template block<N, 1>(0, N));
}

} // namespace utils
} // namespace vernon

#endif
