#ifndef VERNON_GEOMETRY_TESTS_PLACED_SHAPES_H
#define VERNON_GEOMETRY_TESTS_PLACED_SHAPES_H

#include "geometry/collision/contacts.hpp"

namespace vernon::geometry::testing {

template <typename T, int DIM> using Pose = utils::RigidTransform<T, DIM>;

template <typename T, int DIM>
Pose<T, DIM> poseAt(const Eigen::Vector<T, DIM> &translation,
                    const Eigen::Matrix<T, DIM, DIM> &rotation = Eigen::Matrix<T, DIM, DIM>::Identity()) {
    return Pose<T, DIM>::from(utils::Rotation<T, DIM>::nearest(rotation).unwrap(), translation).unwrap();
}

inline Pose<float, 3> at(const Eigen::Vector3f &translation,
                         const Eigen::Matrix3f &rotation = Eigen::Matrix3f::Identity()) {
    return poseAt<float, 3>(translation, rotation);
}

/// \brief a shape with the pose that places it
template <typename Shape, typename T = float, int DIM = 3> struct Placed {
    Shape shape;
    Pose<T, DIM> pose;
};

inline Placed<Sphere3f> sphereAt(float radius, const Eigen::Vector3f &center = Eigen::Vector3f::Zero()) {
    return {Sphere3f(radius), at(center)};
}

inline Placed<Box3f> boxAt(const Eigen::Vector3f &size, const Eigen::Vector3f &center = Eigen::Vector3f::Zero(),
                           const Eigen::Matrix3f &rotation = Eigen::Matrix3f::Identity()) {
    return {Box3f(size), at(center, rotation)};
}

/// \brief the capsule whose axis runs from `start` to `end`
inline Placed<Capsule3f> capsuleBetween(const Eigen::Vector3f &start, const Eigen::Vector3f &end, float radius) {
    const Eigen::Matrix3f turn =
        Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::UnitZ(), end - start).toRotationMatrix();
    return {Capsule3f((end - start).norm(), radius), at((start + end) / 2, turn)};
}

template <typename A, typename B, typename T, int DIM>
CollisionResult<T, DIM> collide(const Placed<A, T, DIM> &a, const Placed<B, T, DIM> &b) {
    return geometry::collide(a.shape, a.pose, b.shape, b.pose);
}

template <typename A, typename B, typename T>
std::vector<ContactManifold<T>> contacts(const Placed<A, T, 3> &a, const Placed<B, T, 3> &b, T max_distance = 0) {
    return geometry::contacts(a.shape, a.pose, b.shape, b.pose, max_distance);
}

} // namespace vernon::geometry::testing

#endif
