#ifndef TRANSFORM_HPP
#define TRANSFORM_HPP

#include "macro.h"
#include "tree_system.hpp"
#include <Eigen/Eigen>

namespace vernon {
namespace utils {

/// \brief transform degree to rad
template <typename T> T radians(T angle) { return angle * M_PI / 180; }

template <typename T, int DIM>
Eigen::Matrix<T, DIM + 1, DIM + 1> translate(const Eigen::Matrix<T, DIM + 1, DIM + 1> &prev_trans,
                                             const Eigen::Vector<T, DIM> &offset) {
    Eigen::Matrix<T, DIM + 1, DIM + 1> trans(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
    trans.block(0, DIM, DIM, 1) = offset;
    return prev_trans * trans;
}

template <typename T, int DIM>
Eigen::Matrix<T, DIM + 1, DIM + 1> rotate(const Eigen::Matrix<T, DIM + 1, DIM + 1> &prev_rot,
                                          const Eigen::Matrix<T, DIM, DIM> &rotation) {
    Eigen::Matrix<T, DIM + 1, DIM + 1> rot{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
    rot.template block<DIM, DIM>(0, 0) = rotation;
    return prev_rot * rot;
}

template <typename T>
Eigen::Matrix4<T> rotate(const Eigen::Matrix4<T> &prev_rot, T angle, const Eigen::Vector3<T> &axis) {
    Eigen::Matrix3<T> N;
    Eigen::Vector3<T> axis_norm = axis.normalized();
    N << 0, -axis_norm(2), axis_norm(1), axis_norm(2), 0, -axis_norm(0), -axis_norm(1), axis_norm(0), 0;
    Eigen::Matrix3<T> I = Eigen::Matrix3<T>::Identity();
    Eigen::Matrix3<T> R =
        std::cos(angle) * I + (1 - std::cos(angle)) * axis_norm * axis_norm.transpose() + std::sin(angle) * N;

    Eigen::Matrix4<T> rot;
    rot << R(0, 0), R(0, 1), R(0, 2), 0, R(1, 0), R(1, 1), R(1, 2), 0, R(2, 0), R(2, 1), R(2, 2), 0, 0, 0, 0, 1;
    return prev_rot * rot;
}

template <typename T, int DIM>
Eigen::Matrix<T, DIM + 1, DIM + 1> scale(const Eigen::Matrix<T, DIM + 1, DIM + 1> &prev_scale,
                                         const Eigen::Vector<T, DIM> &scale_factor) {
    Eigen::Matrix<T, DIM + 1, DIM + 1> sc(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
    for (int i = 0; i < DIM; ++i) {
        sc(i, i) = scale_factor(i);
    }
    return prev_scale * sc;
}

// Rotation-Variant SVD and Polar Decomposition, reference:
// https://graphics.pixar.com/library/DynamicDeformablesSiggraph2020/paper.pdf
template <typename T, int DIM>
std::tuple<Eigen::Matrix<T, DIM, DIM>, Eigen::Matrix<T, DIM, DIM>> polarDecompose(const Eigen::Matrix<T, DIM, DIM> &F) {
    // SVD decomposition: F = U * Σ * V^T
    Eigen::JacobiSVD<Eigen::Matrix<T, DIM, DIM>> svd(F, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix<T, DIM, DIM> U = svd.matrixU();
    Eigen::Matrix<T, DIM, DIM> V = svd.matrixV();
    Eigen::Matrix<T, DIM, DIM> sigma = svd.singularValues().asDiagonal();

    // R = U * V^T
    Eigen::Matrix<T, DIM, DIM> R = U * V.transpose();

    // S = V * Σ * V^T
    Eigen::Matrix<T, DIM, DIM> S = V * sigma * V.transpose();

    // refelction matrix L = [1 0     0     ]
    //                       [0 1     0     ]
    //                       [0 0 det(U*V^T)]
    auto rows = F.rows();
    auto cols = F.cols();
    Eigen::Matrix<T, DIM, DIM> L = Eigen::MatrixX<T>::Identity(rows, cols);
    L(rows - 1, cols - 1) = (U * V.transpose()).determinant();
    // Computing the rotation variant of Σ:
    sigma = sigma * L;
    // We need to check whether the reflection is lurking in either Uˆ or Vˆ , and only apply L to that one:
    T det_U = U.determinant();
    T det_V = V.determinant();
    if (det_U < 0 && det_V > 0) {
        U = U * L;
    }
    if (det_U > 0 && det_V < 0) {
        V = V * L;
    }
    // rotation-variant polar decomposition
    return {U * V.transpose(), (V * sigma * V.transpose())};
}

/// \brief Function to decompose a (DIM + 1) x (DIM + 1) homogeneous transform matrix
/// into Translation (T), Rotation (R), and Scale (S)
template <typename T, int DIM>
std::tuple<Eigen::Vector<T, DIM>, Eigen::Matrix<T, DIM, DIM>, Eigen::Vector<T, DIM>>
decomposeTransform(const Eigen::Matrix<T, DIM + 1, DIM + 1> &transform) {
    std::tuple<Eigen::Vector<T, DIM>, Eigen::Matrix<T, DIM, DIM>, Eigen::Vector<T, DIM>> trs;
    // Step 1: Extract Translation
    std::get<0>(trs) = transform.template block<DIM, 1>(0, DIM); // The last column encodes translation

    // Step 2: Extract Scale
    // Extract the upper-left 3x3 portion (rotation + scale)
    Eigen::Matrix<T, DIM, DIM> rotationScale = transform.template block<DIM, DIM>(0, 0);

    // Compute scaling factors
    Eigen::Vector<T, DIM> &scale = std::get<2>(trs);
    for (int i = 0; i < DIM; ++i) {
        scale(i) = rotationScale.col(i).norm(); // Length of the i-th column
    }

    // Step 3: Extract Rotation
    // Normalize the 3x3 matrix by dividing each column by its corresponding scale factor
    Eigen::Matrix<T, DIM, DIM> &rotation = std::get<1>(trs);
    rotation = rotationScale;
    for (int i = 0; i < DIM; ++i) {
        rotation.col(i) /= scale(i); // Normalize the i-th axis
    }

    // Ensure the extracted rotation matrix is orthonormal (optional but recommended)
    // Eigen::JacobiSVD<Eigen::Matrix<T, DIM, DIM>> svd(rotation, Eigen::ComputeFullU | Eigen::ComputeFullV);
    // rotation = svd.matrixU() * svd.matrixV().transpose();

    return trs;
}

template <typename T> Eigen::Matrix4<T> perspective(T eye_fov, T aspect, T z_near, T z_far) {
    Eigen::Matrix4<T> projection;
    float half_angle = 0.5 * eye_fov;
    projection << std::tan(M_PI_2 - half_angle) / aspect, 0, 0, 0, 0, std::tan(M_PI_2 - half_angle), 0, 0, 0, 0,
        -(z_near + z_far) / (z_far - z_near), -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

template <typename T> Eigen::Matrix4<T> frustum(T left, T right, T bottom, T top, T z_near, T z_far) {
    Eigen::Matrix4<T> projection;
    projection << 2 * z_near / (right - left), 0, (right + left) / (right - left), 0, 0, 2 * z_near / (top - bottom),
        (top + bottom) / (top - bottom), 0, 0, 0, -(z_near + z_far) / (z_far - z_near),
        -2 * z_far * z_near / (z_far - z_near), 0, 0, -1, 0;
    return projection;
}

template <typename T> Eigen::Matrix4<T> ortho(T left, T right, T bottom, T top, T z_near, T z_far) {
    Eigen::Matrix4<T> projection;
    projection << 2 / (right - left), 0, 0, -(right + left) / (right - left), 0, 2 / (top - bottom), 0,
        -(top + bottom) / (top - bottom), 0, 0, -2 / (z_far - z_near), -(z_far + z_near) / (z_far - z_near), 0, 0, 0, 1;
    return projection;
}

template <typename T>
Eigen::Matrix4<T> lookAt(const Eigen::Vector3<T> &eye, const Eigen::Vector3<T> &target, const Eigen::Vector3<T> &up) {
    // move back to origin
    Eigen::Matrix4<T> translation(Eigen::Matrix4<T>::Identity());
    for (int i = 0; i < 3; ++i) {
        translation(i, 3) = -eye(i);
    }
    // rotate to identity
    Eigen::Matrix4<T> rotation(Eigen::Matrix4<T>::Identity());
    Eigen::Vector3<T> direction = (target - eye).normalized();
    Eigen::Vector3<T> v = (up - up.dot(direction) * direction).normalized();
    Eigen::Vector3<T> u = v.cross(direction);
    rotation(0, 0) = -u.x();
    rotation(0, 1) = -u.y();
    rotation(0, 2) = -u.z();

    rotation(1, 0) = v.x();
    rotation(1, 1) = v.y();
    rotation(1, 2) = v.z();

    rotation(2, 0) = -direction.x();
    rotation(2, 1) = -direction.y();
    rotation(2, 2) = -direction.z();

    return rotation * translation;
}

// roll around x, then pitch around y and finally yaw around z. All angles are specified in radians.
template <typename T> Eigen::Matrix3<T> getRotationFromEuler(T roll, T pitch, T yaw) {
    Eigen::AngleAxis<T> rollAngle(roll, Eigen::Vector3<T>::UnitX());
    Eigen::AngleAxis<T> pitchAngle(pitch, Eigen::Vector3<T>::UnitY());
    Eigen::AngleAxis<T> yawAngle(yaw, Eigen::Vector3<T>::UnitZ());

    Eigen::Quaternion<T> q = yawAngle * pitchAngle * rollAngle;

    return q.matrix();
}

template <typename T> Eigen::Matrix3<T> getRotationFromEuler(const Eigen::Vector3<T> &rpy) {
    return getRotationFromEuler(rpy(0), rpy(1), rpy(2));
}

template <typename T> Eigen::Vector3<T> getEulerFromQuaternion(const Eigen::Quaternion<T> &quaternion) {
    Eigen::Matrix3<T> rotation = quaternion.toRotationMatrix();
    // Eigen::Matrix3::eulerAngles returns angles in the order of the provided axis sequence.
    // Our convention is roll (X) -> pitch (Y) -> yaw (Z), i.e. R = Rz(yaw) * Ry(pitch) * Rx(roll).
    // Therefore we extract the ZYX sequence and remap it back to RPY.
    Eigen::Vector3<T> zyx = rotation.eulerAngles(2, 1, 0);
    return Eigen::Vector3<T>(zyx[2], zyx[1], zyx[0]);
}

enum TransformCoordinate { WorldCoordinate, CameraCoordinate, ParentCoordinate, LocalCoordinate };

// modified Gram-Schmidt procedure(MSG)
template <typename T, int Size>
Eigen::Matrix<T, Size, Size> GramSchmidtProcess(const Eigen::Matrix<T, Size, Size> &data) {
    Eigen::Matrix<T, Size, Size> v = data;
    Eigen::Matrix<T, Size, Size> q;
    for (int i = 0; i < Size; ++i) {
        q.col(i) = v.col(i).normalized();
        for (int k = i + 1; k < Size; ++k) {
            v.col(k) = v.col(k) - q.col(i).dot(v.col(k)) * q.col(i);
        }
    }
    return q;
}

enum AxisIndex { AXIS_X = 0, AXIS_Y = 1, AXIS_Z = 2 };

enum class FrameUpdateRule { KeepRelativeFrame, KeepWorldFrame };

template <typename T, int DIM> class Frame {
public:
    Frame() = default;
    Frame(Eigen::Vector<T, DIM> origin, Eigen::Matrix<T, DIM, DIM> orient = Eigen::Matrix<T, DIM, DIM>::Identity(),
          Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones())
        : world_origin_(std::move(origin)), world_axis_(std::move(orient)), local_scale_(std::move(scale_vector)) {}
    Frame(Eigen::Vector<T, DIM> origin, const std::array<Eigen::Vector<T, DIM>, DIM> &axis,
          Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones())
        : world_origin_(std::move(origin)), local_scale_(std::move(scale_vector)) {
        for (int i = 0; i < DIM; ++i) {
            world_axis_.col(i) = axis[i];
        }
    }
    // origin and rpy
    void setFrame(Eigen::Vector<T, DIM> origin, Eigen::Matrix<T, DIM, DIM> orient,
                  Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones()) {
        world_origin_ = std::move(origin);
        world_axis_ = std::move(orient);
        local_scale_ = std::move(scale_vector);
    }
    const Eigen::Matrix<T, DIM, DIM> &getWorldRotation() const { return world_axis_; }
    Eigen::Matrix<T, DIM + 1, DIM + 1> getWorldTransform() const {
        // translate * rotation * scale
        Eigen::Matrix<T, DIM + 1, DIM + 1> translate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        translate_mat.template block<DIM, 1>(0, DIM) = world_origin_;

        Eigen::Matrix<T, DIM + 1, DIM + 1> rotate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        rotate_mat.template block<DIM, DIM>(0, 0) = world_axis_;

        Eigen::Matrix<T, DIM + 1, DIM + 1> scale_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        for (int i = 0; i < DIM; ++i) {
            scale_mat(i, i) = local_scale_(i);
        }
        return translate_mat * rotate_mat * scale_mat;
    }

    Eigen::Vector<T, DIM> mapFromLocalToWorldVector(const Eigen::Vector<T, DIM> &local_vec) const {
        return world_axis_ * local_scale_.cwiseProduct(local_vec);
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldPosition(const Eigen::Vector<T, DIM> &local_pos) const {
        return world_origin_ + world_axis_ * local_scale_.cwiseProduct(local_pos);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalVector(const Eigen::Vector<T, DIM> &world_vec) const {
        return (world_axis_.inverse() * world_vec).cwiseQuotient(local_scale_);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalPosition(const Eigen::Vector<T, DIM> &world_pos) const {
        return (world_axis_.inverse() * (world_pos - world_origin_)).cwiseQuotient(local_scale_);
    }
    void translate(const Eigen::Vector<T, DIM> &offset) { world_origin_ += mapFromLocalToWorldVector(offset); }
    void rotate(const Eigen::Matrix<T, DIM, DIM> &rotation) { rotateInRefFrame(rotation, *this); }
    void scale(const Eigen::Vector<T, DIM> &scale_factor) { local_scale_ = local_scale_.cwiseProduct(scale_factor); }
    void homogeneousTransform(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans) {
        homogeneousTransformInRefFrame(trans, *this);
    }
    /// \brief only exist in 3D, rotate in self frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotate(T angle, const Eigen::Vector<T, DIM> &axis) {
        rotate(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix());
    }
    /// \brief only exist in 3D, rotate in reference frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotateInRefFrame(T angle, const Eigen::Vector<T, DIM> &axis,
                                                      const Frame<T, DIM> &ref_frame = Frame<T, DIM>()) {
        rotateInRefFrame(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix(), std::move(ref_frame));
    }
    /// \brief translate current frame in given frame
    void translateInRefFrame(const Eigen::Vector<T, DIM> &offset, const Frame<T, DIM> &ref_frame = Frame<T, DIM>()) {
        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        Frame<T, DIM>::world_origin_ += world_offset;
    }
    /// \brief rotate current frame in given frame
    void rotateInRefFrame(const Eigen::Matrix<T, DIM, DIM> &rotation,
                          const Frame<T, DIM> &ref_frame = Frame<T, DIM>()) {
        Eigen::Vector<T, DIM> new_origin = rotation * ref_frame.mapFromWorldToLocalPosition(world_origin_);
        new_origin = ref_frame.mapFromLocalToWorldPosition(new_origin);
        Eigen::Matrix<T, DIM, DIM> new_orient;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> new_axis = rotation * ref_frame.mapFromWorldToLocalVector(worldAxis(i));
            new_orient.col(i) = ref_frame.mapFromLocalToWorldVector(new_axis);
        }

        world_origin_ = std::move(new_origin);
        world_axis_ = std::move(new_orient);
    }
    /// \brief scale current frame in given frame
    void scaleInRefFrame(const Eigen::Vector<T, DIM> &scale_factor, const Frame<T, DIM> &ref_frame = Frame<T, DIM>()) {
        Eigen::Vector<T, DIM> new_origin = ref_frame.mapFromWorldToLocalPosition(world_origin_);
        new_origin = ref_frame.mapFromLocalToWorldPosition(new_origin.cwiseProduct(scale_factor));

        Eigen::Matrix<T, DIM, DIM> new_orient;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> local_axis = ref_frame.mapFromWorldToLocalVector(worldAxis(i));
            new_orient.col(i) = ref_frame.mapFromLocalToWorldVector(local_axis.cwiseProduct(scale_factor));
        }

        world_origin_ = std::move(new_origin);
        world_axis_ = std::move(new_orient);
    }
    /// \brief homogeneous transform current frame in given frame
    void homogeneousTransformInRefFrame(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                        const Frame<T, DIM> &ref_frame = Frame<T, DIM>()) {
        // update world frame
        Eigen::Vector<T, DIM + 1> local_origin4{Eigen::Vector<T, DIM + 1>::Ones()};
        local_origin4.template segment<DIM>(0) = ref_frame.mapFromWorldToLocalPosition(world_origin_);

        Eigen::Vector<T, DIM> new_origin =
            ref_frame.mapFromLocalToWorldPosition((trans * local_origin4).template head<DIM>());

        Eigen::Matrix<T, DIM, DIM> new_orient;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM + 1> local_axis4{Eigen::Vector<T, DIM + 1>::Zero()};
            local_axis4.template segment<DIM>(0) = ref_frame.mapFromWorldToLocalVector(world_axis_.col(i));
            new_orient.col(i) = ref_frame.mapFromLocalToWorldVector((trans * local_axis4).template head<DIM>());
        }

        world_origin_ = std::move(new_origin);
        world_axis_ = std::move(new_orient);
    }
    const Eigen::Matrix<T, DIM, DIM> &worldAxis() const { return world_axis_; }
    Eigen::Matrix<T, DIM, DIM> &worldAxis() { return world_axis_; }
    // axis of x,y,z,...
    const auto worldAxis(int i) const { return world_axis_.col(i); }
    auto worldAxis(int i) { return world_axis_.col(i); }

    // coordinate origin
    const Eigen::Vector<T, DIM> &worldOrigin() const { return world_origin_; }
    Eigen::Vector<T, DIM> &worldOrigin() { return world_origin_; }

    const Eigen::Vector<T, DIM> &localScale() const { return local_scale_; }
    Eigen::Vector<T, DIM> &localScale() { return local_scale_; }

private:
    Eigen::Vector<T, DIM> world_origin_{Eigen::Vector<T, DIM>::Zero()};
    // [x, y, z, ...] which is equvalent to rotation
    Eigen::Matrix<T, DIM, DIM> world_axis_{Eigen::Matrix<T, DIM, DIM>::Identity()};
    // local scale
    Eigen::Vector<T, DIM> local_scale_{Eigen::Vector<T, DIM>::Ones()};
};

template <typename T> using Frame2 = Frame<T, 2>;
using Frame2f = Frame2<float>;
using Frame2d = Frame2<double>;

template <typename T> using Frame3 = Frame<T, 3>;
using Frame3f = Frame3<float>;
using Frame3d = Frame3<double>;

template <typename T, int DIM> class Transform : public MultiwayTree<Transform<T, DIM>> {
    using BaseType = MultiwayTree<Transform<T, DIM>>;

public:
    enum UpdateAction_ { FrameUpdate = 1, ImplUpdate = 2, SubTreeUpdate = 4 };
    using UpdateAction = int;
    Transform(Frame<T, DIM> frame = Frame<T, DIM>(), Frame<T, DIM> rest_frame = Frame<T, DIM>())
        : BaseType(), frame_(std::move(frame)), rest_frame_(std::move(rest_frame)) {
        relative_origin_ = frame_.worldOrigin();
        relative_axis_ = frame_.worldAxis();
    }
    // define copy and move because multiwaytree delete all
    Transform(const Transform &transform) noexcept { *this = transform; }
    Transform(Transform &&transform) noexcept { *this = std::move(transform); }
    Transform &operator=(const Transform &transform) noexcept {
        relative_origin_ = transform.relative_origin_;
        relative_axis_ = transform.relative_axis_;
        frame_ = transform.frame_;
        rest_frame_ = transform.rest_frame_;
        return *this;
    }
    Transform &operator=(Transform &&transform) noexcept {
        relative_origin_ = std::move(transform.relative_origin_);
        relative_axis_ = std::move(transform.relative_axis_);
        frame_ = std::move(transform.frame_);
        rest_frame_ = std::move(transform.rest_frame_);
        return *this;
    }

    void setTransformParent(Transform *parent, FrameUpdateRule rule = FrameUpdateRule::KeepRelativeFrame) {
        BaseType::setParent(parent);
        updateSelfAndSubTreeFrame(rule);
    }
    // origin and rpy
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> setRelativeFrame(Eigen::Vector3<T> origin,
                                                      Eigen::Vector3<T> rpy = Eigen::Vector3<T>::Zero()) {
        setRelativeFrame(std::move(origin), getRotationFromEuler<T>(rpy));
    }

    void setRelativeFrame(Eigen::Vector<T, DIM> origin,
                          Eigen::Matrix<T, DIM, DIM> rotation = Eigen::Matrix<T, DIM, DIM>::Identity(),
                          FrameUpdateRule rule = FrameUpdateRule::KeepRelativeFrame) {
        relative_origin_ = std::move(origin);
        relative_axis_ = std::move(rotation);
        updateSelfAndSubTreeFrame(rule);
    }
    void setLocalScale(Eigen::Vector<T, DIM> scale_factor, FrameUpdateRule rule = FrameUpdateRule::KeepRelativeFrame) {
        frame_.localScale() = std::move(scale_factor);
        updateSelfAndSubTreeFrame(rule);
    }

    Frame<T, DIM> &frame() { return frame_; }
    const Frame<T, DIM> &frame() const { return frame_; }

    const Frame<T, DIM> &restFrame() const { return rest_frame_; }
    /// \brief set rest frame, which is useful in several case
    /// 1. when meshes are in a transform tree, set rest frame to align the bind pos and update vertex pos
    /// 2. when colliders are in a transform tree, set rest frame to align the bind pos and update param
    void setRestFrame(Frame<T, DIM> frame, bool chase_frame = false) {
        Frame<T, DIM> old_rest_frame = rest_frame_;
        rest_frame_ = std::move(frame);
        if (chase_frame) {
            chasingFrame(old_rest_frame, rest_frame_);
        }
    }

    Eigen::Vector<T, DIM> mapFromWorldToParentPosition(const Eigen::Vector<T, DIM> &world_pos) {
        if (BaseType::_parent) {
            return BaseType::_parent->frame().mapFromWorldToLocalPosition(world_pos);
        }
        return world_pos;
    }
    Eigen::Vector<T, DIM> mapFromWorldToParentVector(const Eigen::Vector<T, DIM> &world_vec) {
        if (BaseType::_parent) {
            return BaseType::_parent->frame().mapFromWorldToLocalVector(world_vec);
        }
        return world_vec;
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldVector(const Eigen::Vector<T, DIM> &local_vec) const {
        return frame_.mapFromLocalToWorldVector(local_vec);
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldPosition(const Eigen::Vector<T, DIM> &local_pos) const {
        return frame_.mapFromLocalToWorldPosition(local_pos);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalVector(const Eigen::Vector<T, DIM> &world_vec) const {
        return frame_.mapFromWorldToLocalVector(world_vec);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalPosition(const Eigen::Vector<T, DIM> &world_pos) const {
        return frame_.mapFromWorldToLocalPosition(world_pos);
    }
    void translate(const Eigen::Vector<T, DIM> &offset, UpdateAction action = FrameUpdate | SubTreeUpdate) {
        translateInRefFrame(offset, frame_, action);
    }
    void rotate(const Eigen::Matrix<T, DIM, DIM> &rotation, UpdateAction action = FrameUpdate | SubTreeUpdate) {
        rotateInRefFrame(rotation, frame_, action);
    }
    void scale(const Eigen::Vector<T, DIM> &scale_factor, UpdateAction action = FrameUpdate | SubTreeUpdate) {
        scaleInRefFrame(scale_factor, frame_, action);
    }
    void homogeneousTransform(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                              UpdateAction action = FrameUpdate | SubTreeUpdate) {
        homogeneousTransformInRefFrame(trans, frame_, action);
    }
    /// \brief only exist in 3D, rotate in self frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotate(T angle, const Eigen::Vector<T, DIM> &axis,
                                            UpdateAction action = FrameUpdate | SubTreeUpdate) {
        rotateInRefFrame(angle, axis, frame_, action);
    }
    /// \brief only exist in 3D, rotate in reference frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotateInRefFrame(T angle, const Eigen::Vector<T, DIM> &axis,
                                                      const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                                                      UpdateAction action = FrameUpdate | SubTreeUpdate) {
        rotateInRefFrame(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix(), ref_frame, action);
    }
    void translateInRefFrame(const Eigen::Vector<T, DIM> &offset, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                             UpdateAction action = FrameUpdate | SubTreeUpdate) {
        if (action & ImplUpdate) {
            translateInRefFrameImpl(offset, ref_frame);
        }
        if (action & FrameUpdate) {
            // update world frame
            frame_.translateInRefFrame(offset, ref_frame);
            // update relative frame
            relative_origin_ = mapFromWorldToParentPosition(frame_.worldOrigin());
            // do something if frame was changed
            frameUpdate();
        }
        // update children
        for (auto &child : BaseType::children()) {
            if (action & SubTreeUpdate)
                child->translateInRefFrame(offset, ref_frame, action);
            else
                child->updateKeepWorldFrame();
        }
    }
    void rotateInRefFrame(const Eigen::Matrix<T, DIM, DIM> &rotation, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                          UpdateAction action = FrameUpdate | SubTreeUpdate) {
        if (action & ImplUpdate) {
            rotateInRefFrameImpl(rotation, ref_frame);
        }
        if (action & FrameUpdate) {
            // update world frame
            frame_.rotateInRefFrame(rotation, ref_frame);
            // update relative frame
            updateKeepWorldFrame();
            // do something if frame was changed
            frameUpdate();
        }
        // update children
        for (auto &child : BaseType::children()) {
            if (action & SubTreeUpdate)
                child->rotateInRefFrame(rotation, ref_frame, action);
            else
                child->updateKeepWorldFrame();
        }
    }
    void scaleInRefFrame(const Eigen::Vector<T, DIM> &scale_factor, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                         UpdateAction action = FrameUpdate | SubTreeUpdate) {
        if (action & ImplUpdate) {
            scaleInRefFrameImpl(scale_factor, ref_frame);
        }

        if (action & FrameUpdate) {
            // update world frame
            frame_.scaleInRefFrame(scale_factor, ref_frame);
            // update relative frame
            updateKeepWorldFrame();
            // do something if frame was changed
            frameUpdate();
        }
        // update children
        for (auto &child : BaseType::children()) {
            if (action & SubTreeUpdate)
                child->scaleInRefFrame(scale_factor, ref_frame, action);
            else
                child->updateKeepWorldFrame();
        }
    }
    void homogeneousTransformInRefFrame(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                        const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                                        UpdateAction action = FrameUpdate | SubTreeUpdate) {
        if (action & ImplUpdate) {
            homogeneousTransformInRefFrame(trans, ref_frame);
        }
        if (action & FrameUpdate) {
            // update world frame
            frame_.homogeneousTransformInRefFrame(trans, ref_frame);
            // update relative frame
            updateKeepWorldFrame();
            // do something if frame was changed
            frameUpdate();
        }
        // update children
        for (auto &child : BaseType::children()) {
            if (action & SubTreeUpdate)
                child->homogeneousTransformInRefFrame(trans, ref_frame, action);
            else
                child->updateKeepWorldFrame();
        }
    }

    /// \brief update subtree frame
    /// \param rule: KeepRelativeTransform will use relative frame as ref,
    /// KeepWorldTransform will use world frame as ref
    void updateSelfAndSubTreeFrame(FrameUpdateRule rule) {
        // update self
        if (rule == FrameUpdateRule::KeepRelativeFrame) {
            updateKeepRelativeFrame();
        } else if (rule == FrameUpdateRule::KeepWorldFrame) {
            updateKeepWorldFrame();
        }
        // update subtree
        updateSubTreeFrame(rule);
    }
    /// \brief update subtree frame
    /// \param rule: KeepRelativeTransform will use relative frame as ref,
    /// KeepWorldTransform will use world frame as ref
    void updateSubTreeFrame(FrameUpdateRule rule) {
        for (auto &child : BaseType::_children) {
            child->updateSelfAndSubTreeFrame(rule);
        }
    }
    Eigen::Matrix<T, DIM + 1, DIM + 1> getWorldTransform() const {
        Eigen::Matrix<T, DIM + 1, DIM + 1> world_transform = getRelativeTransform();
        Transform *p = BaseType::_parent;
        while (p) {
            world_transform = p->getRelativeTransform() * world_transform;
            p = p->_parent;
        }
        return world_transform;
    }
    Eigen::Matrix<T, DIM + 1, DIM + 1> getRelativeTransform() const {
        // translate * rotation * scale
        Eigen::Matrix<T, DIM + 1, DIM + 1> translate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        translate_mat.template block<DIM, 1>(0, DIM) = relative_origin_;

        Eigen::Matrix<T, DIM + 1, DIM + 1> rotate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        rotate_mat.template block<DIM, DIM>(0, 0) = relative_axis_;

        Eigen::Matrix<T, DIM + 1, DIM + 1> scale_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        for (int i = 0; i < DIM; ++i) {
            scale_mat(i, i) = frame_.localScale()(i);
        }
        return translate_mat * rotate_mat * scale_mat;
    }
    const Eigen::Matrix<T, DIM, DIM> &worldAxis() const { return frame_.worldAxis(); }
    Eigen::Matrix<T, DIM, DIM> &worldAxis() { return frame_.worldAxis(); }
    // axis of x,y,z,...
    const auto worldAxis(int i) const { return frame_.worldAxis(i); }
    auto worldAxis(int i) { return frame_.worldAxis(i); }

    // coordinate origin
    const Eigen::Vector<T, DIM> &worldOrigin() const { return frame_.worldOrigin(); }
    Eigen::Vector<T, DIM> &worldOrigin() { return frame_.worldOrigin(); }

    const Eigen::Vector<T, DIM> &localScale() const { return frame_.localScale(); }
    Eigen::Vector<T, DIM> &localScale() { return frame_.localScale(); }

    const Eigen::Matrix<T, DIM, DIM> &relativeAxis() const { return relative_axis_; }
    Eigen::Matrix<T, DIM, DIM> &relativeAxis() { return relative_axis_; }
    // local axis of x,y,z,...
    const auto relativeAxis(int i) const { return relative_axis_.col(i); }
    auto relativeAxis(int i) { return relative_axis_.col(i); }

    // coordinate local origin
    const Eigen::Vector<T, DIM> &relativeOrigin() const { return relative_origin_; }
    Eigen::Vector<T, DIM> &relativeOrigin() { return relative_origin_; }

protected:
    virtual void frameUpdate() {}
    virtual void chasingFrame(const utils::Frame<T, DIM> &from_frame, const utils::Frame<T, DIM> &to_frame) {}
    virtual void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const Frame<T, DIM> &ref_frame) {}
    virtual void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor, const Frame<T, DIM> &ref_frame) {}
    virtual void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation, const Frame<T, DIM> &ref_frame) {}
    virtual void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                                    const Frame<T, DIM> &ref_frame) {}
    void updateKeepWorldFrame() {
        if (BaseType::_parent) {
            Frame<T, DIM> &parent_frame = BaseType::_parent->frame();
            relative_origin_ = parent_frame.mapFromWorldToLocalPosition(frame_.worldOrigin());
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                relative_axis_.col(i) = parent_frame.mapFromWorldToLocalVector(frame_.worldAxis(i));
            }
        } else {
            relative_origin_ = frame_.worldOrigin();
            relative_axis_ = frame_.worldAxis();
        }
    }
    void updateKeepRelativeFrame() {
        if (BaseType::_parent) {
            Frame<T, DIM> &parent_frame = BaseType::_parent->frame();
            frame_.worldOrigin() = parent_frame.mapFromLocalToWorldPosition(relative_origin_);
            for (int i = 0; i < DIM; ++i) {
                frame_.worldAxis(i) = parent_frame.mapFromLocalToWorldVector(relative_axis_.col(i));
            }
        } else {
            frame_.worldOrigin() = relative_origin_;
            frame_.worldAxis() = relative_axis_;
        }
    }
    // origin relative to parent frame
    Eigen::Vector<T, DIM> relative_origin_{Eigen::Vector<T, DIM>::Zero()};
    // axis relative to parent frame
    Eigen::Matrix<T, DIM, DIM> relative_axis_{Eigen::Matrix<T, DIM, DIM>::Identity()};
    // transform frame
    Frame<T, DIM> frame_;
    // concept like bind pos frame
    Frame<T, DIM> rest_frame_;
};

template <typename T> using Transform2 = Transform<T, 2>;
template <typename T> using Transform3 = Transform<T, 3>;

using Transform2f = Transform2<float>;
using Transform2d = Transform2<double>;

using Transform3f = Transform3<float>;
using Transform3d = Transform3<double>;

} // namespace utils
} // namespace vernon

#endif
