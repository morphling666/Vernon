#include "utils/tree_system.hpp"
#include <Eigen/Eigen>
#include <gtest/gtest.h>
#include <iostream>

namespace Vernon {
namespace Utils {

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
template <typename T> Eigen::Matrix3<T> getRotation(T roll, T pitch, T yaw) {
    Eigen::AngleAxis<T> rollAngle(roll, Eigen::Vector3<T>::UnitX());
    Eigen::AngleAxis<T> pitchAngle(pitch, Eigen::Vector3<T>::UnitY());
    Eigen::AngleAxis<T> yawAngle(yaw, Eigen::Vector3<T>::UnitZ());

    Eigen::Quaternion<T> q = yawAngle * pitchAngle * rollAngle;

    return q.matrix();
}

template <typename T> Eigen::Matrix3<T> getRotation(const Eigen::Vector3<T> &rpy) {
    return getRotation(rpy(0), rpy(1), rpy(2));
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
enum CoordinateUpdateCMD { UpdateOrigin = 1, UpdateOrient = 2, UpdateObject = 4, UpdateSubTree = 8 };

enum class TransformUpdateRule { KeepRelativeTransform, KeepWorldTransform };

template <typename T, int DIM> class Frame {
public:
    Frame() {}
    Frame(Eigen::Vector<T, DIM> origin, Eigen::Matrix<T, DIM, DIM> orient = Eigen::Matrix<T, DIM, DIM>::Identity(),
          Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones())
        : world_origin(std::move(origin)), relative_origin(world_origin), world_axis(std::move(orient)),
          relative_axis(world_axis), local_scale(std::move(scale_vector)) {}

    Frame(Eigen::Vector3<T> origin, const std::array<Eigen::Vector<T, DIM>, DIM> &axis,
          Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones())
        : world_origin(std::move(origin)), relative_origin(world_origin), local_scale(std::move(scale_vector)) {

        for (int i = 0; i < DIM; ++i) {
            world_axis.col(i) = axis[i];
        }
        relative_axis = world_axis;
    }
    // origin and rpy
    void setRelativeFrame(Eigen::Vector<T, DIM> origin, Eigen::Matrix<T, DIM, DIM> orient,
                          Eigen::Vector<T, DIM> scale_vector = Eigen::Vector<T, DIM>::Ones()) {
        relative_origin = std::move(origin);
        relative_axis = std::move(orient);
        local_scale = std::move(scale_vector);
    }
    const Eigen::Matrix<T, DIM, DIM> &getWorldRotation() const { return world_axis; }
    const Eigen::Matrix<T, DIM, DIM> &getRelativeRotation() const { return relative_axis; }

    Eigen::Vector<T, DIM> mapFromLocalToWorldVector(const Eigen::Vector<T, DIM> &local_vec) const {
        return world_axis * local_scale.cwiseProduct(local_vec);
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldPosition(const Eigen::Vector<T, DIM> &local_pos) const {
        return world_origin + world_axis * local_scale.cwiseProduct(local_pos);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalVector(const Eigen::Vector<T, DIM> &world_vec) const {
        return (world_axis.inverse() * world_vec).cwiseQuotient(local_scale);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalPosition(const Eigen::Vector<T, DIM> &world_pos) const {
        return (world_axis.inverse() * (world_pos - world_origin)).cwiseQuotient(local_scale);
    }

    const Eigen::Matrix<T, DIM, DIM> &worldAxis() const { return world_axis; }
    Eigen::Matrix<T, DIM, DIM> &worldAxis() { return world_axis; }
    // axis of x,y,z,...
    const auto worldAxis(int i) const { return world_axis.col(i); }
    auto worldAxis(int i) { return world_axis.col(i); }

    const Eigen::Matrix<T, DIM, DIM> &relativeAxis() const { return relative_axis; }
    Eigen::Matrix<T, DIM, DIM> &relativeAxis() { return relative_axis; }
    // local axis of x,y,z,...
    const auto relativeAxis(int i) const { return relative_axis.col(i); }
    auto relativeAxis(int i) { return relative_axis.col(i); }
    // coordinate origin
    const Eigen::Vector<T, DIM> &worldOrigin() const { return world_origin; }
    Eigen::Vector<T, DIM> &worldOrigin() { return world_origin; }
    // coordinate local origin
    const Eigen::Vector<T, DIM> &relativeOrigin() const { return relative_origin; }
    Eigen::Vector<T, DIM> &relativeOrigin() { return relative_origin; }

    const Eigen::Vector<T, DIM> &localScale() const { return local_scale; }
    Eigen::Vector<T, DIM> &localScale() { return local_scale; }

protected:
    Eigen::Vector<T, DIM> world_origin{Eigen::Vector<T, DIM>::Zero()};
    // origin relative to parent frame
    Eigen::Vector<T, DIM> relative_origin{Eigen::Vector<T, DIM>::Zero()};
    // [x, y, z, ...] which is equvalent to rotation
    Eigen::Matrix<T, DIM, DIM> world_axis{Eigen::Matrix<T, DIM, DIM>::Identity()};
    // axis relative to parent frame
    Eigen::Matrix<T, DIM, DIM> relative_axis{Eigen::Matrix<T, DIM, DIM>::Identity()};
    // local scale
    Eigen::Vector<T, DIM> local_scale{Eigen::Vector<T, DIM>::Ones()};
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
    Transform(Frame<T, DIM> frame = Frame<T, DIM>()) : BaseType(), rest_frame(frame), _frame(std::move(frame)) {}
    // define copy and move because multiwaytree delete all
    Transform(const Transform &transform) noexcept { *this = transform; }
    Transform(Transform &&transform) noexcept { *this = std::move(transform); }
    Transform &operator=(const Transform &transform) noexcept {
        rest_frame = transform.rest_frame;
        _frame = transform._frame;
        return *this;
    }
    Transform &operator=(Transform &&transform) noexcept {
        rest_frame = std::move(transform.rest_frame);
        _frame = std::move(transform._frame);
        return *this;
    }
    void setTransformParent(Transform *parent, TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        BaseType::setParent(parent);
        updateSelfAndSubTreeFrame(rule);
    }
    // origin and rpy
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> setRelativeFrame(Eigen::Vector3<T> origin,
                                                      Eigen::Vector3<T> rpy = Eigen::Vector3<T>::Zero()) {
        setRelativeFrame(std::move(origin), getRotation<T>(rpy));
    }

    void setRelativeFrame(Eigen::Vector<T, DIM> origin,
                          Eigen::Matrix<T, DIM, DIM> rotation = Eigen::Matrix<T, DIM, DIM>::Identity(),
                          Eigen::Vector<T, DIM> scale = Eigen::Vector<T, DIM>::Ones(),
                          TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        _frame.setRelativeFrame(std::move(origin), std::move(rotation), std::move(scale));
        updateSelfAndSubTreeFrame(rule);
    }

    Frame<T, DIM> &frame() { return _frame; }
    const Frame<T, DIM> &frame() const { return _frame; }

    const Frame<T, DIM> &restFrame() const { return rest_frame; }
    /// \brief set rest frame, which is useful in several case
    /// 1. when meshes are in a transform tree, set rest frame to align the bind pos and update vertex pos
    /// 2. when colliders are in a transform tree, set rest frame to align the bind pos and update param
    void setRestFrame(Frame<T, DIM> frame, bool align_frame = false) {
        frame = std::move(frame);
        if (align_frame) {
            alignToRestFrame();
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
        return _frame.mapFromLocalToWorldVector(local_vec);
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldPosition(const Eigen::Vector<T, DIM> &local_pos) const {
        return _frame.mapFromLocalToWorldPosition(local_pos);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalVector(const Eigen::Vector<T, DIM> &world_vec) const {
        return _frame.mapFromWorldToLocalVector(world_vec);
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalPosition(const Eigen::Vector<T, DIM> &world_pos) const {
        return _frame.mapFromWorldToLocalPosition(world_pos);
    }
    void translate(const Eigen::Vector<T, DIM> &offset,
                   TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        translateInRefFrame(offset, _frame, rule);
    }
    void rotate(const Eigen::Matrix<T, DIM, DIM> &rotation,
                TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        rotateInRefFrame(rotation, _frame, rule);
    }
    void scale(const Eigen::Vector<T, DIM> &scale_factor,
               TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        scaleInRefFrame(scale_factor, _frame, rule);
    }
    void homogeneousTransform(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                              TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        homogeneousTransformInRefFrame(trans, _frame, rule);
    }
    /// \brief only exist in 3D, rotate in self frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotate(T angle, const Eigen::Vector<T, DIM> &axis,
                                            TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        rotateInRefFrame(angle, axis, _frame, rule);
    }
    /// \brief only exist in 3D, rotate in reference frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT>
    rotateInRefFrame(T angle, const Eigen::Vector<T, DIM> &axis, Frame<T, DIM> ref_frame = Frame<T, DIM>{},
                     TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        rotateInRefFrame(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix(), std::move(ref_frame), rule);
    }
    void translateInRefFrame(const Eigen::Vector<T, DIM> &offset, Frame<T, DIM> ref_frame = Frame<T, DIM>{},
                             TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {

        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);

        _frame.worldOrigin() += world_offset;
        _frame.relativeOrigin() = mapFromWorldToParentPosition(_frame.worldOrigin());
        // update children
        updateSubTreeFrame(rule);
    }
    void rotateInRefFrame(const Eigen::Matrix<T, DIM, DIM> &rotation, Frame<T, DIM> ref_frame = Frame<T, DIM>{},
                          TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {

        // update world frame
        Eigen::Vector<T, DIM> new_origin = rotation * ref_frame.mapFromWorldToLocalPosition(_frame.worldOrigin());
        _frame.worldOrigin() = ref_frame.mapFromLocalToWorldPosition(new_origin);

        Eigen::Matrix<T, DIM, DIM> new_orient;
        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> new_axis = rotation * ref_frame.mapFromWorldToLocalVector(_frame.worldAxis(i));
            _frame.worldAxis(i) = ref_frame.mapFromLocalToWorldVector(new_axis);
        }
        // update relative frame
        updateKeepWorldFrame();
        // update subtree
        updateSubTreeFrame(rule);
    }
    void scaleInRefFrame(const Eigen::Vector<T, DIM> &scale_factor, Frame<T, DIM> ref_frame = Frame<T, DIM>{},
                         TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {

        // update world frame
        Eigen::Vector<T, DIM> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.worldOrigin());
        _frame.worldOrigin() = ref_frame.mapFromLocalToWorldPosition(local_origin.cwiseProduct(scale_factor));

        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM> local_axis = ref_frame.mapFromWorldToLocalVector(_frame.worldAxis(i));
            _frame.worldAxis(i) = ref_frame.mapFromLocalToWorldVector(local_axis.cwiseProduct(scale_factor));
        }

        updateKeepWorldFrame();
        // update subtree
        updateSubTreeFrame(rule);
    }
    void homogeneousTransformInRefFrame(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                        Frame<T, DIM> ref_frame = Frame<T, DIM>{},
                                        TransformUpdateRule rule = TransformUpdateRule::KeepRelativeTransform) {
        // update world frame
        Eigen::Vector<T, DIM + 1> local_origin4{Eigen::Vector<T, DIM + 1>::Ones()};
        local_origin4.template segement<DIM>(0) = ref_frame.mapFromWorldToLocalPosition(_frame.worldOrigin());

        _frame.worldOrigin() = ref_frame.mapFromLocalToWorldPosition((trans * local_origin4).template head<DIM>());

        for (int i = 0; i < DIM; ++i) {
            Eigen::Vector<T, DIM + 1> local_axis4{Eigen::Vector<T, DIM + 1>::Zero()};
            local_axis4.template segment<DIM>(0) = ref_frame.mapFromWorldToLocalVector(_frame.worldAxis(i));
            _frame.worldAxis(i) = ref_frame.mapFromLocalToWorldVector((trans * local_axis4).template head<DIM>());
        }
        updateKeepWorldFrame();
        // update subtree
        updateSubTreeFrame(rule);
    }

    /// \brief update subtree frame
    /// \param rule: KeepRelativeTransform will use relative frame as ref,
    /// KeepWorldTransform will use world frame as ref
    void updateSelfAndSubTreeFrame(TransformUpdateRule rule) {
        // update self
        if (rule == TransformUpdateRule::KeepRelativeTransform) {
            updateKeepRelativeFrame();
        } else if (rule == TransformUpdateRule::KeepWorldTransform) {
            updateKeepWorldFrame();
        }
        // update subtree
        updateSubTreeFrame(rule);
    }
    /// \brief update subtree frame
    /// \param rule: KeepRelativeTransform will use relative frame as ref,
    /// KeepWorldTransform will use world frame as ref
    void updateSubTreeFrame(TransformUpdateRule rule) {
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
        // trs
        Eigen::Matrix<T, DIM + 1, DIM + 1> translate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        translate_mat.template block<DIM, 1>(0, DIM) = _frame.relativeOrigin();

        Eigen::Matrix<T, DIM + 1, DIM + 1> rotate_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        rotate_mat.template block<DIM, DIM>(0, 0) = _frame.getRelativeRotation();

        Eigen::Matrix<T, DIM + 1, DIM + 1> scale_mat{Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()};
        for (int i = 0; i < DIM; ++i) {
            scale_mat(i, i) = _frame.localScale()(i);
        }
        return translate_mat * rotate_mat * scale_mat;
    }

protected:
    virtual void alignToRestFrame() {}
    [[deprecated]] virtual void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset,
                                                        const Frame<T, DIM> &ref_frame) {}
    [[deprecated]] virtual void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor,
                                                    const Frame<T, DIM> &ref_frame) {}
    [[deprecated]] virtual void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation,
                                                     const Frame<T, DIM> &ref_frame) {}
    [[deprecated]] virtual void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                                                   const Frame<T, DIM> &ref_frame) {}
    void updateKeepWorldFrame() {
        if (BaseType::_parent) {
            Frame<T, DIM> &parent_frame = BaseType::_parent->frame();
            _frame.relativeOrigin() = parent_frame.mapFromWorldToLocalPosition(_frame.worldOrigin());
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                _frame.relativeAxis(i) = parent_frame.mapFromWorldToLocalVector(_frame.worldAxis(i));
            }
        } else {
            _frame.relativeOrigin() = _frame.worldOrigin();
            _frame.relativeAxis() = _frame.worldAxis();
        }
    }
    void updateKeepRelativeFrame() {
        if (BaseType::_parent) {
            Frame<T, DIM> &parent_frame = BaseType::_parent->frame();
            _frame.worldOrigin() = parent_frame.mapFromLocalToWorldPosition(_frame.relativeOrigin());
            for (int i = 0; i < DIM; ++i) {
                _frame.worldAxis(i) = parent_frame.mapFromLocalToWorldVector(_frame.relativeAxis(i));
            }
        } else {
            _frame.worldOrigin() = _frame.relativeOrigin();
            _frame.worldAxis() = _frame.relativeAxis();
        }
    }
    // concept like bind pos frame
    Frame<T, DIM> rest_frame;
    // transform frame
    Frame<T, DIM> _frame;
};

template <typename T> using Transform2 = Transform<T, 2>;
template <typename T> using Transform3 = Transform<T, 3>;

using Transform2f = Transform2<float>;
using Transform2d = Transform2<double>;

using Transform3f = Transform3<float>;
using Transform3d = Transform3<double>;

} // namespace Utils
} // namespace Vernon