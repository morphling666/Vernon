#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "macro.h"
#include "reflection/reflection.h"
#include "tree_system.hpp"

#include <Eigen/Eigen>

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

template <typename T>
Eigen::Matrix4<T> rotate(const Eigen::Matrix4<T> &prev_rot, const Eigen::Matrix3<T> &rotation) {
    Eigen::Matrix4<T> rot4{Eigen::Matrix4<T>::Identity()};
    rot4.block(0, 0, 3, 3) = rotation;
    return prev_rot * rot4;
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

template <typename T>
void detachTransform(const Eigen::Matrix4<T> &transform, Eigen::Vector3<T> &translate, Eigen::Matrix3<T> &rotation,
                     Eigen::Vector3<T> &scale) {
    translate = Eigen::Vector3<T>(transform(0, 3), transform(1, 3), transform(2, 3));
    rotation = Eigen::Matrix3<T>::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = transform(i, j);
        }
    }
    for (int i = 0; i < 3; ++i) {
        scale(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
                             rotation(2, i) * rotation(2, i));
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = rotation(i, j) / scale(j);
        }
    }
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

template <typename T, int DIM> class Frame {
public:
    Frame() {
        _origin.setZero();
        local_origin.setZero();
        _axis.setIdentity();
        local_axis = _axis;
    }
    Frame(Eigen::Vector<T, DIM> o, Eigen::Matrix<T, DIM, DIM> axis_matrix = Eigen::Matrix<T, DIM, DIM>::Identity())
        : _origin(std::move(o)), local_origin(_origin), _axis(std::move(axis_matrix)), local_axis(_axis) {}

    Frame(Eigen::Vector3<T> o, const std::array<Eigen::Vector<T, DIM>, DIM> &axis)
        : _origin(std::move(o)), local_origin(_origin) {

        for (int i = 0; i < DIM; ++i) {
            _axis.col(i) = axis[i];
        }
        local_axis = _axis;
    }
    // origin and rpy
    void setLocalCoordinate(Eigen::Vector<T, DIM> origin, Eigen::Matrix<T, DIM, DIM> orient) {
        local_origin = std::move(origin);
        local_axis = std::move(orient);
    }
    const Eigen::Matrix<T, DIM, DIM> &getWorldRotation() const { return _axis; }
    const Eigen::Matrix<T, DIM, DIM> &getLocalRotation() const { return local_axis; }
    Eigen::Vector<T, DIM> mapFromLocalToWorldPosition(const Eigen::Vector<T, DIM> &local_pos) const {
        return _origin + _axis * local_pos;
    }
    Eigen::Vector<T, DIM> mapFromLocalToWorldVector(const Eigen::Vector<T, DIM> &local_vec) const {
        return _axis * local_vec;
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalPosition(const Eigen::Vector<T, DIM> &world_pos) const {
        Eigen::Vector<T, DIM> local_pos = world_pos - _origin;
        return _axis.transpose() * local_pos;
    }
    Eigen::Vector<T, DIM> mapFromWorldToLocalVector(const Eigen::Vector<T, DIM> &world_vec) const {
        return _axis.transpose() * world_vec;
    }
    const Eigen::Matrix<T, DIM, DIM> &axis() const { return _axis; }
    Eigen::Matrix<T, DIM, DIM> &axis() { return _axis; }
    // axis of x,y,z,...
    const auto axis(int i) const { return _axis.col(i); }
    auto axis(int i) { return _axis.col(i); }

    const Eigen::Matrix<T, DIM, DIM> &localAxis() const { return local_axis; }
    Eigen::Matrix<T, DIM, DIM> &localAxis() { return local_axis; }
    // local axis of x,y,z,...
    const auto localAxis(int i) const { return local_axis.col(i); }
    auto localAxis(int i) { return local_axis.col(i); }
    // coordinate origin
    const Eigen::Vector<T, DIM> &origin() const { return _origin; }
    Eigen::Vector<T, DIM> &origin() { return _origin; }
    // coordinate local origin
    const Eigen::Vector<T, DIM> &localOrigin() const { return local_origin; }
    Eigen::Vector<T, DIM> &localOrigin() { return local_origin; }

protected:
    Eigen::Vector<T, DIM> _origin;
    Eigen::Vector<T, DIM> local_origin;
    Eigen::Matrix<T, DIM, DIM> _axis;
    Eigen::Matrix<T, DIM, DIM> local_axis;
};

template <typename T> using Frame3 = Frame<T, 3>;
using Frame3f = Frame3<float>;
using Frame3d = Frame3<double>;

template <typename T, int DIM> class Transform : public MultiwayTree<Transform<T, DIM>> {
    using BaseType = MultiwayTree<Transform<T, DIM>>;

public:
    Transform(Frame<T, DIM> frame = Frame<T, DIM>())
        : BaseType(), _frame(std::move(frame)), _model(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity()) {}
    // define copy and move because multiwaytree delete all
    Transform(const Transform &transform) noexcept { *this = transform; }
    Transform(Transform &&transform) noexcept { *this = std::move(transform); }
    Transform &operator=(const Transform &transform) noexcept {
        _frame = transform._frame;
        _model = transform._model;
        return *this;
    }
    Transform &operator=(Transform &&transform) noexcept {
        _frame = std::move(transform._frame);
        _model = std::move(transform._model);
        return *this;
    }

    Eigen::Matrix<T, DIM + 1, DIM + 1> &model() { return _model; }
    const Eigen::Matrix<T, DIM + 1, DIM + 1> &model() const { return _model; }

    Frame<T, DIM> &frame() { return _frame; }
    const Frame<T, DIM> &frame() const { return _frame; }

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
    void translate(const Eigen::Vector<T, DIM> &offset) { translateInRefFrame(offset, _frame); }
    void rotate(const Eigen::Matrix<T, DIM, DIM> &rotation) { rotateInRefFrame(rotation, _frame); }
    void scale(const Eigen::Vector<T, DIM> &scale_factor) { scaleInRefFrame(scale_factor, _frame); }
    void homogeneousTransform(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans) {
        homogeneousTransformInRefFrame(trans, _frame);
    }
    void translateInRefFrame(const Eigen::Vector<T, DIM> &offset, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                             int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            translateInRefFrameImpl(offset, ref_frame);
        Eigen::Vector<T, DIM> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        if (flags & Utils::UpdateOrigin) {
            _frame.origin() += world_offset;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        // update children
        for (auto &child : BaseType::_children) {
            if (flags & Utils::UpdateSubTree)
                child->translateInRefFrame(offset, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    /// \brief only exist in 3D, rotate in self frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT> rotate(T angle, const Eigen::Vector<T, DIM> &axis) {
        rotateInRefFrame(angle, axis, _frame);
    }
    /// \brief only exist in 3D, rotate in reference frame
    template <typename RetT = void>
    std::enable_if_t<DIM == 3, RetT>
    rotateInRefFrame(T angle, const Eigen::Vector<T, DIM> &axis, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                     int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        rotateInRefFrame(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix(), ref_frame, flags);
    }
    void rotateInRefFrame(const Eigen::Matrix<T, DIM, DIM> &rotation, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                          int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            rotateInRefFrameImpl(rotation, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector<T, DIM> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            local_origin = rotation * local_origin;
            Eigen::Vector<T, DIM> world_origin = ref_frame.mapFromLocalToWorldPosition(local_origin);
            _frame.origin() = world_origin;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        if (flags & Utils::UpdateOrient) {
            Eigen::Matrix<T, DIM, DIM> rot_to_world = ref_frame.getWorldRotation();
            Eigen::Matrix<T, DIM, DIM> final = rot_to_world * rotation * rot_to_world.transpose();
            Eigen::Matrix<T, DIM, DIM> world_axis = final * _frame.axis();
            Eigen::Matrix<T, DIM, DIM> orth = Utils::GramSchmidtProcess<T, DIM>(world_axis);
            // update world axis
            _frame.axis() = std::move(orth);
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                _frame.localAxis(i) = mapFromWorldToParentVector(_frame.axis(i));
            }
        }
        // update children
        for (auto &child : BaseType::_children) {
            if (flags & Utils::UpdateSubTree)
                child->rotateInRefFrame(rotation, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void scaleInRefFrame(const Eigen::Vector<T, DIM> &scale_factor, const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                         int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            scaleInRefFrameImpl(scale_factor, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector<T, DIM> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            local_origin = local_origin.cwiseProduct(scale_factor);
            Eigen::Vector<T, DIM> world_origin = ref_frame.mapFromLocalToWorldPosition(local_origin);
            _frame.origin() = world_origin;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        // update children
        for (auto &child : BaseType::_children) {
            if (flags & Utils::UpdateSubTree)
                child->scaleInRefFrame(scale_factor, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void homogeneousTransformInRefFrame(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                        const Frame<T, DIM> &ref_frame = Frame<T, DIM>{},
                                        int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            homogeneousTransformInRefFrameImpl(trans, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector<T, DIM> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            Eigen::Vector<T, DIM + 1> tmp_origin = Eigen::Vector<T, DIM + 1>::Ones();
            tmp_origin.template head<DIM>() = std::move(local_origin);
            tmp_origin = trans * tmp_origin;
            Eigen::Vector<T, DIM> world_origin = ref_frame.mapFromLocalToWorldPosition(tmp_origin.template head<DIM>());
            _frame.origin() = std::move(world_origin);
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        if (flags & Utils::UpdateOrient) {
            Eigen::Matrix<T, DIM, DIM> rot_to_world = ref_frame.getWorldRotation();
            Eigen::Matrix<T, DIM + 1, DIM + 1> rot_to_world44 = Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity();
            rot_to_world44.block(0, 0, DIM, DIM) = std::move(rot_to_world);
            Eigen::Matrix<T, DIM + 1, DIM + 1> final = rot_to_world44 * trans * rot_to_world44.transpose();

            Eigen::Matrix<T, DIM, DIM> world_axis;
            for (int i = 0; i < DIM; ++i) {
                Eigen::Vector<T, DIM + 1> tmp_coord = Eigen::Vector<T, DIM + 1>::Zero();
                tmp_coord.template head<DIM>() = _frame.axis(i);
                Eigen::Vector<T, DIM + 1> coord = final * tmp_coord;
                world_axis.col(i) = coord.template head<DIM>();
            }
            Eigen::Matrix<T, DIM, DIM> orth = Utils::GramSchmidtProcess<T, DIM>(world_axis);
            // update world axis
            _frame.axis() = std::move(orth);
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                _frame.localAxis(i) = mapFromWorldToParentVector(_frame.axis(i));
            }
        }
        // update children
        for (auto &child : BaseType::_children) {
            if (flags & Utils::UpdateSubTree)
                child->homogeneousTransformInRefFrame(trans, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void updateFrameFromLocal() {
        if (BaseType::_parent) {
            Frame<T, DIM> parent_frame = BaseType::_parent->frame();
            _frame.origin() = parent_frame.mapFromLocalToWorldPosition(_frame.localOrigin());
            // update world axis
            for (int i = 0; i < DIM; ++i) {
                _frame.axis(i) = parent_frame.mapFromLocalToWorldVector(_frame.localAxis(i));
            }
        } else {
            _frame.origin() = _frame.localOrigin();
            _frame.axis() = _frame.localAxis();
        }
        // update child frame
        for (auto &child : BaseType::_children) {
            child->updateFrameFromLocal();
        }
    }
    void updateFrameFromGlobal() {
        if (BaseType::_parent) {
            Frame<T, DIM> parent_frame = BaseType::_parent->frame();
            _frame.localOrigin() = parent_frame.mapFromWorldToLocalPosition(_frame.origin());
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                _frame.localAxis(i) = parent_frame.mapFromWorldToLocalVector(_frame.axis(i));
            }
        } else {
            _frame.localOrigin() = _frame.origin();
            _frame.localAxis() = _frame.axis();
        }
        // update child frame
        for (auto &child : BaseType::_children) {
            child->updateFrameFromGlobal();
        }
    }

protected:
    virtual void translateInRefFrameImpl(const Eigen::Vector<T, DIM> &offset, const Frame<T, DIM> &ref_frame) {
        _model = Utils::translate<T, DIM>(_model, ref_frame.mapFromLocalToWorldVector(offset));
    }
    virtual void scaleInRefFrameImpl(const Eigen::Vector<T, DIM> &scale_factor, const Frame<T, DIM> &ref_frame) {
        Eigen::Matrix<T, DIM + 1, DIM + 1> orient(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
        orient.block(0, 0, DIM, DIM) = ref_frame.getWorldRotation();
        _model = Utils::translate<T, DIM>(_model, -ref_frame.origin());
        // model = orient * scale * orient.transpose() * _model
        _model = Utils::scale<T, DIM>(orient.transpose() * _model, scale_factor);
        _model = orient * _model;
    }
    virtual void rotateInRefFrameImpl(const Eigen::Matrix<T, DIM, DIM> &rotation, const Frame<T, DIM> &ref_frame) {
        Eigen::Matrix<T, DIM + 1, DIM + 1> orient(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
        orient.block(0, 0, DIM, DIM) = ref_frame.getWorldRotation();
        _model = Utils::translate<T, DIM>(_model, -ref_frame.origin());
        // model = rot * rotation * rot.transpose() * _model
        Eigen::Matrix<T, DIM + 1, DIM + 1> rot(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
        rot.block(0, 0, DIM, DIM) = rotation;
        _model = orient * rot * orient.transpose() * _model;
    }
    virtual void homogeneousTransformInRefFrameImpl(const Eigen::Matrix<T, DIM + 1, DIM + 1> &trans,
                                                    const Frame<T, DIM> &ref_frame) {
        Eigen::Matrix<T, DIM + 1, DIM + 1> orient(Eigen::Matrix<T, DIM + 1, DIM + 1>::Identity());
        orient.block(0, 0, DIM, DIM) = ref_frame.getWorldRotation();
        _model = Utils::translate<T, DIM>(_model, -ref_frame.origin());
        // model = rot * rotation * rot.transpose() * _model
        _model = orient * trans * orient.transpose() * _model;
    }
    void updateFrameLocal() {
        for (auto &child : BaseType::_children) {
            child->frame().localOrigin() = _frame.mapFromWorldToLocalPosition(child->frame().origin());
            // update local axis
            for (int i = 0; i < DIM; ++i) {
                child->frame().localAxis(i) = _frame.mapFromWorldToLocalVector(child->frame().axis(i));
            }
        }
    }
    Frame<T, DIM> _frame;
    Eigen::Matrix<T, DIM + 1, DIM + 1> _model;
};

template <typename T> using Transform2 = Transform<T, 2>;
template <typename T> using Transform3 = Transform<T, 3>;

using Transform2f = Transform2<float>;
using Transform2d = Transform2<double>;

using Transform3f = Transform3<float>;
using Transform3d = Transform3<double>;

} // namespace Utils

// CLASS_REFLECTION(Utils::Transform)
// FIELD_BEGIN(Utils::Transform)
// FIELD(origin, Utils::Transform, PROPERTY("Hint", "coordinator origin"), PROPERTY("Vectorf", 3))
// FIELD(axis_x, Utils::Transform, PROPERTY("Hint", "coordinator axis-x"), PROPERTY("Vectorf", 3))
// FIELD(axis_y, Utils::Transform, PROPERTY("Hint", "coordinator axis-y"), PROPERTY("Vectorf", 3))
// FIELD(axis_z, Utils::Transform, PROPERTY("Hint", "coordinator axis-z"), PROPERTY("Vectorf", 3))
// FIELD_END
// CLASS_REFLECTION_END

} // namespace Vernon

#endif
