#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "graph.h"
#include "macro.h"
#include "reflection/reflection.h"
#include "tree_system.h"

namespace Vernon {
namespace Utils {

/// \brief transform degree to rad
template <typename T> T radians(T angle) { return angle * M_PI / 180; }

template <typename T>
Eigen::Matrix4<T> translate(const Eigen::Matrix4<T> &prev_trans, const Eigen::Vector3<T> &offset) {
    Eigen::Matrix4<T> trans(Eigen::Matrix4<T>::Identity());
    for (int i = 0; i < 3; ++i) {
        trans(i, 3) = offset(i);
    }
    return prev_trans * trans;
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

template <typename T>
Eigen::Matrix4<T> scale(const Eigen::Matrix4<T> &prev_scale, const Eigen::Vector3<T> &scale_factor) {
    Eigen::Matrix4<T> sc(Eigen::Matrix4<T>::Identity());
    for (int i = 0; i < 3; ++i) {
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

template <typename DataType> class MultiwayTree {
public:
    MultiwayTree() : _parent(nullptr) {}
    DataType *parent() const { return _parent; }
    const std::vector<DataType *> &children() const { return _children; }
    void addChild(DataType *parent, DataType *child) {
        if (!offset_map.count(child)) {
            child->setParent(parent);
            _children.emplace_back(child);
        }
    }
    void removeChild(DataType *child) {
        if (offset_map.count(child)) {
            child->setParent(nullptr);
            size_t pos = offset_map[child];
            size_t size = _children.size();
            if (pos != size - 1) {
                DataType *last_elem = _children[size - 1];
                offset_map[last_elem] = pos;
                std::swap(_children[pos], _children[size - 1]);
            }
            _children.pop_back();
            offset_map.erase(child);
        }
    }

protected:
    void setParent(DataType *parent) { _parent = parent; }
    DataType *_parent;
    std::vector<DataType *> _children;
    std::unordered_map<DataType *, size_t> offset_map;
};

template <typename T> class Frame {
public:
    Frame() {
        _origin.setZero();
        local_origin.setZero();
        _axis << 1, 0, 0, 0, 1, 0, 0, 0, 1;
        local_axis = _axis;
    }
    Frame(const Eigen::Vector3<T> &o, const Eigen::Matrix3<T> &axis_matrix = Eigen::Matrix3<T>::Identity())
        : _origin(o), local_origin(o), _axis(axis_matrix), local_axis(axis_matrix) {}
    Frame(const Eigen::Vector3<T> &o, const Eigen::Vector3<T> &x, const Eigen::Vector3<T> &y,
          const Eigen::Vector3<T> &z)
        : _origin(o), local_origin(o) {
        _axis.block(0, 0, 3, 1) = x;
        _axis.block(0, 1, 3, 1) = y;
        _axis.block(0, 2, 3, 1) = z;
        local_axis = _axis;
    }
    // origin and rpy
    void setLocalCoordinate(const Eigen::Vector3<T> &origin, const Eigen::Vector3<T> &orient) {
        local_origin = origin;
        local_axis = getRotation(orient);
    }
    const Eigen::Matrix3<T> &getWorldRotation() const { return _axis; }
    const Eigen::Matrix3<T> &getLocalRotation() const { return local_axis; }
    Eigen::Vector3<T> mapFromLocalToWorldPosition(const Eigen::Vector3<T> &local_pos) const {
        return _origin + _axis * local_pos;
    }
    Eigen::Vector3<T> mapFromLocalToWorldVector(const Eigen::Vector3<T> &local_vec) const { return _axis * local_vec; }
    Eigen::Vector3<T> mapFromWorldToLocalPosition(const Eigen::Vector3<T> &world_pos) const {
        Eigen::Vector3<T> local_pos = world_pos - _origin;
        return _axis.transpose() * local_pos;
    }
    Eigen::Vector3<T> mapFromWorldToLocalVector(const Eigen::Vector3<T> &world_vec) const {
        return _axis.transpose() * world_vec;
    }
    const Eigen::Matrix3<T> &axis() const { return _axis; }
    Eigen::Matrix3<T> &axis() { return _axis; }
    // axis of x,y,z,...
    const auto axis(int i) const { return _axis.col(i); }
    auto axis(int i) { return _axis.col(i); }

    const Eigen::Matrix3<T> &localAxis() const { return local_axis; }
    Eigen::Matrix3<T> &localAxis() { return local_axis; }
    // local axis of x,y,z,...
    const auto localAxis(int i) const { return local_axis.col(i); }
    auto localAxis(int i) { return local_axis.col(i); }
    // coordinate origin
    const Eigen::Vector3<T> &origin() const { return _origin; }
    Eigen::Vector3<T> &origin() { return _origin; }
    // coordinate local origin
    const Eigen::Vector3<T> &localOrigin() const { return local_origin; }
    Eigen::Vector3<T> &localOrigin() { return local_origin; }

protected:
    Eigen::Vector3<T> _origin;
    Eigen::Vector3<T> local_origin;
    Eigen::Matrix3<T> _axis;
    Eigen::Matrix3<T> local_axis;
};

template <typename T> class Transform : public MultiwayTree<Transform<T>> {
public:
    Transform(const Frame<T> &frame = Frame<T>()) : MultiwayTree<Transform<T>>(), _frame(frame) {}
    Frame<T> &frame() { return _frame; }
    const Frame<T> &frame() const { return _frame; }
    void addChild(Transform<T> *child) { MultiwayTree<Transform<T>>::addChild(this, child); }
    Eigen::Vector3<T> mapFromWorldToParentPosition(const Eigen::Vector3<T> &world_pos) {
        if (MultiwayTree<Transform<T>>::_parent) {
            return MultiwayTree<Transform<T>>::_parent->frame().mapFromWorldToLocalPosition(world_pos);
        }
        return world_pos;
    }
    Eigen::Vector3<T> mapFromWorldToParentVector(const Eigen::Vector3<T> &world_vec) {
        if (MultiwayTree<Transform<T>>::_parent) {
            return MultiwayTree<Transform<T>>::_parent->frame().mapFromWorldToLocalVector(world_vec);
        }
        return world_vec;
    }
    void translate(const Eigen::Vector3<T> &offset) { translateInRefFrame(offset, _frame); }
    void rotate(T angle, const Eigen::Vector3<T> &axis) { rotateInRefFrame(angle, axis, _frame); }
    void rotate(const Eigen::Matrix3<T> &rotation) { rotateInRefFrame(rotation, _frame); }
    void scale(const Eigen::Vector3<T> &scale_factor) { scaleInRefFrame(scale_factor, _frame); }
    void homogeneousTransform(const Eigen::Matrix4<T> &trans) { homogeneousTransformInRefFrame(trans, _frame); }
    void translateInRefFrame(const Eigen::Vector3<T> &offset, const Frame<T> &ref_frame = Frame<T>{},
                             int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            translateInRefFrameImpl(offset, ref_frame);
        Eigen::Vector3<T> world_offset = ref_frame.mapFromLocalToWorldVector(offset);
        if (flags & Utils::UpdateOrigin) {
            _frame.origin() += world_offset;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        // update children
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            if (flags & Utils::UpdateSubTree)
                child->translateInRefFrame(offset, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void rotateInRefFrame(T angle, const Eigen::Vector3<T> &axis, const Frame<T> &ref_frame = Frame<T>{},
                          int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        rotateInRefFrame(Eigen::AngleAxis<T>(angle, axis).toRotationMatrix(), ref_frame, flags);
    }
    void rotateInRefFrame(const Eigen::Matrix3<T> &rotation, const Frame<T> &ref_frame = Frame<T>{},
                          int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            rotateInRefFrameImpl(rotation, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            local_origin = rotation * local_origin;
            Eigen::Vector3<T> world_origin = ref_frame.mapFromLocalToWorldPosition(local_origin);
            _frame.origin() = world_origin;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        if (flags & Utils::UpdateOrient) {
            Eigen::Matrix3<T> rot_to_world = ref_frame.getWorldRotation();
            Eigen::Matrix3<T> final = rot_to_world * rotation * rot_to_world.transpose();
            Eigen::Matrix3<T> world_axis = final * _frame.axis();
            Eigen::Matrix3<T> orth = Utils::GramSchmidtProcess<T, 3>(world_axis);
            // update world axis
            _frame.axis() = orth;
            Eigen::Vector3<T> world_axis_x = orth.col(0);
            Eigen::Vector3<T> world_axis_y = orth.col(1);
            Eigen::Vector3<T> world_axis_z = orth.col(2);
            // update local axis
            _frame.localAxis(Utils::AXIS_X) = mapFromWorldToParentVector(world_axis_x);
            _frame.localAxis(Utils::AXIS_Y) = mapFromWorldToParentVector(world_axis_y);
            _frame.localAxis(Utils::AXIS_Z) = mapFromWorldToParentVector(world_axis_z);
        }
        // update children
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            if (flags & Utils::UpdateSubTree)
                child->rotateInRefFrame(rotation, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void scaleInRefFrame(const Eigen::Vector3<T> &scale_factor, const Frame<T> &ref_frame = Frame<T>{},
                         int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            scaleInRefFrameImpl(scale_factor, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            local_origin = local_origin.cwiseProduct(scale_factor);
            Eigen::Vector3<T> world_origin = ref_frame.mapFromLocalToWorldPosition(local_origin);
            _frame.origin() = world_origin;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        // update children
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            if (flags & Utils::UpdateSubTree)
                child->scaleInRefFrame(scale_factor, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void homogeneousTransformInRefFrame(const Eigen::Matrix4<T> &trans, const Frame<T> &ref_frame = Frame<T>{},
                                        int flags = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (flags & UpdateObject)
            homogeneousTransformInRefFrameImpl(trans, ref_frame);
        // update frame
        if (flags & Utils::UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_frame.mapFromWorldToLocalPosition(_frame.origin());
            Eigen::Vector4<T> tmp_origin(0.0, 0.0, 0.0, 1.0);
            tmp_origin.template head<3>() = local_origin;
            tmp_origin = trans * tmp_origin;
            Eigen::Vector3<T> world_origin = ref_frame.mapFromLocalToWorldPosition(tmp_origin.template head<3>());
            _frame.origin() = world_origin;
            _frame.localOrigin() = mapFromWorldToParentPosition(_frame.origin());
        }
        if (flags & Utils::UpdateOrient) {
            Eigen::Matrix3<T> rot_to_world = ref_frame.getWorldRotation();
            Eigen::Matrix4<T> rot_to_world44 = Eigen::Matrix4<T>::Identity();
            rot_to_world44.block(0, 0, 3, 3) = rot_to_world;
            Eigen::Matrix4<T> final = rot_to_world44 * trans * rot_to_world44.transpose();
            Eigen::Vector3<T> world_axis_x = _frame.axis(Utils::AXIS_X);
            Eigen::Vector3<T> world_axis_y = _frame.axis(Utils::AXIS_Y);
            Eigen::Vector3<T> world_axis_z = _frame.axis(Utils::AXIS_Z);
            Eigen::Vector4<T> tmp_coord(world_axis_x.x(), world_axis_x.y(), world_axis_x.z(), 0.0);
            world_axis_x = (final * tmp_coord).template head<3>();
            tmp_coord = Eigen::Vector4<T>(world_axis_y.x(), world_axis_y.y(), world_axis_y.z(), 0.0);
            world_axis_y = (final * tmp_coord).template head<3>();
            tmp_coord = Eigen::Vector4<T>(world_axis_z.x(), world_axis_z.y(), world_axis_z.z(), 0.0);
            world_axis_z = (final * tmp_coord).template head<3>();
            Eigen::Matrix3<T> world_axis;
            world_axis.col(0) = world_axis_x;
            world_axis.col(1) = world_axis_y;
            world_axis.col(2) = world_axis_z;
            Eigen::Matrix3<T> orth = Utils::GramSchmidtProcess<T, 3>(world_axis);
            // update world axis
            _frame.axis() = orth;
            // update local axis
            _frame.localAxis(Utils::AXIS_X) = mapFromWorldToParentVector(world_axis_x);
            _frame.localAxis(Utils::AXIS_Y) = mapFromWorldToParentVector(world_axis_y);
            _frame.localAxis(Utils::AXIS_Z) = mapFromWorldToParentVector(world_axis_z);
        }
        // update children
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            if (flags & Utils::UpdateSubTree)
                child->homogeneousTransformInRefFrame(trans, ref_frame, flags);
            else
                child->updateFrameLocal();
        }
    }
    void updateFrameFromLocal() {
        if (MultiwayTree<Transform<T>>::_parent) {
            Frame<T> parent_frame = MultiwayTree<Transform<T>>::_parent->frame();
            _frame.origin() = parent_frame.mapFromLocalToWorldPosition(_frame.localOrigin());
            _frame.axis(AXIS_X) = parent_frame.mapFromLocalToWorldVector(_frame.localAxis(AXIS_X));
            _frame.axis(AXIS_Y) = parent_frame.mapFromLocalToWorldVector(_frame.localAxis(AXIS_Y));
            _frame.axis(AXIS_Z) = parent_frame.mapFromLocalToWorldVector(_frame.localAxis(AXIS_Z));
        } else {
            _frame.origin() = _frame.localOrigin();
            _frame.axis() = _frame.localAxis();
        }
        // update child frame
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            child->updateFrameFromLocal();
        }
    }
    void updateFrameFromGlobal() {
        if (MultiwayTree<Transform<T>>::_parent) {
            Frame<T> parent_frame = MultiwayTree<Transform<T>>::_parent->frame();
            _frame.localOrigin() = parent_frame.mapFromWorldToLocalPosition(_frame.origin());
            _frame.localAxis(AXIS_X) = parent_frame.mapFromWorldToLocalVector(_frame.axis(AXIS_X));
            _frame.localAxis(AXIS_Y) = parent_frame.mapFromWorldToLocalVector(_frame.axis(AXIS_Y));
            _frame.localAxis(AXIS_Z) = parent_frame.mapFromWorldToLocalVector(_frame.axis(AXIS_Z));
        } else {
            _frame.localOrigin() = _frame.origin();
            _frame.localAxis() = _frame.axis();
        }
        // update child frame
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            child->updateFrameFromGlobal();
        }
    }

protected:
    virtual void translateInRefFrameImpl(const Eigen::Vector3<T> &offset, const Frame<T> &ref_frame) {}
    virtual void scaleInRefFrameImpl(const Eigen::Vector3<T> &scale_factor, const Frame<T> &ref_frame) {}
    virtual void rotateInRefFrameImpl(const Eigen::Matrix3<T> &rotation, const Frame<T> &ref_frame) {}
    virtual void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4<T> &trans, const Utils::Frame<T> &ref_frame) {}
    void updateFrameLocal() {
        for (auto &child : MultiwayTree<Transform<T>>::_children) {
            child->frame().localOrigin() = _frame.mapFromWorldToLocalPosition(child->frame().origin());
            child->frame().localAxis(AXIS_X) = _frame.mapFromWorldToLocalVector(child->frame().axis(AXIS_X));
            child->frame().localAxis(AXIS_Y) = _frame.mapFromWorldToLocalVector(child->frame().axis(AXIS_Y));
            child->frame().localAxis(AXIS_Z) = _frame.mapFromWorldToLocalVector(child->frame().axis(AXIS_Z));
            // child->updateTransformNodeFromGlobal();
        }
    }
    Frame<T> _frame;
};

using Transformf = Transform<float>;
using Transformd = Transform<double>;

using Framef = Frame<float>;
using Framed = Frame<double>;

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
