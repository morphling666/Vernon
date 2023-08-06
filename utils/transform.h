#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "graph.h"
#include "reflection/reflection.h"

namespace Vernon {
namespace Utils {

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

// nodes transform influence world_pos and local_pos and local_axis and children's world_pos
struct Transform {
    Transform();
    void setLocalCoordinate(const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy);
    Eigen::Matrix3f getWorldRotation() const;
    Eigen::Matrix3f getLocalRotation() const;
    Eigen::Vector3f scale_vector;
    // world position of coordinator origin
    Eigen::Vector3f origin;
    // position of coordinator origin relevant to parent
    Eigen::Vector3f local_origin;
    // world coordinator direction
    Eigen::Vector3f axis_x;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3f local_axis_x;
    // world coordinator direction
    Eigen::Vector3f axis_y;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3f local_axis_y;
    // world coordinator direction
    Eigen::Vector3f axis_z;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3f local_axis_z;
};

enum TransformCoordinate { WorldCoordinate, ParentCoordinate, LocalCoordinate };

template <typename T> class TransformTreeSystem {
public:
    TransformTreeSystem() {}
    void updateNodeName(const std::string &from, const std::string &to) {
        tree_nodes[to] = tree_nodes[from];
        hierarchy.substituteNode(from, to);
        tree_nodes.erase(from);
    }
    void addNode(const std::shared_ptr<T> &node) {
        if (tree_nodes.find(node->name()) == tree_nodes.end()) {
            hierarchy.addNode(node->name());
            tree_nodes[node->name()] = node;
        }
    }
    void setParentChild(const std::shared_ptr<T> &parent, const std::shared_ptr<T> &child) {
        addNode(parent);
        addNode(child);
        hierarchy.addEdge(parent->name(), child->name());
    }
    void setLocalTransform(const std::string &name, const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy) {
        tree_nodes[name]->transform.local_origin = origin;
        Eigen::Matrix3f rotation = getRotation(rpy);
        tree_nodes[name]->transform.local_axis_x = rotation.col(0);
        tree_nodes[name]->transform.local_axis_y = rotation.col(1);
        tree_nodes[name]->transform.local_axis_z = rotation.col(2);
    }
    void setGlobalTransform(const std::string &name, const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy) {
        tree_nodes[name]->transform.origin = origin;
        Eigen::Matrix3f rotation = getRotation(rpy);
        tree_nodes[name]->transform.axis_x = rotation.col(0);
        tree_nodes[name]->transform.axis_y = rotation.col(1);
        tree_nodes[name]->transform.axis_z = rotation.col(2);
    }
    void updateTransformTreeFromLocal() {
        for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
            if (!it->second->in_degree) {
                tree_nodes[it->first]->transform.origin = tree_nodes[it->first]->transform.local_origin;
                tree_nodes[it->first]->transform.axis_x = tree_nodes[it->first]->transform.local_axis_x;
                tree_nodes[it->first]->transform.axis_y = tree_nodes[it->first]->transform.local_axis_y;
                tree_nodes[it->first]->transform.axis_z = tree_nodes[it->first]->transform.local_axis_z;
                updateTransformNodeFromLocal(it->first);
            }
        }
    }
    void updateTransformTreeFromGlobal() {
        for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
            if (!it->second->in_degree) {
                tree_nodes[it->first]->transform.local_origin = tree_nodes[it->first]->transform.origin;
                tree_nodes[it->first]->transform.local_axis_x = tree_nodes[it->first]->transform.axis_x;
                tree_nodes[it->first]->transform.local_axis_y = tree_nodes[it->first]->transform.axis_y;
                tree_nodes[it->first]->transform.local_axis_z = tree_nodes[it->first]->transform.axis_z;
                updateTransformNodeFromGlobal(it->first);
            }
        }
    }
    Eigen::Vector3f mapFromLocalToWorldPosition(const std::string &name, const Eigen::Vector3f &local_pos) {
        return tree_nodes[name]->transform.axis_x * local_pos(0) + tree_nodes[name]->transform.axis_y * local_pos(1) +
               tree_nodes[name]->transform.axis_z * local_pos(2);
    }
    Eigen::Vector3f mapFromLocalToWorldVector(const std::string &name, const Eigen::Vector3f &local_vec) {
        return tree_nodes[name]->transform.axis_x * local_vec(0) + tree_nodes[name]->transform.axis_y * local_vec(1) +
               tree_nodes[name]->transform.axis_z * local_vec(2);
    }
    Eigen::Vector3f mapFromWorldToLocalPosition(const std::string &name, const Eigen::Vector3f &world_pos) {
        return Eigen::Vector3f(tree_nodes[name]->transform.axis_x.dot(world_pos),
                               tree_nodes[name]->transform.axis_y.dot(world_pos),
                               tree_nodes[name]->transform.axis_z.dot(world_pos));
    }
    Eigen::Vector3f mapFromWorldToLocalVector(const std::string &name, const Eigen::Vector3f &world_vec) {
        return Eigen::Vector3f(tree_nodes[name]->transform.axis_x.dot(world_vec),
                               tree_nodes[name]->transform.axis_y.dot(world_vec),
                               tree_nodes[name]->transform.axis_z.dot(world_vec));
    }
    Transform &getTransform(const std::string &name, TransformCoordinate mode) { return tree_nodes[name]->transform; }
    void translate(const std::string &name, const Eigen::Vector3f &offset) {
        tree_nodes[name]->translate(offset);
        tree_nodes[name]->transfrom.origin += offset;
        updateTransformNodeFromGlobal(name);
    }
    void rotate(const std::string &name, float angle, const Eigen::Vector3f &axis) {
        tree_nodes[name]->rotate(angle, axis);
        Eigen::AngleAxisf rot(angle, axis);
        Eigen::Matrix3f current_rot;
        current_rot.block(0, 0, 3, 1) = tree_nodes[name]->transfrom.axis_x;
        current_rot.block(0, 1, 3, 1) = tree_nodes[name]->transfrom.axis_y;
        current_rot.block(0, 2, 3, 1) = tree_nodes[name]->transfrom.axis_z;
        current_rot = rot.toRotationMatrix() * current_rot;
        tree_nodes[name]->transfrom.axis_x = current_rot.col(0);
        tree_nodes[name]->transfrom.axis_y = current_rot.col(0);
        tree_nodes[name]->transfrom.axis_z = current_rot.col(0);
        if (hierarchy.pred(name).size()) {
            std::string parent_name = hierarchy.pred(name)[0]->identifier;
            tree_nodes[name]->transform.local_axis_x =
                mapFromWorldToLocalVector(parent_name, tree_nodes[name]->transform.axis_x);
            tree_nodes[name]->transform.local_axis_y =
                mapFromWorldToLocalVector(parent_name, tree_nodes[name]->transform.axis_y);
            tree_nodes[name]->transform.local_axis_z =
                mapFromWorldToLocalVector(parent_name, tree_nodes[name]->transform.axis_z);
        } else {
            tree_nodes[name]->transfrom.local_axis_x = tree_nodes[name]->transfrom.axis_x;
            tree_nodes[name]->transfrom.local_axis_y = tree_nodes[name]->transfrom.axis_y;
            tree_nodes[name]->transfrom.local_axis_z = tree_nodes[name]->transfrom.axis_z;
        }
        updateTransformNodeFromGlobal(name);
    }
    void scale(const std::string &name, const Eigen::Vector3f &scale_factor) {
        tree_nodes[name]->scale(scale_factor);
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node->identifier]->transform.local_orgin *= scale_factor;
            tree_nodes[node->identifier]->transform.origin =
                mapFromLocalToWorldPosition(name, tree_nodes[node->identifier]->transform.local_orgin);
            updateTransformNodeFromLocal(node->identifier);
        }
    }

protected:
    void updateTransformNodeFromLocal(const std::string &name) {
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node->identifier]->transform.origin =
                mapFromLocalToWorldPosition(name, tree_nodes[node->identifier]->transform.local_origin);
            tree_nodes[node->identifier]->transform.axis_x =
                mapFromLocalToWorldVector(name, tree_nodes[node->identifier]->transform.local_axis_x);
            tree_nodes[node->identifier]->transform.axis_y =
                mapFromLocalToWorldVector(name, tree_nodes[node->identifier]->transform.local_axis_y);
            tree_nodes[node->identifier]->transform.axis_z =
                mapFromLocalToWorldVector(name, tree_nodes[node->identifier]->transform.local_axis_z);
            updateTransformNodeFromLocal(node->identifier);
        }
    }
    void updateTransformNodeFromGlobal(const std::string &name) {
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node->identifier]->transform.local_origin =
                mapFromWorldToLocalPosition(name, tree_nodes[node->identifier]->transform.origin);
            tree_nodes[node->identifier]->transform.local_axis_x =
                mapFromWorldToLocalVector(name, tree_nodes[node->identifier]->transform.axis_x);
            tree_nodes[node->identifier]->transform.local_axis_y =
                mapFromWorldToLocalVector(name, tree_nodes[node->identifier]->transform.axis_y);
            tree_nodes[node->identifier]->transform.local_axis_z =
                mapFromWorldToLocalVector(name, tree_nodes[node->identifier]->transform.axis_z);
            updateTransformNodeFromGlobal(node->identifier);
        }
    }
    DirectedGraph<std::string> hierarchy;
    std::unordered_map<std::string, std::shared_ptr<T>> tree_nodes;
};

} // namespace Utils

CLASS_REFLECTION(Utils::Transform)
FIELD_BEGIN(Utils::Transform)
FIELD(origin, Utils::Transform, PROPERTY("Hint", "coordinator origin"), PROPERTY("Vectorf", 3))
FIELD(axis_x, Utils::Transform, PROPERTY("Hint", "coordinator axis-x"), PROPERTY("Vectorf", 3))
FIELD(axis_y, Utils::Transform, PROPERTY("Hint", "coordinator axis-y"), PROPERTY("Vectorf", 3))
FIELD(axis_z, Utils::Transform, PROPERTY("Hint", "coordinator axis-z"), PROPERTY("Vectorf", 3))
FIELD_END
CLASS_REFLECTION_END

} // namespace Vernon

#endif
