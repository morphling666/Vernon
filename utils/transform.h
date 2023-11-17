#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "graph.h"
#include "macro.h"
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

inline void GramSchmidtProcess(Eigen::Vector3f &a, Eigen::Vector3f &b, Eigen::Vector3f &c) {
    Eigen::Vector3f beta_0 = a.normalized();
    Eigen::Vector3f beta_1 = b - beta_0.dot(b) * beta_0;
    Eigen::Vector3f beta_2 = c - c.dot(beta_0) * beta_0 - c.dot(beta_1) * beta_1;
    a = beta_0.normalized();
    b = beta_1.normalized();
    c = beta_2.normalized();
}
// nodes transform influence world_pos and local_pos and local_axis and children's world_pos
struct Transform {
    Transform();
    Transform(const Eigen::Vector3f &o);
    Transform(const Eigen::Vector3f &o, const Eigen::Vector3f &x, const Eigen::Vector3f &y, const Eigen::Vector3f &z);
    void setLocalCoordinate(const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy);
    Eigen::Matrix3f getWorldRotation() const;
    Eigen::Matrix3f getLocalRotation() const;
    Eigen::Vector3f mapFromLocalToWorldPosition(const Eigen::Vector3f &local_pos) const {
        return origin + axis_x * local_pos(0) + axis_y * local_pos(1) + axis_z * local_pos(2);
    }
    Eigen::Vector3f mapFromLocalToWorldVector(const Eigen::Vector3f &local_vec) const {
        return axis_x * local_vec(0) + axis_y * local_vec(1) + axis_z * local_vec(2);
    }
    Eigen::Vector3f mapFromWorldToLocalPosition(const Eigen::Vector3f &world_pos) const {
        Eigen::Vector3f local_pos = world_pos - origin;
        return Eigen::Vector3f(axis_x.dot(local_pos), axis_y.dot(local_pos), axis_z.dot(local_pos));
    }
    Eigen::Vector3f mapFromWorldToLocalVector(const Eigen::Vector3f &world_vec) const {
        return Eigen::Vector3f(axis_x.dot(world_vec), axis_y.dot(world_vec), axis_z.dot(world_vec));
    }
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

std::ostream &operator<<(std::ostream &o, const Transform &trans);

enum TransformCoordinate { WorldCoordinate, CameraCoordinate, ParentCoordinate, LocalCoordinate };
enum CoordinateUpdateCMD { UpdateOrigin = 1, UpdateOrient = 2 };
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
    void deleteNode(const std::shared_ptr<T> &node) {
        if (tree_nodes.find(node->name()) != tree_nodes.end()) {
            hierarchy.deleteNode(node->name());
            tree_nodes.erase(node->name());
        }
    }
    std::shared_ptr<T> node(const std::string &name) {
        if (tree_nodes.find(name))
            return tree_nodes[name];
        else
            return nullptr;
    }
    std::shared_ptr<T> parentNode(const std::string &name) {
        if (!hierarchy.pred(name).size())
            return nullptr;
        return tree_nodes[hierarchy.pred(name).begin()->first];
    }
    void setParentChild(const std::shared_ptr<T> &parent, const std::shared_ptr<T> &child) {
        addNode(parent);
        addNode(child);
        hierarchy.addEdge(parent->name(), child->name());
    }
    void cancelParentChild(const std::shared_ptr<T> &parent, const std::shared_ptr<T> &child) {
        hierarchy.deleteEdge(parent->name(), child->name());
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
                std::cout << "root node name=" << it->first << ",origin=" << tree_nodes[it->first]->transform.origin
                          << ",axis_x=" << tree_nodes[it->first]->transform.axis_x
                          << ",axis_y=" << tree_nodes[it->first]->transform.axis_y
                          << ",axis_z=" << tree_nodes[it->first]->transform.axis_z << std::endl;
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
        return tree_nodes[name]->transform.mapFromLocalToWorldPosition(local_pos);
    }
    Eigen::Vector3f mapFromLocalToWorldVector(const std::string &name, const Eigen::Vector3f &local_vec) {
        return tree_nodes[name]->transform.mapFromLocalToWorldVector(local_vec);
    }
    Eigen::Vector3f mapFromWorldToLocalPosition(const std::string &name, const Eigen::Vector3f &world_pos) {
        return tree_nodes[name]->transform.mapFromWorldToLocalPosition(world_pos);
    }
    Eigen::Vector3f mapFromWorldToLocalVector(const std::string &name, const Eigen::Vector3f &world_vec) {
        return tree_nodes[name]->transform.mapFromWorldToLocalVector(world_vec);
    }
    void translate(const std::string &name, const Eigen::Vector3f &offset) {
        translate(name, offset, Utils::Transform());
    }
    void rotate(const std::string &name, float angle, const Eigen::Vector3f &axis) {
        rotate(name, Eigen::AngleAxisf(angle, axis.normalized()));
    }
    void rotate(const std::string &name, const Eigen::Matrix3f &rotation) {
        rotate(name, rotation, Utils::Transform());
    }
    void scale(const std::string &name, const Eigen::Vector3f &scale_factor) {
        scale(name, scale_factor, Utils::Transform());
    }
    void generalTransform(const std::string &name, const Eigen::Matrix4f &trans) {
        generalTransform(name, trans, Utils::Transform());
    }
    void translateWithRefCoord(const std::string &name, const Eigen::Vector3f &offset, const Transform &ref_coord,
                               int mask = UpdateOrigin | UpdateOrient) {
        tree_nodes[name]->translateWithRefCoord(offset, ref_coord);
        if (mask & UpdateOrigin) {
            Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
            local_origin += offset;
            Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            tree_nodes[name]->transform.origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
        }
        for (auto &node : hierarchy.succ(name)) {
            translateWithRefCoord(node.first, offset, ref_coord, mask);
        }
    }
    void rotateWithRefCoord(const std::string &name, float angle, const Eigen::Vector3f &axis,
                            const Transform &ref_coord, int mask = UpdateOrigin | UpdateOrient) {
        rotateWithRefCoord(name, Eigen::AngleAxisf(angle, axis.normalized()).toRotationMatrix(), ref_coord, mask);
    }
    void rotateWithRefCoord(const std::string &name, const Eigen::Matrix3f &rotation, const Transform &ref_coord,
                            int mask = UpdateOrigin | UpdateOrient) {
        tree_nodes[name]->rotateWithRefCoord(rotation, ref_coord);
        if (mask & UpdateOrigin) {
            Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
            local_origin = rotation * local_origin;
            Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            tree_nodes[name]->transform.origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
        }
        if (mask & UpdateOrient) {
            Eigen::Matrix3f rot_to_world = ref_coord.getWorldRotation();
            Eigen::Matrix3f final = rot_to_world * rotation * rot_to_world.transpose();
            Eigen::Vector3f world_axis_x = tree_nodes[name]->transform.axis_x;
            Eigen::Vector3f world_axis_y = tree_nodes[name]->transform.axis_y;
            Eigen::Vector3f world_axis_z = tree_nodes[name]->transform.axis_z;
            world_axis_x = final * world_axis_x;
            world_axis_y = final * world_axis_y;
            world_axis_z = final * world_axis_z;
            GramSchmidtProcess(world_axis_x, world_axis_y, world_axis_z);

            tree_nodes[name]->transform.axis_x = world_axis_x;
            tree_nodes[name]->transform.axis_y = world_axis_y;
            tree_nodes[name]->transform.axis_z = world_axis_z;

            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_axis_x = world_axis_x;
                tree_nodes[name]->transform.local_axis_y = world_axis_y;
                tree_nodes[name]->transform.local_axis_z = world_axis_z;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_axis_x = mapFromWorldToLocalVector(it->first, world_axis_x);
                tree_nodes[name]->transform.local_axis_y = mapFromWorldToLocalVector(it->first, world_axis_y);
                tree_nodes[name]->transform.local_axis_z = mapFromWorldToLocalVector(it->first, world_axis_z);
            }
        }
        for (auto &node : hierarchy.succ(name)) {
            rotateWithRefCoord(node.first, rotation, ref_coord, mask);
        }
    }
    void scaleWithRefCoord(const std::string &name, const Eigen::Vector3f &scale_vector, const Transform &ref_coord,
                           int mask = UpdateOrigin | UpdateOrient) {
        tree_nodes[name]->scaleWithRefCoord(scale_vector, ref_coord);
        if (mask & UpdateOrigin) {
            Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
            local_origin = local_origin.cwiseProduct(scale_vector);
            Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            tree_nodes[name]->transform.origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
        }
        for (auto &node : hierarchy.succ(name)) {
            scaleWithRefCoord(node.first, scale_vector, ref_coord, mask);
        }
    }
    void generalTransformWithRefCoord(const std::string &name, const Eigen::Matrix4f &trans, const Transform &ref_coord,
                                      int mask = UpdateOrigin | UpdateOrient) {
        tree_nodes[name]->generalTransformWithRefCoord(trans, ref_coord);
        if (mask & UpdateOrigin) {
            Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
            Eigen::Vector4f tmp_origin(0.0, 0.0, 0.0, 1.0);
            tmp_origin.head<3>() = local_origin;
            tmp_origin = trans * tmp_origin;
            Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(tmp_origin.head<3>());
            tree_nodes[name]->transform.origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
        }
        if (mask & UpdateOrient) {
            Eigen::Matrix3f rot_to_world = ref_coord.getWorldRotation();
            Eigen::Matrix4f rot_to_world44 = Eigen::Matrix4f::Identity();
            rot_to_world44.block(0, 0, 3, 3) = rot_to_world;
            Eigen::Matrix4f final = rot_to_world44 * trans * rot_to_world44.transpose();
            Eigen::Vector3f world_axis_x = tree_nodes[name]->transform.axis_x;
            Eigen::Vector3f world_axis_y = tree_nodes[name]->transform.axis_y;
            Eigen::Vector3f world_axis_z = tree_nodes[name]->transform.axis_z;
            Eigen::Vector4f tmp_coord = Eigen::Vector4f(world_axis_x.x(), world_axis_x.y(), world_axis_x.z(), 0.0);
            world_axis_x = (final * tmp_coord).head<3>();
            tmp_coord = Eigen::Vector4f(world_axis_y.x(), world_axis_y.y(), world_axis_y.z(), 0.0);
            world_axis_y = (final * tmp_coord).head<3>();
            tmp_coord = Eigen::Vector4f(world_axis_z.x(), world_axis_z.y(), world_axis_z.z(), 0.0);
            world_axis_z = (final * tmp_coord).head<3>();
            GramSchmidtProcess(world_axis_x, world_axis_y, world_axis_z);
            tree_nodes[name]->transform.axis_x = world_axis_x;
            tree_nodes[name]->transform.axis_y = world_axis_y;
            tree_nodes[name]->transform.axis_z = world_axis_z;

            if (!hierarchy.pred(name).size()) {
                tree_nodes[name]->transform.local_axis_x = world_axis_x;
                tree_nodes[name]->transform.local_axis_y = world_axis_y;
                tree_nodes[name]->transform.local_axis_z = world_axis_z;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name]->transform.local_axis_x = mapFromWorldToLocalVector(it->first, world_axis_x);
                tree_nodes[name]->transform.local_axis_y = mapFromWorldToLocalVector(it->first, world_axis_y);
                tree_nodes[name]->transform.local_axis_z = mapFromWorldToLocalVector(it->first, world_axis_z);
            }
        }
        for (auto &node : hierarchy.succ(name)) {
            generalTransformWithRefCoord(node.first, trans, ref_coord, mask);
        }
    }
    void printHierarchy() {
        for (auto &node : hierarchy.nodes())
            std::cout << "node: " << node.first << std::endl;
        hierarchy.printGraph();
    }

protected:
    void updateTransformNodeFromLocal(const std::string &name) {
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node.first]->transform.origin =
                mapFromLocalToWorldPosition(name, tree_nodes[node.first]->transform.local_origin);
            tree_nodes[node.first]->transform.axis_x =
                mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_x);
            tree_nodes[node.first]->transform.axis_y =
                mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_y);
            tree_nodes[node.first]->transform.axis_z =
                mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_z);
            std::cout << "node name=" << node.first << ",origin=" << tree_nodes[node.first]->transform.origin
                      << ",axis_x=" << tree_nodes[node.first]->transform.axis_x
                      << ",axis_y=" << tree_nodes[node.first]->transform.axis_y
                      << ",axis_z=" << tree_nodes[node.first]->transform.axis_z << std::endl;
            updateTransformNodeFromLocal(node.first);
        }
    }
    void updateTransformNodeFromGlobal(const std::string &name) {
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node.first]->transform.local_origin =
                mapFromWorldToLocalPosition(name, tree_nodes[node.first]->transform.origin);
            tree_nodes[node.first]->transform.local_axis_x =
                mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_x);
            tree_nodes[node.first]->transform.local_axis_y =
                mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_y);
            tree_nodes[node.first]->transform.local_axis_z =
                mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_z);
            updateTransformNodeFromGlobal(node.first);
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
