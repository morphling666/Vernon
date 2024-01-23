#ifndef TRANSFORM_H
#define TRANSFORM_H

#include "graph.h"
#include "macro.h"
#include "reflection/reflection.h"
#include "tree_system.h"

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

enum TransformCoordinate { WorldCoordinate, CameraCoordinate, ParentCoordinate, LocalCoordinate };

// nodes transform influence world_pos and local_pos and local_axis and children's world_pos
// struct Transform {
//     Transform();
//     Transform(const Eigen::Vector3f &o);
//     Transform(const Eigen::Vector3f &o, const Eigen::Vector3f &x, const Eigen::Vector3f &y, const Eigen::Vector3f
//     &z); void setLocalCoordinate(const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy); Eigen::Matrix3f
//     getWorldRotation() const; Eigen::Matrix3f getLocalRotation() const; Eigen::Vector3f
//     mapFromLocalToWorldPosition(const Eigen::Vector3f &local_pos) const {
//         return origin + axis_x * local_pos(0) + axis_y * local_pos(1) + axis_z * local_pos(2);
//     }
//     Eigen::Vector3f mapFromLocalToWorldVector(const Eigen::Vector3f &local_vec) const {
//         return axis_x * local_vec(0) + axis_y * local_vec(1) + axis_z * local_vec(2);
//     }
//     Eigen::Vector3f mapFromWorldToLocalPosition(const Eigen::Vector3f &world_pos) const {
//         Eigen::Vector3f local_pos = world_pos - origin;
//         return Eigen::Vector3f(axis_x.dot(local_pos), axis_y.dot(local_pos), axis_z.dot(local_pos));
//     }
//     Eigen::Vector3f mapFromWorldToLocalVector(const Eigen::Vector3f &world_vec) const {
//         return Eigen::Vector3f(axis_x.dot(world_vec), axis_y.dot(world_vec), axis_z.dot(world_vec));
//     }
//     // world position of coordinator origin
//     Eigen::Vector3f origin;
//     // position of coordinator origin relevant to parent
//     Eigen::Vector3f local_origin;
//     // world coordinator direction
//     Eigen::Vector3f axis_x;
//     // direction of coordinator origin relevant to parent
//     Eigen::Vector3f local_axis_x;
//     // world coordinator direction
//     Eigen::Vector3f axis_y;
//     // direction of coordinator origin relevant to parent
//     Eigen::Vector3f local_axis_y;
//     // world coordinator direction
//     Eigen::Vector3f axis_z;
//     // direction of coordinator origin relevant to parent
//     Eigen::Vector3f local_axis_z;
// };

// enum CoordinateUpdateCMD { UpdateOrigin = 1, UpdateOrient = 2 };
// template <typename T> class TransformTreeSystem {
// public:
//     TransformTreeSystem() {}
//     void updateNodeName(const std::string &from, const std::string &to) {
//         tree_nodes[to] = tree_nodes[from];
//         hierarchy.substituteNode(from, to);
//         tree_nodes.erase(from);
//     }
//     void addNode(const std::shared_ptr<T> &node) {
//         if (tree_nodes.find(node->name()) == tree_nodes.end()) {
//             hierarchy.addNode(node->name());
//             tree_nodes[node->name()] = node;
//         }
//     }
//     void deleteNode(const std::shared_ptr<T> &node) {
//         if (tree_nodes.find(node->name()) != tree_nodes.end()) {
//             hierarchy.deleteNode(node->name());
//             tree_nodes.erase(node->name());
//         }
//     }
//     std::shared_ptr<T> node(const std::string &name) {
//         if (tree_nodes.find(name))
//             return tree_nodes[name];
//         else
//             return nullptr;
//     }
//     std::shared_ptr<T> parentNode(const std::string &name) {
//         if (!hierarchy.pred(name).size())
//             return nullptr;
//         return tree_nodes[hierarchy.pred(name).begin()->first];
//     }
//     void setParentChild(const std::shared_ptr<T> &parent, const std::shared_ptr<T> &child) {
//         addNode(parent);
//         addNode(child);
//         hierarchy.addEdge(parent->name(), child->name());
//     }
//     void cancelParentChild(const std::shared_ptr<T> &parent, const std::shared_ptr<T> &child) {
//         hierarchy.deleteEdge(parent->name(), child->name());
//     }
//     void setLocalTransform(const std::string &name, const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy) {
//         tree_nodes[name]->transform.local_origin = origin;
//         Eigen::Matrix3f rotation = getRotation(rpy);
//         tree_nodes[name]->transform.local_axis_x = rotation.col(0);
//         tree_nodes[name]->transform.local_axis_y = rotation.col(1);
//         tree_nodes[name]->transform.local_axis_z = rotation.col(2);
//     }
//     void setGlobalTransform(const std::string &name, const Eigen::Vector3f &origin, const Eigen::Vector3f &rpy) {
//         tree_nodes[name]->transform.origin = origin;
//         Eigen::Matrix3f rotation = getRotation(rpy);
//         tree_nodes[name]->transform.axis_x = rotation.col(0);
//         tree_nodes[name]->transform.axis_y = rotation.col(1);
//         tree_nodes[name]->transform.axis_z = rotation.col(2);
//     }
//     void updateTransformTreeFromLocal() {
//         for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
//             if (!it->second->in_degree) {
//                 tree_nodes[it->first]->transform.origin = tree_nodes[it->first]->transform.local_origin;
//                 tree_nodes[it->first]->transform.axis_x = tree_nodes[it->first]->transform.local_axis_x;
//                 tree_nodes[it->first]->transform.axis_y = tree_nodes[it->first]->transform.local_axis_y;
//                 tree_nodes[it->first]->transform.axis_z = tree_nodes[it->first]->transform.local_axis_z;
//                 std::cout << "root node name=" << it->first << ",origin=" << tree_nodes[it->first]->transform.origin
//                           << ",axis_x=" << tree_nodes[it->first]->transform.axis_x
//                           << ",axis_y=" << tree_nodes[it->first]->transform.axis_y
//                           << ",axis_z=" << tree_nodes[it->first]->transform.axis_z << std::endl;
//                 updateTransformNodeFromLocal(it->first);
//             }
//         }
//     }
//     void updateTransformTreeFromGlobal() {
//         for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
//             if (!it->second->in_degree) {
//                 tree_nodes[it->first]->transform.local_origin = tree_nodes[it->first]->transform.origin;
//                 tree_nodes[it->first]->transform.local_axis_x = tree_nodes[it->first]->transform.axis_x;
//                 tree_nodes[it->first]->transform.local_axis_y = tree_nodes[it->first]->transform.axis_y;
//                 tree_nodes[it->first]->transform.local_axis_z = tree_nodes[it->first]->transform.axis_z;
//                 updateTransformNodeFromGlobal(it->first);
//             }
//         }
//     }
//     Eigen::Vector3f mapFromLocalToWorldPosition(const std::string &name, const Eigen::Vector3f &local_pos) {
//         return tree_nodes[name]->transform.mapFromLocalToWorldPosition(local_pos);
//     }
//     Eigen::Vector3f mapFromLocalToWorldVector(const std::string &name, const Eigen::Vector3f &local_vec) {
//         return tree_nodes[name]->transform.mapFromLocalToWorldVector(local_vec);
//     }
//     Eigen::Vector3f mapFromWorldToLocalPosition(const std::string &name, const Eigen::Vector3f &world_pos) {
//         return tree_nodes[name]->transform.mapFromWorldToLocalPosition(world_pos);
//     }
//     Eigen::Vector3f mapFromWorldToLocalVector(const std::string &name, const Eigen::Vector3f &world_vec) {
//         return tree_nodes[name]->transform.mapFromWorldToLocalVector(world_vec);
//     }
//     void translate(const std::string &name, const Eigen::Vector3f &offset) {
//         translate(name, offset, Utils::Transform());
//     }
//     void rotate(const std::string &name, float angle, const Eigen::Vector3f &axis) {
//         rotate(name, Eigen::AngleAxisf(angle, axis.normalized()));
//     }
//     void rotate(const std::string &name, const Eigen::Matrix3f &rotation) {
//         rotate(name, rotation, Utils::Transform());
//     }
//     void scale(const std::string &name, const Eigen::Vector3f &scale_factor) {
//         scale(name, scale_factor, Utils::Transform());
//     }
//     void generalTransform(const std::string &name, const Eigen::Matrix4f &trans) {
//         generalTransform(name, trans, Utils::Transform());
//     }
//     void translateWithRefCoord(const std::string &name, const Eigen::Vector3f &offset, const Transform &ref_coord,
//                                int mask = UpdateOrigin | UpdateOrient) {
//         tree_nodes[name]->translateWithRefCoord(offset, ref_coord);
//         if (mask & UpdateOrigin) {
//             Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
//             local_origin += offset;
//             Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
//             tree_nodes[name]->transform.origin = world_origin;
//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_origin = world_origin;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
//             }
//         }
//         for (auto &node : hierarchy.succ(name)) {
//             translateWithRefCoord(node.first, offset, ref_coord, mask);
//         }
//     }
//     void rotateWithRefCoord(const std::string &name, float angle, const Eigen::Vector3f &axis,
//                             const Transform &ref_coord, int mask = UpdateOrigin | UpdateOrient) {
//         rotateWithRefCoord(name, Eigen::AngleAxisf(angle, axis.normalized()).toRotationMatrix(), ref_coord, mask);
//     }
//     void rotateWithRefCoord(const std::string &name, const Eigen::Matrix3f &rotation, const Transform &ref_coord,
//                             int mask = UpdateOrigin | UpdateOrient) {
//         tree_nodes[name]->rotateWithRefCoord(rotation, ref_coord);
//         if (mask & UpdateOrigin) {
//             Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
//             local_origin = rotation * local_origin;
//             Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
//             tree_nodes[name]->transform.origin = world_origin;
//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_origin = world_origin;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
//             }
//         }
//         if (mask & UpdateOrient) {
//             Eigen::Matrix3f rot_to_world = ref_coord.getWorldRotation();
//             Eigen::Matrix3f final = rot_to_world * rotation * rot_to_world.transpose();
//             Eigen::Vector3f world_axis_x = tree_nodes[name]->transform.axis_x;
//             Eigen::Vector3f world_axis_y = tree_nodes[name]->transform.axis_y;
//             Eigen::Vector3f world_axis_z = tree_nodes[name]->transform.axis_z;
//             world_axis_x = final * world_axis_x;
//             world_axis_y = final * world_axis_y;
//             world_axis_z = final * world_axis_z;
//             GramSchmidtProcess(world_axis_x, world_axis_y, world_axis_z);

//             tree_nodes[name]->transform.axis_x = world_axis_x;
//             tree_nodes[name]->transform.axis_y = world_axis_y;
//             tree_nodes[name]->transform.axis_z = world_axis_z;

//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_axis_x = world_axis_x;
//                 tree_nodes[name]->transform.local_axis_y = world_axis_y;
//                 tree_nodes[name]->transform.local_axis_z = world_axis_z;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_axis_x = mapFromWorldToLocalVector(it->first, world_axis_x);
//                 tree_nodes[name]->transform.local_axis_y = mapFromWorldToLocalVector(it->first, world_axis_y);
//                 tree_nodes[name]->transform.local_axis_z = mapFromWorldToLocalVector(it->first, world_axis_z);
//             }
//         }
//         for (auto &node : hierarchy.succ(name)) {
//             rotateWithRefCoord(node.first, rotation, ref_coord, mask);
//         }
//     }
//     void scaleWithRefCoord(const std::string &name, const Eigen::Vector3f &scale_vector, const Transform &ref_coord,
//                            int mask = UpdateOrigin | UpdateOrient) {
//         tree_nodes[name]->scaleWithRefCoord(scale_vector, ref_coord);
//         if (mask & UpdateOrigin) {
//             Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
//             local_origin = local_origin.cwiseProduct(scale_vector);
//             Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
//             tree_nodes[name]->transform.origin = world_origin;
//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_origin = world_origin;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
//             }
//         }
//         for (auto &node : hierarchy.succ(name)) {
//             scaleWithRefCoord(node.first, scale_vector, ref_coord, mask);
//         }
//     }
//     void generalTransformWithRefCoord(const std::string &name, const Eigen::Matrix4f &trans, const Transform
//     &ref_coord,
//                                       int mask = UpdateOrigin | UpdateOrient) {
//         tree_nodes[name]->generalTransformWithRefCoord(trans, ref_coord);
//         if (mask & UpdateOrigin) {
//             Eigen::Vector3f local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name]->transform.origin);
//             Eigen::Vector4f tmp_origin(0.0, 0.0, 0.0, 1.0);
//             tmp_origin.head<3>() = local_origin;
//             tmp_origin = trans * tmp_origin;
//             Eigen::Vector3f world_origin = ref_coord.mapFromLocalToWorldPosition(tmp_origin.head<3>());
//             tree_nodes[name]->transform.origin = world_origin;
//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_origin = world_origin;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
//             }
//         }
//         if (mask & UpdateOrient) {
//             Eigen::Matrix3f rot_to_world = ref_coord.getWorldRotation();
//             Eigen::Matrix4f rot_to_world44 = Eigen::Matrix4f::Identity();
//             rot_to_world44.block(0, 0, 3, 3) = rot_to_world;
//             Eigen::Matrix4f final = rot_to_world44 * trans * rot_to_world44.transpose();
//             Eigen::Vector3f world_axis_x = tree_nodes[name]->transform.axis_x;
//             Eigen::Vector3f world_axis_y = tree_nodes[name]->transform.axis_y;
//             Eigen::Vector3f world_axis_z = tree_nodes[name]->transform.axis_z;
//             Eigen::Vector4f tmp_coord = Eigen::Vector4f(world_axis_x.x(), world_axis_x.y(), world_axis_x.z(), 0.0);
//             world_axis_x = (final * tmp_coord).head<3>();
//             tmp_coord = Eigen::Vector4f(world_axis_y.x(), world_axis_y.y(), world_axis_y.z(), 0.0);
//             world_axis_y = (final * tmp_coord).head<3>();
//             tmp_coord = Eigen::Vector4f(world_axis_z.x(), world_axis_z.y(), world_axis_z.z(), 0.0);
//             world_axis_z = (final * tmp_coord).head<3>();
//             GramSchmidtProcess(world_axis_x, world_axis_y, world_axis_z);
//             tree_nodes[name]->transform.axis_x = world_axis_x;
//             tree_nodes[name]->transform.axis_y = world_axis_y;
//             tree_nodes[name]->transform.axis_z = world_axis_z;

//             if (!hierarchy.pred(name).size()) {
//                 tree_nodes[name]->transform.local_axis_x = world_axis_x;
//                 tree_nodes[name]->transform.local_axis_y = world_axis_y;
//                 tree_nodes[name]->transform.local_axis_z = world_axis_z;
//             } else {
//                 auto it = hierarchy.pred(name).begin();
//                 tree_nodes[name]->transform.local_axis_x = mapFromWorldToLocalVector(it->first, world_axis_x);
//                 tree_nodes[name]->transform.local_axis_y = mapFromWorldToLocalVector(it->first, world_axis_y);
//                 tree_nodes[name]->transform.local_axis_z = mapFromWorldToLocalVector(it->first, world_axis_z);
//             }
//         }
//         for (auto &node : hierarchy.succ(name)) {
//             generalTransformWithRefCoord(node.first, trans, ref_coord, mask);
//         }
//     }
//     void printHierarchy() {
//         for (auto &node : hierarchy.nodes())
//             std::cout << "node: " << node.first << std::endl;
//         hierarchy.printGraph();
//     }

// protected:
//     void updateTransformNodeFromLocal(const std::string &name) {
//         for (auto &node : hierarchy.succ(name)) {
//             tree_nodes[node.first]->transform.origin =
//                 mapFromLocalToWorldPosition(name, tree_nodes[node.first]->transform.local_origin);
//             tree_nodes[node.first]->transform.axis_x =
//                 mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_x);
//             tree_nodes[node.first]->transform.axis_y =
//                 mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_y);
//             tree_nodes[node.first]->transform.axis_z =
//                 mapFromLocalToWorldVector(name, tree_nodes[node.first]->transform.local_axis_z);
//             std::cout << "node name=" << node.first << ",origin=" << tree_nodes[node.first]->transform.origin
//                       << ",axis_x=" << tree_nodes[node.first]->transform.axis_x
//                       << ",axis_y=" << tree_nodes[node.first]->transform.axis_y
//                       << ",axis_z=" << tree_nodes[node.first]->transform.axis_z << std::endl;
//             updateTransformNodeFromLocal(node.first);
//         }
//     }
//     void updateTransformNodeFromGlobal(const std::string &name) {
//         for (auto &node : hierarchy.succ(name)) {
//             tree_nodes[node.first]->transform.local_origin =
//                 mapFromWorldToLocalPosition(name, tree_nodes[node.first]->transform.origin);
//             tree_nodes[node.first]->transform.local_axis_x =
//                 mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_x);
//             tree_nodes[node.first]->transform.local_axis_y =
//                 mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_y);
//             tree_nodes[node.first]->transform.local_axis_z =
//                 mapFromWorldToLocalVector(name, tree_nodes[node.first]->transform.axis_z);
//             updateTransformNodeFromGlobal(node.first);
//         }
//     }
//     DirectedGraph<std::string> hierarchy;
//     std::unordered_map<std::string, std::shared_ptr<T>> tree_nodes;
// };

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
    return std::move(q);
}

enum AxisIndex { AXIS_X = 0, AXIS_Y = 1, AXIS_Z = 2 };
enum CoordinateUpdateCMD { UpdateOrigin = 1, UpdateOrient = 2, UpdateObject = 4, UpdateSubTree = 8 };

template <typename T> class TransformTree;

template <typename T> class Transform {
public:
    Transform() : _tree(nullptr) {
        _origin.setZero();
        local_origin.setZero();
        _axis << 1, 0, 0, 0, 1, 0, 0, 0, 1;
        local_axis = _axis;
        translate_with_refcoord = [](const Eigen::Vector3<T> &offset, const Transform<T> &ref_coord, int mask) {};
        rotate_with_refcoord = [](const Eigen::Matrix3<T> &rotation, const Transform<T> &ref_coord, int mask) {};
        scale_with_refcoord = [](const Eigen::Vector3<T> &scale, const Transform<T> &ref_coord, int mask) {};
        general_transform_with_refcoord = [](const Eigen::Matrix4<T> &, const Transform<T> &ref_coord, int mask) {};
    }
    Transform(const Eigen::Vector3<T> &o, const Eigen::Matrix3<T> &axis_matrix)
        : _origin(o), local_origin(o), _axis(axis_matrix), local_axis(axis_matrix), _tree(nullptr) {
        translate_with_refcoord = [](const Eigen::Vector3<T> &offset, const Transform<T> &ref_coord, int mask) {};
        rotate_with_refcoord = [](const Eigen::Matrix3<T> &rotation, const Transform<T> &ref_coord, int mask) {};
        scale_with_refcoord = [](const Eigen::Vector3<T> &scale, const Transform<T> &ref_coord, int mask) {};
        general_transform_with_refcoord = [](const Eigen::Matrix4<T> &, const Transform<T> &ref_coord, int mask) {};
    }
    Transform(const Eigen::Vector3<T> &o, const Eigen::Vector3<T> &x, const Eigen::Vector3<T> &y,
              const Eigen::Vector3<T> &z)
        : _origin(o), local_origin(o), _tree(nullptr) {
        _axis.block(0, 0, 3, 1) = x;
        _axis.block(0, 1, 3, 1) = y;
        _axis.block(0, 2, 3, 1) = y;
        local_axis = _axis;
        translate_with_refcoord = [](const Eigen::Vector3<T> &offset, const Transform<T> &ref_coord, int mask) {};
        rotate_with_refcoord = [](const Eigen::Matrix3<T> &rotation, const Transform<T> &ref_coord, int mask) {};
        scale_with_refcoord = [](const Eigen::Vector3<T> &scale, const Transform<T> &ref_coord, int mask) {};
        general_transform_with_refcoord = [](const Eigen::Matrix4<T> &, const Transform<T> &ref_coord, int mask) {};
    }
    void attachTransformTree(TransformTree<T> *tree) { _tree = tree; }
    TransformTree<T> *tree() const { return _tree; }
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
    void translateWithRefCoord(const Eigen::Vector3<T> &offset, const Transform<T> &ref_coord = Transform<T>{},
                               int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (_tree) {
            _tree->translateWithRefCoord(this, offset, ref_coord, mask);
        } else {
            translate_with_refcoord(offset, ref_coord, mask);
        }
    }
    void rotateWithRefCoord(T angle, const Eigen::Vector3<T> &axis, const Transform<T> &ref_coord = Transform<T>{},
                            int mask = Utils::UpdateOrigin | Utils::UpdateOrient | Utils::UpdateObject |
                                       Utils::UpdateSubTree) {
        rotateWithRefCoord(Eigen::AngleAxis<T>(angle, axis.normalized()).toRotationMatrix(), ref_coord, mask);
    }
    void rotateWithRefCoord(const Eigen::Matrix3<T> &rotation, const Transform<T> &ref_coord = Transform<T>{},
                            int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (_tree) {
            _tree->rotateWithRefCoord(this, rotation, ref_coord, mask);
        } else {
            rotate_with_refcoord(rotation, ref_coord, mask);
        }
    }
    void scaleWithRefCoord(const Eigen::Vector3<T> &scale_factor, const Transform<T> &ref_coord = Transform<T>{},
                           int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (_tree) {
            _tree->scaleWithRefCoord(this, scale_factor, ref_coord, mask);
        } else {
            scale_with_refcoord(scale_factor, ref_coord, mask);
        }
    }
    void generalTransformWithRefCoord(const Eigen::Matrix4<T> &trans, const Transform<T> &ref_coord = Transform<T>{},
                                      int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (_tree) {
            _tree->generalTransformWithRefCoord(this, trans, ref_coord, mask);
        } else {
            general_transform_with_refcoord(trans, ref_coord, mask);
        }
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

    std::function<void(const Eigen::Vector3<T> &, const Transform<T> &, int)> translate_with_refcoord;
    std::function<void(const Eigen::Matrix3<T> &, const Transform<T> &, int)> rotate_with_refcoord;
    std::function<void(const Eigen::Vector3<T> &, const Transform<T> &, int)> scale_with_refcoord;
    std::function<void(const Eigen::Matrix4<T> &, const Transform<T> &, int)> general_transform_with_refcoord;

protected:
    Eigen::Vector3<T> _origin;
    Eigen::Vector3<T> local_origin;
    Eigen::Matrix3<T> _axis;
    Eigen::Matrix3<T> local_axis;
    TransformTree<T> *_tree;
};

template <typename T> std::ostream &operator<<(std::ostream &o, const Transform<T> &transform) {
    o << "origin:\n" << transform.origin() << "\n";
    o << "axis_x:\n" << transform.axis(AXIS_X) << "\n";
    o << "axis_y:\n" << transform.axis(AXIS_Y) << "\n";
    o << "axis_z:\n" << transform.axis(AXIS_Z) << "\n";
    o << "local origin:\n" << transform.localOrigin() << "\n";
    o << "local axis_x:\n" << transform.localAxis(AXIS_X) << "\n";
    o << "local axis_y:\n" << transform.localAxis(AXIS_Y) << "\n";
    o << "local axis_z:\n" << transform.localAxis(AXIS_Z) << "\n";
    return o;
}

template <typename T> class TransformTree : public TreeSystem<Transform<T>> {
public:
    TransformTree() {}
    Eigen::Vector3<T> mapFromLocalToWorldPosition(int node_id, const Eigen::Vector3<T> &local_pos) {
        // if no parent node, local pos is same as world pos
        if (node_id == -1)
            return local_pos;
        return TreeSystem<Transform<T>>::id_to_node[node_id]->mapFromLocalToWorldPosition(local_pos);
    }
    Eigen::Vector3<T> mapFromLocalToWorldVector(int node_id, const Eigen::Vector3<T> &local_vec) {
        // if no parent node, local vector is same as world vector
        if (node_id == -1)
            return local_vec;
        return TreeSystem<Transform<T>>::id_to_node[node_id]->mapFromLocalToWorldVector(local_vec);
    }
    Eigen::Vector3<T> mapFromWorldToLocalPosition(int node_id, const Eigen::Vector3<T> &world_pos) {
        // if no parent node, world pos is same as local pos
        if (node_id == -1)
            return world_pos;
        return TreeSystem<Transform<T>>::id_to_node[node_id]->mapFromWorldToLocalPosition(world_pos);
    }
    Eigen::Vector3<T> mapFromWorldToLocalVector(int node_id, const Eigen::Vector3<T> &world_vec) {
        // if no parent node, world vector is same as local vector
        if (node_id == -1)
            return world_vec;
        return TreeSystem<Transform<T>>::id_to_node[node_id]->mapFromWorldToLocalVector(world_vec);
    }
    void updateTransformTreeFromLocal() {
        for (auto &node_id : TreeSystem<Transform<T>>::_children[-1]) {
            TreeSystem<Transform<T>>::id_to_node[node_id]->origin() =
                TreeSystem<Transform<T>>::id_to_node[node_id]->localOrigin();
            TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_X) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_X);
            TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Y) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_Y);
            TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Z) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_Z);
            std::cout << "root node name=" << node_id
                      << ",origin=" << TreeSystem<Transform<T>>::id_to_node[node_id]->origin()
                      << ",axis_x=" << TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_X)
                      << ",axis_y=" << TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Y)
                      << ",axis_z=" << TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Z) << std::endl;
            updateTransformNodeFromLocal(node_id);
        }
    }
    void updateTransformTreeFromGlobal() {
        for (auto &node_id : TreeSystem<Transform<T>>::_children[-1]) {
            TreeSystem<Transform<T>>::id_to_node[node_id]->localOrigin() =
                TreeSystem<Transform<T>>::id_to_node[node_id]->origin();
            TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_X) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_X);
            TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_Y) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Y);
            TreeSystem<Transform<T>>::id_to_node[node_id]->localAxis(AXIS_Z) =
                TreeSystem<Transform<T>>::id_to_node[node_id]->axis(AXIS_Z);
            updateTransformNodeFromGlobal(node_id);
        }
    }
    void translateWithRefCoord(int node_id, const Eigen::Vector3<T> &offset,
                               const Transform<T> &ref_coord = Transform<T>{},
                               int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        translateWithRefCoord(TreeSystem<Transform<T>>::id_to_node[node_id], offset, ref_coord, mask);
    }
    void translateWithRefCoord(Transform<T> *data, const Eigen::Vector3<T> &offset,
                               const Transform<T> &ref_coord = Transform<T>{},
                               int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (mask & UpdateObject)
            data->translate_with_refcoord(offset, ref_coord, mask);
        int node_id = TreeSystem<Transform<T>>::node_to_id[data];
        int parent_id = TreeSystem<Transform<T>>::_parent[node_id];
        if (mask & UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_coord.mapFromWorldToLocalPosition(data->origin());
            local_origin += offset;
            Eigen::Vector3<T> world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            data->origin() = world_origin;
            data->localOrigin() = mapFromWorldToLocalPosition(parent_id, world_origin);
        }
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            if (mask & UpdateSubTree)
                translateWithRefCoord(node, offset, ref_coord, mask);
            else {
                updateTransformNodeFromGlobal(node);
            }
        }
    }
    void rotateWithRefCoord(int node_id, const Eigen::Matrix3<T> &rotation,
                            const Transform<T> &ref_coord = Transform<T>{},
                            int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        rotateWithRefCoord(TreeSystem<Transform<T>>::id_to_node[node_id], rotation, ref_coord, mask);
    }
    void rotateWithRefCoord(Transform<T> *data, const Eigen::Matrix3<T> &rotation,
                            const Transform<T> &ref_coord = Transform<T>{},
                            int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (mask & UpdateObject)
            data->rotate_with_refcoord(rotation, ref_coord, mask);
        int node_id = TreeSystem<Transform<T>>::node_to_id[data];
        int parent_id = TreeSystem<Transform<T>>::_parent[node_id];
        if (mask & UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_coord.mapFromWorldToLocalPosition(data->origin());
            local_origin = rotation * local_origin;
            Eigen::Vector3<T> world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            data->origin() = world_origin;
            data->localOrigin() = mapFromWorldToLocalPosition(parent_id, world_origin);
        }
        if (mask & UpdateOrient) {
            Eigen::Matrix3<T> rot_to_world = ref_coord.getWorldRotation();
            Eigen::Matrix3<T> final = rot_to_world * rotation * rot_to_world.transpose();
            Eigen::Matrix3<T> world_axis = final * data->axis();
            Eigen::Matrix3<T> orth = GramSchmidtProcess(world_axis);
            // update world axis
            data->axis() = orth;
            Eigen::Vector3<T> world_axis_x = orth.col(0);
            Eigen::Vector3<T> world_axis_y = orth.col(1);
            Eigen::Vector3<T> world_axis_z = orth.col(2);
            // update local axis
            data->localAxis(AXIS_X) = mapFromWorldToLocalVector(parent_id, world_axis_x);
            data->localAxis(AXIS_Y) = mapFromWorldToLocalVector(parent_id, world_axis_y);
            data->localAxis(AXIS_Z) = mapFromWorldToLocalVector(parent_id, world_axis_z);
        }
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            if (mask & UpdateSubTree)
                rotateWithRefCoord(node, rotation, ref_coord, mask);
            else
                updateTransformNodeFromGlobal(node);
        }
    }
    inline void scaleWithRefCoord(int node_id, const Eigen::Vector3<T> &scale_vector,
                                  const Transform<T> &ref_coord = Transform<T>{},
                                  int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        scaleWithRefCoord(TreeSystem<Transform<T>>::id_to_node[node_id], scale_vector, ref_coord, mask);
    }
    void scaleWithRefCoord(Transform<T> *data, const Eigen::Vector3<T> &scale_vector,
                           const Transform<T> &ref_coord = Transform<T>{},
                           int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (mask & UpdateObject)
            data->scale_with_refcoord(scale_vector, ref_coord, mask);
        int node_id = TreeSystem<Transform<T>>::node_to_id[data];
        int parent_id = TreeSystem<Transform<T>>::_parent[node_id];
        if (mask & UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_coord.mapFromWorldToLocalPosition(data->origin());
            local_origin = local_origin.cwiseProduct(scale_vector);
            Eigen::Vector3<T> world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            data->origin() = world_origin;
            data->localOrigin() = mapFromWorldToLocalPosition(parent_id, world_origin);
        }
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            if (mask & UpdateSubTree)
                scaleWithRefCoord(node, scale_vector, ref_coord, mask);
            else
                updateTransformNodeFromGlobal(node);
        }
    }
    void generalTransformWithRefCoord(int node_id, const Eigen::Matrix4<T> &trans,
                                      const Transform<T> &ref_coord = Transform<T>{},
                                      int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        generalTransformWithRefCoord(TreeSystem<Transform<T>>::id_to_node[node_id], trans, ref_coord, mask);
    }
    void generalTransformWithRefCoord(Transform<T> *data, const Eigen::Matrix4<T> &trans,
                                      const Transform<T> &ref_coord = Transform<T>{},
                                      int mask = UpdateOrigin | UpdateOrient | UpdateObject | UpdateSubTree) {
        if (mask & UpdateObject)
            data->general_transform_with_refcoord(trans, ref_coord, mask);
        int node_id = TreeSystem<Transform<T>>::node_to_id[data];
        int parent_id = TreeSystem<Transform<T>>::_parent[node_id];
        if (mask & UpdateOrigin) {
            Eigen::Vector3<T> local_origin = ref_coord.mapFromWorldToLocalPosition(data->origin());
            Eigen::Vector4<T> tmp_origin(0.0, 0.0, 0.0, 1.0);
            tmp_origin.template head<3>() = local_origin;
            tmp_origin = trans * tmp_origin;
            Eigen::Vector3<T> world_origin = ref_coord.mapFromLocalToWorldPosition(tmp_origin.template head<3>());
            data->origin() = world_origin;
            data->localOrigin() = mapFromWorldToLocalPosition(parent_id, world_origin);
        }
        if (mask & UpdateOrient) {
            Eigen::Matrix3<T> rot_to_world = ref_coord.getWorldRotation();
            Eigen::Matrix4<T> rot_to_world44 = Eigen::Matrix4<T>::Identity();
            rot_to_world44.block(0, 0, 3, 3) = rot_to_world;
            Eigen::Matrix4<T> final = rot_to_world44 * trans * rot_to_world44.transpose();
            Eigen::Vector3<T> world_axis_x = data->axis(AXIS_X);
            Eigen::Vector3<T> world_axis_y = data->axis(AXIS_Y);
            Eigen::Vector3<T> world_axis_z = data->axis(AXIS_Z);
            Eigen::Vector4<T> tmp_coord = Eigen::Vector4<T>(world_axis_x.x(), world_axis_x.y(), world_axis_x.z(), 0.0);
            world_axis_x = (final * tmp_coord).template head<3>();
            tmp_coord = Eigen::Vector4<T>(world_axis_y.x(), world_axis_y.y(), world_axis_y.z(), 0.0);
            world_axis_y = (final * tmp_coord).template head<3>();
            tmp_coord = Eigen::Vector4<T>(world_axis_z.x(), world_axis_z.y(), world_axis_z.z(), 0.0);
            world_axis_z = (final * tmp_coord).template head<3>();
            Eigen::Matrix3<T> world_axis;
            world_axis.col(0) = world_axis_x;
            world_axis.col(1) = world_axis_y;
            world_axis.col(2) = world_axis_z;
            Eigen::Matrix3<T> orth = GramSchmidtProcess(world_axis);
            world_axis_x = orth.col(0);
            world_axis_y = orth.col(1);
            world_axis_z = orth.col(2);
            data->axis(AXIS_X) = world_axis_x;
            data->axis(AXIS_Y) = world_axis_y;
            data->axis(AXIS_Z) = world_axis_z;

            data->localAxis(AXIS_X) = mapFromWorldToLocalVector(parent_id, world_axis_x);
            data->localAxis(AXIS_Y) = mapFromWorldToLocalVector(parent_id, world_axis_y);
            data->localAxis(AXIS_Z) = mapFromWorldToLocalVector(parent_id, world_axis_z);
        }
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            if (mask & UpdateSubTree)
                generalTransformWithRefCoord(node, trans, ref_coord, mask);
            else
                updateTransformNodeFromGlobal(node);
        }
    }

protected:
    void updateTransformNodeFromLocal(int node_id) {
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            TreeSystem<Transform<T>>::id_to_node[node]->origin() =
                mapFromLocalToWorldPosition(node_id, TreeSystem<Transform<T>>::id_to_node[node]->localOrigin());
            TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_X) =
                mapFromLocalToWorldVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_X));
            TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Y) =
                mapFromLocalToWorldVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_Y));
            TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Y) =
                mapFromLocalToWorldVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_Z));
            std::cout << "node =" << node << ",origin=" << TreeSystem<Transform<T>>::id_to_node[node]->origin()
                      << ",axis_x=" << TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_X)
                      << ",axis_y=" << TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Y)
                      << ",axis_z=" << TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Z) << std::endl;
            updateTransformNodeFromLocal(node);
        }
    }
    void updateTransformNodeFromGlobal(int node_id) {
        for (auto &node : TreeSystem<Transform<T>>::_children[node_id]) {
            TreeSystem<Transform<T>>::id_to_node[node]->localOrigin() =
                mapFromWorldToLocalPosition(node_id, TreeSystem<Transform<T>>::id_to_node[node]->origin());
            TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_X) =
                mapFromWorldToLocalVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_X));
            TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_Y) =
                mapFromWorldToLocalVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Y));
            TreeSystem<Transform<T>>::id_to_node[node]->localAxis(AXIS_Z) =
                mapFromWorldToLocalVector(node_id, TreeSystem<Transform<T>>::id_to_node[node]->axis(AXIS_Z));
            updateTransformNodeFromGlobal(node);
        }
    }
};

using Transformf = Transform<float>;
using Transformd = Transform<double>;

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
