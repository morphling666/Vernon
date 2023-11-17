#ifndef SYMBOLIC_H
#define SYMBOLIC_H

#include "base_function.h"
#include "utils/graph.h"
#include <eigen3/Eigen/Eigen>

namespace Eigen {

typedef Matrix3<Vernon::Symbolic::Expression> Matrix3e;
typedef Matrix3<Vernon::Symbolic::Symbol> Matrix3s;
typedef Matrix4<Vernon::Symbolic::Expression> Matrix4e;
typedef Matrix4<Vernon::Symbolic::Symbol> Matrix4s;
typedef MatrixX<Vernon::Symbolic::Expression> MatrixXe;
typedef MatrixX<Vernon::Symbolic::Symbol> MatrixXs;

typedef Vector3<Vernon::Symbolic::Expression> Vector3e;
typedef Vector3<Vernon::Symbolic::Symbol> Vector3s;
typedef Vector4<Vernon::Symbolic::Expression> Vector4e;
typedef Vector4<Vernon::Symbolic::Symbol> Vector4s;
typedef VectorX<Vernon::Symbolic::Expression> VectorXe;
typedef VectorX<Vernon::Symbolic::Symbol> VectorXs;

typedef AngleAxis<Vernon::Symbolic::Expression> AngleAxise;

// permits to get the epsilon, dummy_precision, lowest, highest functions
template <> struct NumTraits<Vernon::Symbolic::Expression> : GenericNumTraits<Vernon::Symbolic::Expression> {
    typedef Vernon::Symbolic::Expression Real;
    typedef Vernon::Symbolic::Expression NonInteger;
    typedef Vernon::Symbolic::Expression Nested;
    static inline Real epsilon() { return 0; }
    static inline Real dummy_precision() { return 0; }
    static inline int digits10() { return 0; }
    enum {
        IsComplex = 0,
        IsInteger = 0,
        IsSigned = 1,
        RequireInitialization = 1,
        ReadCost = 1,
        AddCost = 3,
        MulCost = 3
    };
};

} // namespace Eigen
namespace Vernon {
namespace Symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col);

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row);

template <int Rows> Eigen::Vector<Vernon::Symbolic::Symbol, Rows> makeVectorSymbol(const std::string &name) {
    Eigen::Vector<Vernon::Symbolic::Symbol, Rows> vector;
    for (int i = 0; i < Rows; ++i) {
        vector(i) = Symbol(name + "_" + std::to_string(i));
    }
    return vector;
}

template <int Rows, int Cols>
Eigen::Matrix<Vernon::Symbolic::Symbol, Rows, Cols> makeMatrixSymbol(const std::string &name) {
    Eigen::Matrix<Vernon::Symbolic::Symbol, Rows, Cols> matrix;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            matrix(i, j) = Symbol(name + "_" + std::to_string(i) + "_" + std::to_string(j));
        }
    }
    return matrix;
}

void addDepend(Eigen::VectorXs &syms, const Symbol &s);

template <typename T> Eigen::MatrixXe diff(const Eigen::MatrixX<T> &sym, const Symbol &s) {
    Eigen::MatrixXe e(sym.rows(), sym.cols());
    for (int i = 0; i < sym.rows(); ++i) {
        for (int j = 0; j < sym.cols(); ++j) {
            e(i, j) = sym(i, j).diff(s).simplify();
        }
    }
    return e;
}

Eigen::MatrixXe diff(const Eigen::VectorXe &expr, const Eigen::VectorXs &s);

Eigen::MatrixXe simplify(const Eigen::MatrixXe &expr);

template <int Rows, int Cols>
Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols>
simplify(const Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> &expr) {
    Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> e;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            e(i, j) = expr(i, j).simplify();
        }
    }
    return e;
}

template <int Rows, int Cols>
std::ostream &operator<<(std::ostream &o, const Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> &expr) {
    for (int i = 0; i < Rows; ++i) {
        o << "[ ";
        for (int j = 0; j < Cols; ++j) {
            o << expr(i, j) << " ";
        }
        o << "]\n";
    }
    return o;
}

std::ostream &operator<<(std::ostream &o, const Eigen::MatrixXe &expr);

template <typename T> struct Transform {
    Transform()
        : origin(Eigen::Vector3<T>::Zero()), local_origin(Eigen::Vector3<T>::Zero()),
          axis_x(Eigen::Vector3<T>(1.0, 0.0, 0.0)), local_axis_x(axis_x), axis_y(Eigen::Vector3<T>(0.0, 1.0, 0.0)),
          local_axis_y(axis_y), axis_z(Eigen::Vector3<T>(0.0, 0.0, 1.0)), local_axis_z(axis_z) {}
    Transform(const Eigen::Vector3<T> &o)
        : origin(o), local_origin(o), axis_x(Eigen::Vector3<T>(1.0, 0.0, 0.0)), local_axis_x(axis_x),
          axis_y(Eigen::Vector3<T>(0.0, 1.0, 0.0)), local_axis_y(axis_y), axis_z(Eigen::Vector3<T>(0.0, 0.0, 1.0)),
          local_axis_z(axis_z) {}
    Transform(const Eigen::Vector3<T> &o, const Eigen::Vector3<T> &x, const Eigen::Vector3<T> &y,
              const Eigen::Vector3<T> &z)
        : origin(o), local_origin(o), axis_x(x), local_axis_x(x), axis_y(y), local_axis_y(y), axis_z(z),
          local_axis_z(z) {}
    template <typename OtherType> void convertFrom(const Transform<OtherType> &transform) {
        origin = transform.origin;
        axis_x = transform.axis_x;
        axis_y = transform.axis_y;
        axis_z = transform.axis_z;
        local_axis_x = transform.local_axis_x;
        local_axis_y = transform.local_axis_y;
        local_axis_z = transform.local_axis_z;
    }
    void setLocalCoordinate(const Eigen::Vector3<T> &origin, const Eigen::Vector3<T> &rpy) {
        local_origin = origin;
        Eigen::Matrix3<T> rotation = getRotation(rpy);
        local_axis_x = rotation.col(0);
        local_axis_y = rotation.col(1);
        local_axis_z = rotation.col(2);
    }
    Eigen::Matrix3<T> getWorldRotation() const {
        Eigen::Matrix3<T> rotation;
        rotation.block(0, 0, 3, 1) = axis_x;
        rotation.block(0, 1, 3, 1) = axis_y;
        rotation.block(0, 2, 3, 1) = axis_z;
        return rotation;
    }
    Eigen::Matrix3<T> getLocalRotation() const {
        Eigen::Matrix3<T> rotation;
        rotation.block(0, 0, 3, 1) = local_axis_x;
        rotation.block(0, 1, 3, 1) = local_axis_y;
        rotation.block(0, 2, 3, 1) = local_axis_z;
        return rotation;
    }
    Eigen::Vector3<T> mapFromLocalToWorldPosition(const Eigen::Vector3<T> &local_pos) const {
        return origin + axis_x * local_pos(0) + axis_y * local_pos(1) + axis_z * local_pos(2);
    }
    Eigen::Vector3<T> mapFromLocalToWorldVector(const Eigen::Vector3<T> &local_vec) const {
        return axis_x * local_vec(0) + axis_y * local_vec(1) + axis_z * local_vec(2);
    }
    Eigen::Vector3<T> mapFromWorldToLocalPosition(const Eigen::Vector3<T> &world_pos) const {
        Eigen::Vector3<T> local_pos = world_pos - origin;
        return Eigen::Vector3<T>(axis_x.dot(local_pos), axis_y.dot(local_pos), axis_z.dot(local_pos));
    }
    Eigen::Vector3<T> mapFromWorldToLocalVector(const Eigen::Vector3<T> &world_vec) const {
        return Eigen::Vector3<T>(axis_x.dot(world_vec), axis_y.dot(world_vec), axis_z.dot(world_vec));
    }
    friend std::ostream &operator<<(std::ostream &s, const Transform<T> &transform) {
        s << "world origin: " << transform.origin;
        s << "world axis x: " << transform.axis_x;
        s << "world axis y: " << transform.axis_y;
        s << "world axis z: " << transform.axis_z;
        s << "local origin: " << transform.local_origin;
        s << "local axis x: " << transform.local_axis_x;
        s << "local axis y: " << transform.local_axis_y;
        s << "local axis z: " << transform.local_axis_z;
        return s;
    }
    // world position of coordinator origin
    Eigen::Vector3<T> origin;
    // position of coordinator origin relevant to parent
    Eigen::Vector3<T> local_origin;
    // world coordinator direction
    Eigen::Vector3<T> axis_x;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3<T> local_axis_x;
    // world coordinator direction
    Eigen::Vector3<T> axis_y;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3<T> local_axis_y;
    // world coordinator direction
    Eigen::Vector3<T> axis_z;
    // direction of coordinator origin relevant to parent
    Eigen::Vector3<T> local_axis_z;
};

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
enum CoordinateUpdateCMD { UpdateOrigin = 1, UpdateOrient = 2 };

template <typename DataType> class TransformTreeSystem {
public:
    TransformTreeSystem() {}
    void updateNodeName(const std::string &from, const std::string &to) {
        tree_nodes[to] = tree_nodes[from];
        hierarchy.substituteNode(from, to);
        tree_nodes.erase(from);
    }
    void addNode(const std::string &name, const Transform<DataType> &transform) {
        if (tree_nodes.find(name) == tree_nodes.end()) {
            hierarchy.addNode(name);
            tree_nodes[name] = transform;
        }
    }
    void deleteNode(const std::string &name) {
        if (tree_nodes.find(name) != tree_nodes.end()) {
            hierarchy.deleteNode(name);
            tree_nodes.erase(name);
        }
    }
    Transform<DataType> node(const std::string &name) {
        if (tree_nodes.find(name) != tree_nodes.end())
            return tree_nodes[name];
        else
            return Transform<DataType>{};
    }
    Transform<DataType> parentNode(const std::string &name) {
        if (!hierarchy.pred(name).size())
            return Transform<DataType>{};
        return tree_nodes[hierarchy.pred(name).begin()->first];
    }
    void setParentChild(const std::string &parent, const std::string &child) { hierarchy.addEdge(parent, child); }
    void cancelParentChild(const std::string &parent, const std::string &child) { hierarchy.deleteEdge(parent, child); }
    void setLocalTransform(const std::string &name, const Eigen::Vector3<DataType> &origin,
                           const Eigen::Vector3<DataType> &rpy) {
        tree_nodes[name].local_origin = origin;
        Eigen::Matrix3f rotation = getRotation(rpy);
        tree_nodes[name].local_axis_x = rotation.col(0);
        tree_nodes[name].local_axis_y = rotation.col(1);
        tree_nodes[name].local_axis_z = rotation.col(2);
    }
    void setGlobalTransform(const std::string &name, const Eigen::Vector3<DataType> &origin,
                            const Eigen::Vector3<DataType> &rpy) {
        tree_nodes[name].origin = origin;
        Eigen::Matrix3f rotation = getRotation(rpy);
        tree_nodes[name].axis_x = rotation.col(0);
        tree_nodes[name].axis_y = rotation.col(1);
        tree_nodes[name].axis_z = rotation.col(2);
    }
    void updateTransformTreeFromLocal() {
        for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
            if (!it->second->in_degree) {
                tree_nodes[it->first].origin = tree_nodes[it->first].local_origin;
                tree_nodes[it->first].axis_x = tree_nodes[it->first].local_axis_x;
                tree_nodes[it->first].axis_y = tree_nodes[it->first].local_axis_y;
                tree_nodes[it->first].axis_z = tree_nodes[it->first].local_axis_z;
                std::cout << "root node name=" << it->first << ",origin=" << tree_nodes[it->first].origin
                          << ",axis_x=" << tree_nodes[it->first].axis_x << ",axis_y=" << tree_nodes[it->first].axis_y
                          << ",axis_z=" << tree_nodes[it->first].axis_z << std::endl;
                updateTransformNodeFromLocal(it->first);
            }
        }
    }
    void updateTransformTreeFromGlobal() {
        for (auto it = hierarchy.nodes().begin(); it != hierarchy.nodes().end(); ++it) {
            if (!it->second->in_degree) {
                tree_nodes[it->first].local_origin = tree_nodes[it->first].origin;
                tree_nodes[it->first].local_axis_x = tree_nodes[it->first].axis_x;
                tree_nodes[it->first].local_axis_y = tree_nodes[it->first].axis_y;
                tree_nodes[it->first].local_axis_z = tree_nodes[it->first].axis_z;
                updateTransformNodeFromGlobal(it->first);
            }
        }
    }
    Eigen::Vector3<DataType> mapFromLocalToWorldPosition(const std::string &name,
                                                         const Eigen::Vector3<DataType> &local_pos) {
        return tree_nodes[name].mapFromLocalToWorldPosition(local_pos);
    }
    Eigen::Vector3<DataType> mapFromLocalToWorldVector(const std::string &name,
                                                       const Eigen::Vector3<DataType> &local_vec) {
        return tree_nodes[name].mapFromLocalToWorldVector(local_vec);
    }
    Eigen::Vector3<DataType> mapFromWorldToLocalPosition(const std::string &name,
                                                         const Eigen::Vector3<DataType> &world_pos) {
        return tree_nodes[name].mapFromWorldToLocalPosition(world_pos);
    }
    Eigen::Vector3<DataType> mapFromWorldToLocalVector(const std::string &name,
                                                       const Eigen::Vector3<DataType> &world_vec) {
        return tree_nodes[name].mapFromWorldToLocalVector(world_vec);
    }
    void translate(const std::string &name, const Eigen::Vector3<DataType> &offset,
                   int mask = UpdateOrigin | UpdateOrient) {
        translateWithRefCoord(name, offset, Transform<DataType>(tree_nodes[name]), mask);
    }
    void rotate(const std::string &name, DataType angle, const Eigen::Vector3<DataType> &axis,
                int mask = UpdateOrigin | UpdateOrient) {
        rotateWithRefCoord(name, angle, axis, Transform<DataType>(tree_nodes[name]), mask);
    }
    void translateWithRefCoord(const std::string &name, const Eigen::Vector3<DataType> &offset,
                               const Transform<DataType> &ref_coord, int mask = UpdateOrigin | UpdateOrient) {
        if (mask & UpdateOrigin) {
            Eigen::Vector3<DataType> local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name].origin);
            local_origin += offset;
            Eigen::Vector3<DataType> world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            tree_nodes[name].origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name].local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name].local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
        }
        for (auto &node : hierarchy.succ(name)) {
            translateWithRefCoord(node.first, offset, ref_coord, mask);
        }
    }
    void rotateWithRefCoord(const std::string &name, DataType &angle, const Eigen::Vector3<DataType> &axis,
                            const Transform<DataType> &ref_coord, int mask = UpdateOrigin | UpdateOrient) {
        rotateWithRefCoord(name, Eigen::AngleAxis<DataType>(angle, axis).toRotationMatrix(), ref_coord, mask);
    }
    void rotateWithRefCoord(const std::string &name, const Eigen::Matrix3<DataType> &rotation,
                            const Transform<DataType> &ref_coord, int mask = UpdateOrigin | UpdateOrient) {
        std::cout << "ref_coord: " << ref_coord << std::endl;
        std::cout << "rotation:" << rotation << std::endl;
        if (mask & UpdateOrigin) {
            std::cout << "update origin" << std::endl;
            Eigen::Vector3<DataType> local_origin = ref_coord.mapFromWorldToLocalPosition(tree_nodes[name].origin);
            local_origin = rotation * local_origin;
            Eigen::Vector3<DataType> world_origin = ref_coord.mapFromLocalToWorldPosition(local_origin);
            tree_nodes[name].origin = world_origin;
            if (!hierarchy.pred(name).size()) {
                tree_nodes[name].local_origin = world_origin;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name].local_origin = mapFromWorldToLocalPosition(it->first, world_origin);
            }
            std::cout << "world_orgin:" << tree_nodes[name].origin << std::endl;
            std::cout << "local_orgin:" << tree_nodes[name].local_origin << std::endl;
        }
        if (mask & UpdateOrient) {
            std::cout << "update orient" << std::endl;
            Eigen::Matrix3<DataType> rot_to_world = ref_coord.getWorldRotation();
            Eigen::Matrix3<DataType> final = rot_to_world * rotation * rot_to_world.transpose();
            Eigen::Vector3<DataType> world_axis_x = tree_nodes[name].axis_x;
            Eigen::Vector3<DataType> world_axis_y = tree_nodes[name].axis_y;
            Eigen::Vector3<DataType> world_axis_z = tree_nodes[name].axis_z;
            world_axis_x = final * world_axis_x;
            world_axis_y = final * world_axis_y;
            world_axis_z = final * world_axis_z;

            tree_nodes[name].axis_x = world_axis_x;
            tree_nodes[name].axis_y = world_axis_y;
            tree_nodes[name].axis_z = world_axis_z;

            if (!hierarchy.pred(name).size()) {
                tree_nodes[name].local_axis_x = world_axis_x;
                tree_nodes[name].local_axis_y = world_axis_y;
                tree_nodes[name].local_axis_z = world_axis_z;
            } else {
                auto it = hierarchy.pred(name).begin();
                tree_nodes[name].local_axis_x = mapFromWorldToLocalVector(it->first, world_axis_x);
                tree_nodes[name].local_axis_y = mapFromWorldToLocalVector(it->first, world_axis_y);
                tree_nodes[name].local_axis_z = mapFromWorldToLocalVector(it->first, world_axis_z);
            }
            std::cout << "final coord: " << tree_nodes[name] << std::endl;
        }
        for (auto &node : hierarchy.succ(name)) {
            std::cout << "parent name=" << name << std::endl;
            std::cout << "child name=" << node.first << std::endl;
            rotateWithRefCoord(node.first, rotation, ref_coord, mask);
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
            tree_nodes[node.first].origin = mapFromLocalToWorldPosition(name, tree_nodes[node.first].local_origin);
            tree_nodes[node.first].axis_x = mapFromLocalToWorldVector(name, tree_nodes[node.first].local_axis_x);
            tree_nodes[node.first].axis_y = mapFromLocalToWorldVector(name, tree_nodes[node.first].local_axis_y);
            tree_nodes[node.first].axis_z = mapFromLocalToWorldVector(name, tree_nodes[node.first].local_axis_z);
            std::cout << "node name=" << node.first << ",origin=" << tree_nodes[node.first].origin
                      << ",axis_x=" << tree_nodes[node.first].axis_x << ",axis_y=" << tree_nodes[node.first].axis_y
                      << ",axis_z=" << tree_nodes[node.first].axis_z << std::endl;
            updateTransformNodeFromLocal(node.first);
        }
    }
    void updateTransformNodeFromGlobal(const std::string &name) {
        for (auto &node : hierarchy.succ(name)) {
            tree_nodes[node.first].local_origin = mapFromWorldToLocalPosition(name, tree_nodes[node.first].origin);
            tree_nodes[node.first].local_axis_x = mapFromWorldToLocalVector(name, tree_nodes[node.first].axis_x);
            tree_nodes[node.first].local_axis_y = mapFromWorldToLocalVector(name, tree_nodes[node.first].axis_y);
            tree_nodes[node.first].local_axis_z = mapFromWorldToLocalVector(name, tree_nodes[node.first].axis_z);
            updateTransformNodeFromGlobal(node.first);
        }
    }
    Utils::DirectedGraph<std::string> hierarchy;
    std::unordered_map<std::string, Transform<DataType>> tree_nodes;
};

} // namespace Symbolic
} // namespace Vernon

#endif