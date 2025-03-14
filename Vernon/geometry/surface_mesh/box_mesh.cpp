#include "box_mesh.h"

namespace vernon {
namespace geometry {

BoxMesh::BoxMesh(Eigen::Vector3f width_height_depth, Eigen::Vector3f center, Eigen::Matrix3f orient)
    : SurfaceMesh(), _box(std::move(width_height_depth), std::move(center), std::move(orient)) {
    auto &origin = _box.center();
    auto &size = _box.size();
    box_vertex[0] = _box.orient() * Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() - size.y() / 2.0,
                                                    origin.z() - size.z() / 2.0);
    box_vertex[1] = _box.orient() * Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() - size.y() / 2.0,
                                                    origin.z() + size.z() / 2.0);
    box_vertex[2] =
        _box.orient() * _box.orient() *
        Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() - size.y() / 2.0, origin.z() + size.z() / 2.0);
    box_vertex[3] = _box.orient() * Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() - size.y() / 2.0,
                                                    origin.z() - size.z() / 2.0);

    box_vertex[4] = _box.orient() * Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() + size.y() / 2.0,
                                                    origin.z() - size.z() / 2.0);
    box_vertex[5] = _box.orient() * Eigen::Vector3f(origin.x() - size.x() / 2.0, origin.y() + size.y() / 2.0,
                                                    origin.z() + size.z() / 2.0);
    box_vertex[6] = _box.orient() * Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() + size.y() / 2.0,
                                                    origin.z() + size.z() / 2.0);
    box_vertex[7] = _box.orient() * Eigen::Vector3f(origin.x() + size.x() / 2.0, origin.y() + size.y() / 2.0,
                                                    origin.z() - size.z() / 2.0);
    buildMesh();
}

void BoxMesh::buildMesh() {
    for (int i = 0; i < 8; ++i)
        addVertex(i, box_vertex[i]);

    // bottom
    addFace({3, 2, 1, 0});
    // top
    addFace({4, 5, 6, 7});
    // left
    addFace({4, 0, 1, 5});
    // right
    addFace({3, 7, 6, 2});
    // front
    addFace({6, 5, 1, 2});
    // back
    addFace({0, 4, 7, 3});
    // use flatten normal
    inferNormalFromPosition(true);
}

} // namespace geometry
} // namespace vernon