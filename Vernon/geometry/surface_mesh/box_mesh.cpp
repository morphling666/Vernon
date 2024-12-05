#include "box_mesh.h"

namespace Vernon {
namespace Geometry {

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

    std::vector<FaceVertexAttr> vert_attr(4);
    // bottom
    vert_attr[0].id = 3;
    vert_attr[1].id = 2;
    vert_attr[2].id = 1;
    vert_attr[3].id = 0;
    addFace(vert_attr);
    // top
    vert_attr[0].id = 4;
    vert_attr[1].id = 5;
    vert_attr[2].id = 6;
    vert_attr[3].id = 7;
    addFace(vert_attr);
    // left
    vert_attr[0].id = 4;
    vert_attr[1].id = 0;
    vert_attr[2].id = 1;
    vert_attr[3].id = 5;
    addFace(vert_attr);
    // right
    vert_attr[0].id = 3;
    vert_attr[1].id = 7;
    vert_attr[2].id = 6;
    vert_attr[3].id = 2;
    addFace(vert_attr);
    // front
    vert_attr[0].id = 6;
    vert_attr[1].id = 5;
    vert_attr[2].id = 1;
    vert_attr[3].id = 2;
    addFace(vert_attr);
    // back
    vert_attr[0].id = 0;
    vert_attr[1].id = 4;
    vert_attr[2].id = 7;
    vert_attr[3].id = 3;
    addFace(vert_attr);
    // use flatten normal
    inferNormalFromPosition(true);
}

} // namespace Geometry
} // namespace Vernon