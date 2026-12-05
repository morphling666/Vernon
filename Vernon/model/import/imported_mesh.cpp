#include "model/import/imported_mesh.h"

#include "geometry/algorithm/weld.h"
#include "utils/log.h"

#include <algorithm>

namespace vernon {

namespace attributes = geometry::attributes;
using geometry::FaceIndex;
using geometry::PointIndex;
using geometry::SurfaceMesh;

void ImportedMesh::addFace(std::vector<Corner> face, u32 slot) {
    face_sizes.push_back(static_cast<u32>(face.size()));
    face_slots.push_back(slot);
    corners.insert(corners.end(), std::make_move_iterator(face.begin()), std::make_move_iterator(face.end()));
}

Result<SurfaceMesh, std::string> describeImportedMesh(const ImportedMesh &mesh, const std::string &source) {
    const usize points = mesh.points.size();
    if ((!mesh.joints.empty() && mesh.joints.size() != points) || mesh.joints.size() != mesh.weights.size()) {
        return Err(source + " has joint influences for some of its points only");
    }
    if (std::any_of(mesh.corners.begin(), mesh.corners.end(),
                    [points](const ImportedMesh::Corner &corner) { return corner.point >= points; })) {
        return Err(source + " has a face corner past its points");
    }
    // The imported corners of the faces kept, which `fromPolygons` numbers in this order.
    std::vector<const ImportedMesh::Corner *> kept_corners;
    std::vector<u32> face_sizes;
    std::vector<PointIndex> corner_points;
    std::vector<u32> slots;
    usize first = 0;
    for (usize face = 0; face < mesh.face_sizes.size(); ++face) {
        const usize size = mesh.face_sizes[face];
        std::vector<PointIndex> ccw;
        for (usize corner = first; corner < first + size; ++corner) {
            ccw.emplace_back(mesh.corners[corner].point);
        }
        std::vector<PointIndex> sorted = ccw;
        std::sort(sorted.begin(), sorted.end());
        if (size >= 3 && std::adjacent_find(sorted.begin(), sorted.end()) == sorted.end()) {
            face_sizes.push_back(static_cast<u32>(size));
            corner_points.insert(corner_points.end(), ccw.begin(), ccw.end());
            slots.push_back(mesh.face_slots[face]);
            for (usize corner = first; corner < first + size; ++corner) {
                kept_corners.push_back(&mesh.corners[corner]);
            }
        }
        first += size;
    }
    if (const usize dropped = mesh.face_sizes.size() - face_sizes.size(); dropped != 0) {
        VLogging.getLogger("Scene").VWarning("{}: dropped {} faces that repeat a point or have fewer than 3", source,
                                             dropped);
    }
    auto built = SurfaceMesh::fromPolygons(mesh.points, face_sizes, corner_points);
    if (!built) {
        return Err(source + ": " + std::move(built).unwrap_err());
    }
    SurfaceMesh description = std::move(built).unwrap();

    const bool has_normals = std::any_of(mesh.corners.begin(), mesh.corners.end(),
                                         [](const ImportedMesh::Corner &corner) { return corner.normal.has_value(); });
    const bool has_colors = std::any_of(mesh.corners.begin(), mesh.corners.end(),
                                        [](const ImportedMesh::Corner &corner) { return corner.color.has_value(); });
    std::vector<Eigen::Vector2f> uvs(description.cornerCount());
    std::vector<Eigen::Vector3f> normals(has_normals ? description.cornerCount() : 0);
    std::vector<Eigen::Vector4f> colors(has_colors ? description.cornerCount() : 0);
    for (const FaceIndex face : description.faces()) {
        const Eigen::Vector3f flat = description.faceNormal(face).normalized();
        for (const geometry::CornerIndex corner : description.faceCorners(face)) {
            const ImportedMesh::Corner &imported = *kept_corners[corner.value];
            uvs[corner.value] = imported.uv.value_or(Eigen::Vector2f::Zero());
            if (has_normals) {
                normals[corner.value] = imported.normal.value_or(flat).normalized();
            }
            if (has_colors) {
                colors[corner.value] = imported.color.value_or(Eigen::Vector4f::Ones());
            }
        }
    }
    geometry::MeshAttributes &columns = description.attributes();
    columns.writable(attributes::uv0).expect("a fresh mesh has no uv0").get() = std::move(uvs);
    columns.writable(attributes::material_slot).expect("a fresh mesh has no material slots").get() = std::move(slots);
    if (has_normals) {
        columns.writable(attributes::normal).expect("a fresh mesh has no normals").get() = std::move(normals);
    }
    if (has_colors) {
        columns.writable(attributes::color0).expect("a fresh mesh has no colors").get() = std::move(colors);
    }
    if (!mesh.joints.empty()) {
        columns.writable(attributes::joint_indices).expect("a fresh mesh has no joints").get() = mesh.joints;
        columns.writable(attributes::joint_weights).expect("a fresh mesh has no weights").get() = mesh.weights;
    }
    geometry::setMaterialSlotNames(columns, mesh.slot_names).expect("a fresh mesh has no slot names");

    auto welded = geometry::Weld(0.0F).run(description);
    if (!welded) {
        return Err(source + ": " + std::move(welded).unwrap_err());
    }
    return Ok(std::move(description));
}

} // namespace vernon
