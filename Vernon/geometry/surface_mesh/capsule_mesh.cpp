#include "capsule_mesh.h"

namespace Vernon {
namespace Geometry {

CapsuleMesh::CapsuleMesh(float radius, float length) : _capsule(radius, length) { constructMesh(); }

CapsuleMesh::CapsuleMesh(Capsule3f capsule) : _capsule(std::move(capsule)) { constructMesh(); }

void CapsuleMesh::constructMesh() {}

} // namespace Geometry
} // namespace Vernon