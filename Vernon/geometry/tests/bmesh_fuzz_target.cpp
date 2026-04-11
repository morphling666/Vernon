#include "geometry/surface_mesh/bmesh.h"
#include <cstddef>
#include <cstdint>
#include <vector>

using namespace vernon::geometry;

namespace {

enum class Op : uint8_t { AddFace, RemoveFace, RemoveEdge, MergeVertices };

uint8_t consume(const uint8_t *&data, size_t &size) {
    uint8_t v = *data;
    ++data;
    --size;
    return v;
}

} // namespace

/// Fuzz target: interprets random bytes as a sequence of BMesh operations and
/// checks topological invariants after each one.  Runs under libFuzzer with
/// ASAN enabled (-fsanitize=fuzzer,address).
extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size) {
    if (size < 2)
        return 0;

    const int max_verts = 16;
    BMesh mesh;
    for (int i = 0; i < max_verts; ++i)
        mesh.addVertex(i);

    FaceId next_face_id = 0;
    std::vector<const BMeshFace *> live_faces;

    while (size >= 2) {
        auto op = static_cast<Op>(consume(data, size) % 4);

        switch (op) {
        case Op::AddFace: {
            if (size < 3)
                return 0;
            uint8_t a = consume(data, size) % max_verts;
            uint8_t b = consume(data, size) % max_verts;
            uint8_t c = consume(data, size) % max_verts;
            if (a != b && b != c && a != c) {
                if (mesh.vertex(a) && mesh.vertex(b) && mesh.vertex(c)) {
                    FaceId fid = next_face_id++;
                    BMeshFace *face =
                        mesh.addFace({static_cast<VertexId>(a), static_cast<VertexId>(b), static_cast<VertexId>(c)});
                    live_faces.push_back(face);
                }
            }
            break;
        }
        case Op::RemoveFace: {
            if (size < 1)
                return 0;
            uint8_t idx = consume(data, size);
            if (!live_faces.empty()) {
                const BMeshFace *face = live_faces[idx % live_faces.size()];
                mesh.removeFace(face);
                live_faces.erase(std::remove(live_faces.begin(), live_faces.end(), face), live_faces.end());
            }
            break;
        }
        case Op::RemoveEdge: {
            if (size < 2)
                return 0;
            uint8_t a = consume(data, size) % max_verts;
            uint8_t b = consume(data, size) % max_verts;
            if (a != b)
                mesh.killEdge(static_cast<VertexId>(a), static_cast<VertexId>(b));
            break;
        }
        case Op::MergeVertices: {
            if (size < 2)
                return 0;
            uint8_t a = consume(data, size) % max_verts;
            uint8_t b = consume(data, size) % max_verts;
            if (a != b)
                mesh.mergeVertices(static_cast<VertexId>(a), static_cast<VertexId>(b));
            break;
        }
        }

        if (!mesh.validate().empty())
            __builtin_trap();
    }

    return 0;
}
