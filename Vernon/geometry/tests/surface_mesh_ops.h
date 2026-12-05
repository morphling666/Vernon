#ifndef VERNON_GEOMETRY_TESTS_SURFACE_MESH_OPS_H
#define VERNON_GEOMETRY_TESTS_SURFACE_MESH_OPS_H

#include "fuzz_bytes.h"
#include "geometry/surface_mesh/surface_mesh.h"

#include <string>
#include <vector>

namespace vernon::geometry::surface_mesh_ops {

using fuzz_ops::ByteReader;
using fuzz_ops::pick;

enum class Op : u8 {
    AddPoint,
    AddEdge,
    AddTriangle,
    AddQuad,
    RemoveFace,
    RemoveEdge,
    RemovePoint,
    JoinFaces,
    DissolveEdge,
    MergePoints,
    RemapPoints,
    RemoveFaces,
    ToggleAdjacency,
    WriteTags,
    Count,
};

inline constexpr Attribute<u32> point_tag{"point_tag", AttributeDomain::Point};
inline constexpr Attribute<u32> edge_tag{"edge_tag", AttributeDomain::Edge};
inline constexpr Attribute<u32> corner_tag{"corner_tag", AttributeDomain::Corner};
inline constexpr Attribute<u32> face_tag{"face_tag", AttributeDomain::Face};

inline const std::vector<u32> &tags(const SurfaceMesh &mesh, const Attribute<u32> &attribute) {
    return mesh.attributes().get(attribute).expect("tag columns are u32").get();
}

template <typename Index> Option<Index> pickIndex(usize count, ByteReader &reader) {
    u8 value = 0;
    if (count == 0 || !reader.next(value)) {
        return none;
    }
    return Index(static_cast<u32>(value % count));
}

inline Result<Unit, std::string> fail(const std::string &message) { return Err(message); }

/// \brief every element the edit kept carries its old tag at the index `follow` names
template <typename Index>
Result<Unit, std::string> checkFollowed(const Attribute<u32> &attribute, const SurfaceMesh &before,
                                        const SurfaceMesh &after, const ElementMoves &moves) {
    const std::vector<u32> &old_tags = tags(before, attribute);
    const std::vector<u32> &new_tags = tags(after, attribute);
    for (usize old = 0; old < old_tags.size(); ++old) {
        const Index followed = moves.follow(Index(static_cast<u32>(old)));
        if (followed.valid() && (followed.value >= new_tags.size() || new_tags[followed.value] != old_tags[old])) {
            return fail(std::string(attribute.name) + " of element " + std::to_string(old) +
                        " did not follow its move");
        }
    }
    return Ok(unit);
}

inline Result<Unit, std::string> checkMoves(const SurfaceMesh &before, const SurfaceMesh &after,
                                            const ElementMoves &moves) {
    for (const auto &check : {checkFollowed<PointIndex>(point_tag, before, after, moves),
                              checkFollowed<EdgeIndex>(edge_tag, before, after, moves),
                              checkFollowed<CornerIndex>(corner_tag, before, after, moves),
                              checkFollowed<FaceIndex>(face_tag, before, after, moves)}) {
        if (check.is_err()) {
            return check;
        }
    }
    return Ok(unit);
}

/// \brief every element the remap keeps carries its old tag
template <typename Index>
Result<Unit, std::string> checkCarried(const Attribute<u32> &attribute, const SurfaceMesh &before,
                                       const SurfaceMesh &after, const std::vector<Index> &remap) {
    for (usize old = 0; old < remap.size(); ++old) {
        if (remap[old].valid() && tags(after, attribute)[remap[old].value] != tags(before, attribute)[old]) {
            return fail(std::string(attribute.name) + " of old element " + std::to_string(old) +
                        " did not follow the remap");
        }
    }
    return Ok(unit);
}

inline bool sameAdjacency(const SurfaceMesh &a, const SurfaceMesh &b) {
    if (a.hasRadialEdgeAdjacency() != b.hasRadialEdgeAdjacency()) {
        return false;
    }
    if (!a.hasRadialEdgeAdjacency()) {
        return true;
    }
    const RadialEdgeAdjacency first = a.radialEdgeAdjacency().unwrap();
    const RadialEdgeAdjacency second = b.radialEdgeAdjacency().unwrap();
    for (const PointIndex point : a.points()) {
        if (first.pointEdges(point).collect() != second.pointEdges(point).collect()) {
            return false;
        }
    }
    for (const EdgeIndex edge : a.edges()) {
        if (first.edgeCorners(edge).collect() != second.edgeCorners(edge).collect()) {
            return false;
        }
    }
    for (const CornerIndex corner : a.corners()) {
        if (first.cornerFace(corner) != second.cornerFace(corner) ||
            first.cornerPrev(corner) != second.cornerPrev(corner)) {
            return false;
        }
    }
    return true;
}

/// \brief equal topology, adjacency, positions and tags, element by element
inline bool sameMesh(const SurfaceMesh &a, const SurfaceMesh &b) {
    if (a.pointCount() != b.pointCount() || a.edgeCount() != b.edgeCount() || a.cornerCount() != b.cornerCount() ||
        a.faceCount() != b.faceCount()) {
        return false;
    }
    for (const FaceIndex face : a.faces()) {
        if (a.faceFirst(face) != b.faceFirst(face) || a.faceSize(face) != b.faceSize(face)) {
            return false;
        }
    }
    for (const CornerIndex corner : a.corners()) {
        if (a.cornerNext(corner) != b.cornerNext(corner)) {
            return false;
        }
    }
    return a.cornerPoints() == b.cornerPoints() && a.cornerEdges() == b.cornerEdges() &&
           a.edgePoints() == b.edgePoints() && a.positions() == b.positions() &&
           tags(a, point_tag) == tags(b, point_tag) && tags(a, edge_tag) == tags(b, edge_tag) &&
           tags(a, corner_tag) == tags(b, corner_tag) && tags(a, face_tag) == tags(b, face_tag) && sameAdjacency(a, b);
}

/// \brief Applies one edit and records what it returned: `moves` for local removals, `remap` for bulk edits.
class Editor {
public:
    Editor(ByteReader &reader, u32 &next_tag) : reader_(reader), next_tag_(next_tag) {}

    Option<ElementMoves> moves;
    Option<ElementRemap> remap;
    // the target of a `RemapPoints`
    std::vector<PointIndex> target;
    // the edit must succeed on any input
    bool total{false};

    Result<Unit, std::string> apply(Op op, SurfaceMesh &mesh) {
        switch (op) {
        case Op::AddPoint: {
            u8 value = 0;
            reader_.next(value);
            const PointIndex point = mesh.addPoint(Eigen::Vector3f(static_cast<f32>(value), 0, 1));
            return tag(mesh, point_tag, point.value);
        }
        case Op::AddEdge: {
            auto a = pickIndex<PointIndex>(mesh.pointCount(), reader_);
            auto b = pickIndex<PointIndex>(mesh.pointCount(), reader_);
            if (!a || !b) {
                return fail("no points to join");
            }
            auto edge = mesh.addEdge(a.unwrap(), b.unwrap());
            if (!edge) {
                return Err(std::move(edge).unwrap_err());
            }
            return tagEdge(mesh, edge.unwrap());
        }
        case Op::AddTriangle:
        case Op::AddQuad: {
            std::vector<PointIndex> ccw;
            const usize corner_count = op == Op::AddTriangle ? 3 : 4;
            for (usize i = 0; i < corner_count; ++i) {
                if (auto point = pickIndex<PointIndex>(mesh.pointCount(), reader_)) {
                    ccw.push_back(point.unwrap());
                }
            }
            auto face = mesh.addFace(ccw);
            if (!face) {
                return Err(std::move(face).unwrap_err());
            }
            if (auto tagged = tag(mesh, face_tag, face.unwrap().value); !tagged) {
                return tagged;
            }
            for (const CornerIndex corner : mesh.faceCorners(face.unwrap())) {
                if (auto tagged = tag(mesh, corner_tag, corner.value); !tagged) {
                    return tagged;
                }
                if (auto tagged = tagEdge(mesh, mesh.cornerEdge(corner)); !tagged) {
                    return tagged;
                }
            }
            return Ok(unit);
        }
        case Op::RemoveFace: {
            auto face = pickIndex<FaceIndex>(mesh.faceCount(), reader_);
            u8 dangling = 0;
            reader_.next(dangling);
            if (!face) {
                return fail("no face to remove");
            }
            return keepMoves(mesh.removeFace(face.unwrap(), dangling % 2 == 0 ? SurfaceMesh::Dangling::Remove
                                                                              : SurfaceMesh::Dangling::Keep));
        }
        case Op::RemoveEdge: {
            auto edge = pickIndex<EdgeIndex>(mesh.edgeCount(), reader_);
            if (!edge) {
                return fail("no edge to remove");
            }
            return keepMoves(mesh.removeEdge(edge.unwrap()));
        }
        case Op::RemovePoint: {
            auto point = pickIndex<PointIndex>(mesh.pointCount(), reader_);
            if (!point) {
                return fail("no point to remove");
            }
            return keepMoves(mesh.removePoint(point.unwrap()));
        }
        case Op::JoinFaces: {
            u8 count = 0;
            reader_.next(count);
            std::vector<FaceIndex> faces;
            for (u8 i = 0; i < 1 + (count % 3); ++i) {
                if (auto face = pickIndex<FaceIndex>(mesh.faceCount(), reader_)) {
                    faces.push_back(face.unwrap());
                }
            }
            return keepEdit(mesh.joinFaces(faces));
        }
        case Op::DissolveEdge: {
            auto edge = pickIndex<EdgeIndex>(mesh.edgeCount(), reader_);
            if (!edge) {
                return fail("no edge to dissolve");
            }
            return keepEdit(mesh.dissolveEdge(edge.unwrap()));
        }
        case Op::MergePoints: {
            auto keep = pickIndex<PointIndex>(mesh.pointCount(), reader_);
            auto kill = pickIndex<PointIndex>(mesh.pointCount(), reader_);
            if (!keep || !kill) {
                return fail("no points to merge");
            }
            return keepMoves(mesh.mergePoints(keep.unwrap(), kill.unwrap()));
        }
        case Op::RemapPoints:
            return remapPoints(mesh);
        case Op::RemoveFaces: {
            total = true;
            std::vector<u8> remove(mesh.faceCount(), 0);
            for (u8 &entry : remove) {
                u8 value = 0;
                entry = reader_.next(value) && value % 4 == 0 ? 1 : 0;
            }
            u8 dangling = 0;
            reader_.next(dangling);
            return keepRemap(mesh.removeFaces(remove, dangling % 2 == 0 ? SurfaceMesh::Dangling::Remove
                                                                        : SurfaceMesh::Dangling::Keep));
        }
        case Op::ToggleAdjacency:
            total = true;
            if (mesh.hasRadialEdgeAdjacency()) {
                mesh.releaseRadialEdgeAdjacency();
            } else {
                mesh.buildRadialEdgeAdjacency();
            }
            return Ok(unit);
        case Op::WriteTags: {
            total = true;
            if (auto point = pickIndex<PointIndex>(mesh.pointCount(), reader_)) {
                if (auto tagged = tag(mesh, point_tag, point.unwrap().value); !tagged) {
                    return tagged;
                }
            }
            if (auto corner = pickIndex<CornerIndex>(mesh.cornerCount(), reader_)) {
                // A whole-column write, journaled as the full previous column.
                auto column = mesh.attributes().writable(corner_tag);
                if (!column) {
                    return Err(std::move(column).unwrap_err());
                }
                column.unwrap().get()[corner.unwrap().value] = next_tag_++;
            }
            return Ok(unit);
        }
        case Op::Count:
            break;
        }
        return Ok(unit);
    }

private:
    Result<Unit, std::string> tag(SurfaceMesh &mesh, const Attribute<u32> &attribute, u32 index) {
        return mesh.attributes().set(attribute, index, next_tag_++);
    }

    Result<Unit, std::string> tagEdge(SurfaceMesh &mesh, EdgeIndex edge) {
        if (tags(mesh, edge_tag)[edge.value] != 0) {
            return Ok(unit);
        }
        return tag(mesh, edge_tag, edge.value);
    }

    Result<Unit, std::string> keepMoves(Result<ElementMoves, std::string> edited) {
        if (!edited) {
            return Err(std::move(edited).unwrap_err());
        }
        moves = std::move(edited).unwrap();
        return Ok(unit);
    }

    Result<Unit, std::string> keepEdit(Result<SurfaceMesh::FaceEdit, std::string> edited) {
        if (!edited) {
            return Err(std::move(edited).unwrap_err());
        }
        moves = std::move(edited).unwrap().moves;
        return Ok(unit);
    }

    Result<Unit, std::string> keepRemap(Result<ElementRemap, std::string> edited) {
        if (!edited) {
            return Err(std::move(edited).unwrap_err());
        }
        remap = std::move(edited).unwrap();
        return Ok(unit);
    }

    Result<Unit, std::string> remapPoints(SurfaceMesh &mesh) {
        std::vector<PointIndex> keepers;
        std::vector<u8> keeps(mesh.pointCount(), 0);
        for (const PointIndex point : mesh.points()) {
            u8 value = 0;
            if (!reader_.next(value) || value % 3 != 0) {
                keeps[point.value] = 1;
                keepers.push_back(point);
            }
        }
        if (keepers.empty()) {
            return fail("no point to keep");
        }
        total = true;
        target.resize(mesh.pointCount());
        for (const PointIndex point : mesh.points()) {
            target[point.value] = keeps[point.value] != 0 ? point : pick(keepers, reader_).value_or(keepers[0]);
        }
        return keepRemap(mesh.remapPoints(target));
    }

    ByteReader &reader_;
    u32 &next_tag_;
};

inline Result<Unit, std::string> checkEdit(const SurfaceMesh &before, const SurfaceMesh &after, const Editor &editor) {
    if (editor.moves) {
        return checkMoves(before, after, editor.moves.unwrap());
    }
    if (!editor.remap) {
        return Ok(unit);
    }
    const ElementRemap &remap = editor.remap.unwrap();
    if (!editor.target.empty()) {
        for (const PointIndex point : before.points()) {
            // invalid when the point's faces were dropped and left it unused
            const PointIndex landed = remap.points[point.value];
            if (landed.valid() != remap.points[editor.target[point.value].value].valid()) {
                return fail("point " + std::to_string(point.value) + " and its target disagree on their removal");
            }
            if (landed.valid() &&
                tags(after, point_tag)[landed.value] != tags(before, point_tag)[editor.target[point.value].value]) {
                return fail("point " + std::to_string(point.value) + " did not land on its target");
            }
        }
        for (const auto &check : {checkCarried(corner_tag, before, after, remap.corners),
                                  checkCarried(face_tag, before, after, remap.faces)}) {
            if (check.is_err()) {
                return check;
            }
        }
        return Ok(unit);
    }
    for (const auto &check :
         {checkCarried(point_tag, before, after, remap.points), checkCarried(edge_tag, before, after, remap.edges),
          checkCarried(corner_tag, before, after, remap.corners), checkCarried(face_tag, before, after, remap.faces)}) {
        if (check.is_err()) {
            return check;
        }
    }
    return Ok(unit);
}

inline SurfaceMesh initialMesh(u32 &next_tag) {
    SurfaceMesh mesh;
    for (const Attribute<u32> &attribute : {point_tag, edge_tag, corner_tag, face_tag}) {
        mesh.attributes().add(attribute).expect("new attribute");
    }
    for (u32 i = 0; i < 16; ++i) {
        const PointIndex point = mesh.addPoint(Eigen::Vector3f(static_cast<f32>(i), static_cast<f32>(i % 3), 0));
        mesh.attributes().set(point_tag, point.value, next_tag++).expect("new point");
    }
    return mesh;
}

/// \brief Interprets bytes as a sequence of recorded SurfaceMesh edits on 16 initial points. After each edit the mesh
/// must validate, elements must carry their tags along the moves or remap the edit returned, a failed edit must leave
/// the mesh unchanged, and undoing then redoing the change must restore the mesh before and after it. At the end,
/// undoing every change must restore the initial mesh and redoing them the final one. Returns the first violation.
inline Result<Unit, std::string> run(const u8 *data, usize size) {
    u32 next_tag = 1;
    SurfaceMesh mesh = initialMesh(next_tag);
    const SurfaceMesh initial = mesh;
    std::vector<MeshChange> changes;

    ByteReader reader(data, size);
    u8 code = 0;
    while (reader.next(code)) {
        const Op op = static_cast<Op>(code % static_cast<u8>(Op::Count));
        const std::string context = "op " + std::to_string(static_cast<int>(op)) + ": ";
        const SurfaceMesh before = mesh;
        Editor editor(reader, next_tag);
        auto recorded = mesh.record([&](SurfaceMesh &edited) { return editor.apply(op, edited); });
        if (auto valid = mesh.validate(); valid.is_err()) {
            return fail(context + valid.unwrap_err());
        }
        if (!recorded) {
            if (editor.total) {
                return fail(context + "a total edit failed: " + recorded.unwrap_err());
            }
            if (!sameMesh(mesh, before)) {
                return fail(context + "a failed edit changed the mesh");
            }
            continue;
        }
        if (auto checked = checkEdit(before, mesh, editor); checked.is_err()) {
            return fail(context + checked.unwrap_err());
        }
        MeshChange change = std::move(recorded).unwrap();
        const SurfaceMesh after = mesh;
        if (auto undone = change.undo(mesh); undone.is_err() || !sameMesh(mesh, before)) {
            return fail(context + "undo did not restore the mesh before the edit");
        }
        if (auto redone = change.redo(mesh); redone.is_err() || !sameMesh(mesh, after)) {
            return fail(context + "redo did not restore the mesh after the edit");
        }
        changes.push_back(std::move(change));
    }

    const SurfaceMesh final_mesh = mesh;
    for (auto change = changes.rbegin(); change != changes.rend(); ++change) {
        if (auto undone = change->undo(mesh); undone.is_err()) {
            return fail("undoing the history: " + undone.unwrap_err());
        }
    }
    if (!sameMesh(mesh, initial)) {
        return fail("undoing every change did not restore the initial mesh");
    }
    for (MeshChange &change : changes) {
        if (auto redone = change.redo(mesh); redone.is_err()) {
            return fail("redoing the history: " + redone.unwrap_err());
        }
    }
    if (!sameMesh(mesh, final_mesh)) {
        return fail("redoing every change did not restore the final mesh");
    }
    return mesh.validate();
}

} // namespace vernon::geometry::surface_mesh_ops

#endif
