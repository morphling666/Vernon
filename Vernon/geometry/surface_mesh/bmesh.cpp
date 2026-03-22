#include "bmesh.h"
#include "utils/format.hpp"

namespace vernon::geometry {

// bmesh vertex
bool BMeshVertex::isAdjacentManifold() const {
    // no adjacent vertex which is manifold
    if (!disk_link.size())
        return false;

    for (auto &node : disk_link.nodes()) {
        std::unordered_set<BMeshVertex *> visited;
        BMeshVertex *adj_v = node.first;
        visited.insert(adj_v);
        bool res = recursiveVisit(adj_v, visited);
        if (!res)
            return false;
        // if exist one node can access all node with succ(), it is manifold
        if (visited.size() == disk_link.size())
            return true;
    }
    return false;
}

bool BMeshVertex::recursiveVisit(BMeshVertex *v, std::unordered_set<BMeshVertex *> &visited) const {
    auto succ_nodes = disk_link.succ(v);
    if (!succ_nodes.size())
        return true;
    else if (succ_nodes.size() == 1) {
        BMeshVertex *adj_v = succ_nodes.begin()->first;
        if (visited.count(adj_v)) {
            // loop found
            return true;
        }
        visited.insert(adj_v);
        return recursiveVisit(adj_v, visited);
    }
    // have multiple succ node, must not be manifold
    return false;
}

// bmesh edge
UndirectedEdge BMeshEdge::edgeIndex() const { return UndirectedEdge{v1->vertex_id, v2->vertex_id}; }

void BMeshEdge::appendToRadialCircle(BMeshPartialEdge *new_pe) {
    if (pe == nullptr) {
        pe = new_pe;
        pe->radial_next = pe;
        pe->radial_prev = pe;
    } else {
        pe->appendToRadialCircle(new_pe);
    }
}

// bmesh partial edge
DirectedEdge BMeshPartialEdge::edgeIndex() const {
    BMeshVertex *bv = (e->v1 == v) ? e->v2 : e->v1;
    return DirectedEdge{v->vertex_id, bv->vertex_id};
}

int BMeshPartialEdge::radialSize() const {
    const BMeshPartialEdge *tmp = this;
    int loop_size = 0;
    do {
        tmp = tmp->radial_next;
        ++loop_size;
    } while (tmp != this);
    return loop_size;
}

std::vector<BMeshPartialEdge *> BMeshPartialEdge::radialCircle() {
    std::vector<BMeshPartialEdge *> circle;
    BMeshPartialEdge *tmp = this;
    do {
        circle.emplace_back(tmp);
        tmp = tmp->radial_next;
    } while (tmp != this);
    return circle;
}

std::vector<const BMeshPartialEdge *> BMeshPartialEdge::radialCircle() const {
    std::vector<const BMeshPartialEdge *> circle;
    const BMeshPartialEdge *tmp = this;
    do {
        circle.emplace_back(tmp);
        tmp = tmp->radial_next;
    } while (tmp != this);
    return circle;
}

std::vector<const BMeshPartialEdge *> BMeshPartialEdge::faceCircle() const {
    std::vector<const BMeshPartialEdge *> circle;
    const BMeshPartialEdge *tmp = this;
    do {
        circle.emplace_back(tmp);
        tmp = tmp->next;
    } while (tmp != this);
    return circle;
}

int BMeshPartialEdge::faceSize() const {
    const BMeshPartialEdge *tmp = this;
    int loop_size = 0;
    do {
        tmp = tmp->next;
        ++loop_size;
    } while (tmp != this);
    return loop_size;
}

std::vector<BMeshPartialEdge *> BMeshPartialEdge::faceCircle() {
    std::vector<BMeshPartialEdge *> circle;
    BMeshPartialEdge *tmp = this;
    do {
        circle.emplace_back(tmp);
        tmp = tmp->next;
    } while (tmp != this);
    return circle;
}

bool BMeshPartialEdge::existInFaceCircle(const BMeshPartialEdge *pe) const {
    const BMeshPartialEdge *tmp = this;
    do {
        if (pe == tmp) {
            return true;
        }
        tmp = tmp->next;
    } while (tmp != this);
    return false;
}

void BMeshPartialEdge::appendToRadialCircle(BMeshPartialEdge *new_edge) {
    // append after radial_prev
    BMeshPartialEdge *prev = radial_prev;
    prev->radial_next = new_edge;
    new_edge->radial_prev = prev;

    radial_prev = new_edge;
    new_edge->radial_next = this;
}

int BMeshFace::loopNum() const { return loops.size(); }

int BMeshFace::holeNum() const {
    int loop_num = loopNum();
    return (loop_num >= 2 ? loop_num - 1 : 0);
}

std::vector<VertexId> BMeshFace::getBoundaryLoop() const {
    std::vector<VertexId> boundary_loop;
    BMeshPartialEdge *loop = loops.front();
    for (const auto &pe : loop->faceCircle()) {
        boundary_loop.emplace_back(pe->v->vertex_id);
    }
    return boundary_loop;
}

std::vector<std::vector<VertexId>> BMeshFace::getLoops() const {
    int loop_count = loops.size();
    std::vector<std::vector<VertexId>> ccw_loops(loop_count);
    int loop_id = 0;
    for (const auto &loop : loops) {
        for (const auto &pe : loop->faceCircle()) {
            ccw_loops[loop_id].emplace_back(pe->v->vertex_id);
        }
        ++loop_id;
    }
    return ccw_loops;
}

BMesh::BMesh(const BMesh &mesh) { *this = mesh; }

BMesh::BMesh(BMesh &&mesh) noexcept { *this = std::move(mesh); }

BMesh &BMesh::operator=(const BMesh &mesh) {
    clear();
    for (auto &v_offset : mesh.vid_to_offset_) {
        addVertex(v_offset.first);
    }
    for (const auto &face : mesh.face_data_) {
        int loop_count = face->loops.size();
        std::vector<VertexId> ccw_loop;
        int loop_id = 0;
        const BMeshPartialEdge *loop = face->loops.front();
        for (const auto &pe : loop->faceCircle()) {
            ccw_loop.emplace_back(pe->v->vertex_id);
        }
        addFace(ccw_loop);
    }
    return *this;
}

BMesh &BMesh::operator=(BMesh &&mesh) noexcept {
    vertex_data_ = std::move(mesh.vertex_data_);
    vid_to_offset_ = std::move(mesh.vid_to_offset_);
    face_data_ = std::move(mesh.face_data_);
    face_offset_ = std::move(mesh.face_offset_);
    partial_edge_data_ = std::move(mesh.partial_edge_data_);
    edge_data_ = std::move(mesh.edge_data_);
    return *this;
}

void BMesh::setMonitor(BMeshMonitor *monitor) { monitor_ = monitor; }

void BMesh::addVertex(VertexId vid) { makeVertex(vid); }

BMeshFace *BMesh::dissolveEdge(VertexId v1, VertexId v2) {
    UndirectedEdge undir_edge(v1, v2);
    if (edge_data_.count(undir_edge)) {
        std::cout << "dissolve edge u=" << v1 << ",v=" << v2 << std::endl;
        BMeshPartialEdge *pe = edge_data_[undir_edge]->pe;
        // if edge exists, partial edge must exist
        assert(pe != nullptr);
        std::vector<BMeshPartialEdge *> radial_edges = pe->radialCircle();
        // only manifold edge can be delete
        // size == 1: boundry edge should not be delete
        // size == 2: when 2 partial edge have same direction which is non-manifold
        // size > 2, non-manifold case should not be delete, delete face first
        if (radial_edges.size() == 2 && radial_edges[0]->edgeIndex() != radial_edges[1]->edgeIndex()) {
            BMeshPartialEdge *e1 = radial_edges[0];
            BMeshPartialEdge *e2 = radial_edges[1];
            return joinFaces({e1->f, e2->f});
        }
    }
    return nullptr;
}

void BMesh::killEdge(VertexId v1, VertexId v2) {
    UndirectedEdge undir_edge(v1, v2);
    if (!edge_data_.count(undir_edge)) {
        return;
    }
    std::cout << "kill edge u=" << v1 << ",v=" << v2 << std::endl;
    killEdge(edge_data_[undir_edge].get());
}

void BMesh::mergeVertices(VertexId vid_keep, VertexId vid_remove) {
    if (vid_keep == vid_remove || !vid_to_offset_.count(vid_keep) || !vid_to_offset_.count(vid_remove)) {
        return;
    }
    UndirectedEdge undir_edge(vid_keep, vid_remove);
    BMeshVertex *v_keep = vertex_data_.at(vid_to_offset_.at(vid_keep)).get();
    if (!edge_data_.count(undir_edge)) {
        BMeshVertex *v_remove = vertex_data_.at(vid_to_offset_.at(vid_remove)).get();
        spliceVertex(v_keep, v_remove);
    } else {
        joinVertexKillEdge(edge_data_[undir_edge].get(), v_keep);
    }
}

std::string BMesh::validate() const {
    for (const auto &face : face_data_) {
        for (const auto &loop : face->loops) {
            std::unordered_set<VertexId> vids;
            for (const auto &pe : loop->faceCircle()) {
                if (vids.count(pe->v->vertex_id)) {
                    return utils::format("face have non-simple loop, repear vertex {}", pe->v->vertex_id);
                } else {
                    vids.insert(pe->v->vertex_id);
                }
            }
        }
    }
    for (const auto &edge : edge_data_) {
        const BMeshPartialEdge *pe = edge.second->pe;
        if (pe == nullptr) {
            continue;
        }
        if (pe->v != edge.second->v1 && pe->v != edge.second->v2) {
            return utils::format("partial edge: {}, {} vertex is not edge vertex", edge.second->v1->vertex_id,
                                 edge.second->v2->vertex_id);
        }
        int face_circle_size = pe->faceSize();
        if (face_circle_size < 3) {
            return utils::format("partial edge: {}, {} face circle degenerate, size: {}", edge.second->v1->vertex_id,
                                 edge.second->v2->vertex_id, face_circle_size);
        }
        auto radial_circle = pe->radialCircle();
        // size == 1: boundry edge, size == 2 and face is the same(can be nullptr), dangling edge
        if (radial_circle.size() == 2) {
            if (radial_circle[0]->f == radial_circle[1]->f) {
                return utils::format("edge: {}, {} dangling", edge.second->v1->vertex_id, edge.second->v2->vertex_id);
            }
        }
    }
    return "";
}

void BMesh::clear() {
    vertex_data_.clear();
    vid_to_offset_.clear();
    face_data_.clear();
    face_offset_.clear();
    partial_edge_data_.clear();
    edge_data_.clear();
}

bool BMesh::isManifold() const {
    for (auto &vertex : vertex_data_) {
        if (!vertex->isAdjacentManifold()) {
            return false;
        }
    }
    return true;
}

const std::vector<std::unique_ptr<BMeshVertex>> &BMesh::vertices() const { return vertex_data_; }

const std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>> &BMesh::edges() const { return edge_data_; }

const std::vector<std::unique_ptr<BMeshFace>> &BMesh::faces() const { return face_data_; }

const BMeshVertex *BMesh::vertex(VertexId id) const {
    if (vid_to_offset_.count(id)) {
        return vertex_data_.at(vid_to_offset_.at(id)).get();
    }
    return nullptr;
}

const BMeshPartialEdge *BMesh::partialEdge(VertexId a, VertexId b, const BMeshFace *face) const {
    DirectedEdge dir_edge(a, b);
    if (partial_edge_data_.count(dir_edge)) {
        if (partial_edge_data_.at(dir_edge).count(face)) {
            return partial_edge_data_.at(dir_edge).at(face).get();
        }
    }
    return nullptr;
}

std::vector<const BMeshPartialEdge *> BMesh::partialEdges(VertexId a, VertexId b) const {
    DirectedEdge dir_edge(a, b);
    std::vector<const BMeshPartialEdge *> edges;
    if (partial_edge_data_.count(dir_edge)) {
        for (auto &pe : partial_edge_data_.at(dir_edge)) {
            edges.emplace_back(pe.second.get());
        }
    }
    return edges;
}

const BMeshEdge *BMesh::edge(VertexId a, VertexId b) const {
    UndirectedEdge undir_edge(a, b);
    if (edge_data_.count(undir_edge)) {
        return edge_data_.at(undir_edge).get();
    }
    return nullptr;
}

size_t BMesh::vertexNum() const { return vertex_data_.size(); }

size_t BMesh::edgeNum() const { return edge_data_.size(); }

size_t BMesh::faceNum() const { return face_data_.size(); }

BMeshFace *BMesh::addFace(const std::vector<VertexId> &ccw_bound) { return makeFace(ccw_bound); }

void BMesh::removeFace(const BMeshFace *face, bool aggressive) {
    if (aggressive) {
        killFaceAggressive(face);
    } else {
        killFace(face);
    }
}

BMeshFace *BMesh::joinFaces(const std::vector<BMeshFace *> &faces) {
    // check pre-condition
    std::unordered_set<BMeshFace *> face_set;
    for (const auto &face : faces) {
        if (face == nullptr) {
            // invalid face input
            return nullptr;
        }
        auto iter = face_set.find(face);
        if (iter == face_set.end()) {
            face_set.insert(face);
        }
    }
    if (face_set.empty()) {
        // no face input
        return nullptr;
    } else if (face_set.size() == 1) {
        return *face_set.begin();
    }
    // Build adjacency: vertex → next vertex from boundary edges
    std::unordered_map<VertexId, VertexId> next_vertex;
    for (const auto &face : face_set) {
        BMeshPartialEdge *loop = face->loops.front();
        for (const auto &pe : loop->faceCircle()) {
            std::vector<BMeshPartialEdge *> radial_circle = pe->radialCircle();
            bool is_boundry = true;
            for (const auto &radial_pe : radial_circle) {
                if (radial_pe != pe && face_set.count(radial_pe->f)) {
                    is_boundry = false;
                    break;
                }
            }
            if (!is_boundry && radial_circle.size() > 2) {
                // internal edge but non-manifold, don't join
                return nullptr;
            }
            if (is_boundry) {
                auto edge_index = pe->edgeIndex();
                next_vertex[edge_index.u] = edge_index.v;
            }
        }
    }

    // Walk single loop
    std::vector<VertexId> ccw_loop;
    VertexId start = next_vertex.begin()->first;
    VertexId cur = start;
    do {
        auto iter = next_vertex.find(cur);
        if (iter == next_vertex.end()) {
            return nullptr; // broken chain
        }
        ccw_loop.push_back(cur);
        cur = iter->second;
    } while (cur != start);
    // Multiple loops → would produce hole → reject
    if (ccw_loop.size() != next_vertex.size()) {
        return nullptr;
    }
    // Non-simple loop → reject
    std::unordered_set<VertexId> seen(ccw_loop.begin(), ccw_loop.end());
    if (seen.size() != ccw_loop.size()) {
        return nullptr;
    }
    if (ccw_loop.size() < 3) {
        return nullptr; // degenerate
    }
    // kill all faces
    for (auto &face : face_set) {
        killFace(face);
    }
    // Create new face (reuses existing boundary edges/vertices via makeEdge)
    BMeshFace *new_face = makeFace(ccw_loop);
    // Clean up internal edges that now have empty radial cycles
    std::vector<UndirectedEdge> orphan_edges;
    for (const auto &[eid, edge] : edge_data_) {
        if (edge->pe == nullptr) {
            orphan_edges.push_back(eid);
        }
    }
    for (const auto &eid : orphan_edges) {
        killEdge(edge_data_[eid].get());
    }
    // Clean up orphaned vertices (no edges left)
    std::vector<VertexId> orphan_verts;
    for (const auto &[vid, offset] : vid_to_offset_) {
        if (vertex_data_[offset]->disk_link.size() == 0) {
            orphan_verts.push_back(vid);
        }
    }
    for (const auto &vid : orphan_verts) {
        killVertex(vid);
    }
    return new_face;
}

BMeshVertex *BMesh::makeVertex(VertexId vid) {
    if (!vid_to_offset_.count(vid)) {
        vertex_data_.emplace_back(std::make_unique<BMeshVertex>(vid));
        vid_to_offset_[vid] = vertex_data_.size() - 1;
    }
    // update monitor
    if (monitor_) {
        monitor_->maked_vertices.insert(vid);
    }
    return vertex_data_.at(vid_to_offset_[vid]).get();
}

void BMesh::killVertex(VertexId vid) {
    if (!vid_to_offset_.count(vid)) {
        return;
    }
    size_t v_offset = vid_to_offset_[vid];
    BMeshVertex *vertex = vertex_data_[v_offset].get();
    // Collect edges before iterating — killEdge modifies disk_link via deleteNode
    std::vector<UndirectedEdge> edges_to_kill;
    for (const auto &node : vertex->disk_link.nodes()) {
        edges_to_kill.emplace_back(vertex->vertex_id, node.first->vertex_id);
    }
    for (const auto &eid : edges_to_kill) {
        if (edge_data_.count(eid)) {
            killEdge(edge_data_[eid].get());
        }
    }
    // remove vertex
    if (v_offset != vertex_data_.size() - 1) {
        vid_to_offset_[vertex_data_.back()->vertex_id] = v_offset;
        std::swap(vertex_data_[v_offset], vertex_data_.back());
    }
    vertex_data_.pop_back();
    vid_to_offset_.erase(vid);

    // update monitor
    if (monitor_) {
        monitor_->killed_vertices.insert(vid);
    }
}

BMeshEdge *BMesh::makeEdge(BMeshVertex *v1, BMeshVertex *v2) {
    UndirectedEdge undir_edge(v1->vertex_id, v2->vertex_id);
    if (!edge_data_.count(undir_edge)) {
        edge_data_[undir_edge] = std::make_unique<BMeshEdge>(BMeshEdge{v1, v2, nullptr});
        // add vertex to disk link
        v1->disk_link.addNode(v2);
        v2->disk_link.addNode(v1);
        // note: edge only exist if face around them
    }
    // update monitor
    if (monitor_) {
        monitor_->maked_edges.insert(undir_edge);
    }
    return edge_data_[undir_edge].get();
}

void BMesh::killEdge(const BMeshEdge *edge) {
    BMeshPartialEdge *pe = edge->pe;
    if (pe != nullptr) {
        // remove radial circle
        std::vector<BMeshFace *> face_to_remove;
        for (const auto &pe : pe->radialCircle()) {
            face_to_remove.emplace_back(pe->f);
        }
        for (auto *face : face_to_remove) {
            killFace(face);
        }
    }
    // remove vertex from disk link, because kill face won't delete edges
    edge->v1->disk_link.deleteNode(edge->v2);
    edge->v2->disk_link.deleteNode(edge->v1);

    // update monitor
    if (monitor_) {
        monitor_->killed_edges.insert(edge->edgeIndex());
    }

    // clearup memory
    edge_data_.erase(edge->edgeIndex());
}

BMeshFace *BMesh::makeFace(const std::vector<VertexId> &ccw_bound) {
    face_data_.emplace_back(std::make_unique<BMeshFace>(BMeshFace{}));
    BMeshFace *f = face_data_.back().get();
    face_offset_[f] = face_data_.size() - 1;
    makeLoop(f, ccw_bound);
    if (monitor_) {
        monitor_->maked_faces.insert(f);
    }
    return f;
}

void BMesh::makeLoop(BMeshFace *face, const std::vector<VertexId> &simple_loop) {
    // check simple loop
    VERNON_EXPECT(simple_loop.size() >= 3, "Loop must have at least 3 vertex");
    std::unordered_set<VertexId> vids;
    for (const auto &vid : simple_loop) {
        VERNON_EXPECT(!vids.count(vid), "Loop have repeated vertex {}", vid);
        vids.insert(vid);
    }
    // create loop
    int vertex_count = simple_loop.size();
    // update radial cycle
    for (int i = 0; i < vertex_count; ++i) {
        BMeshVertex *v1 = vertex_data_.at(vid_to_offset_.at(simple_loop[i])).get();
        BMeshVertex *v2 = vertex_data_.at(vid_to_offset_.at(simple_loop[(i + 1) % vertex_count])).get();
        // std::cout << "v1=" << v1->vertex_id << ",v2=" << v2->vertex_id << std::endl;
        UndirectedEdge undir_edge(v1->vertex_id, v2->vertex_id);
        DirectedEdge dir_edge(v1->vertex_id, v2->vertex_id);
        // create partial edge
        partial_edge_data_[dir_edge][face] =
            std::make_unique<BMeshPartialEdge>(BMeshPartialEdge{v1, nullptr, face, nullptr, nullptr, nullptr, nullptr});
        BMeshPartialEdge *pe = partial_edge_data_[dir_edge][face].get();
        // create edge and append partial edge to radial circle
        BMeshEdge *e = makeEdge(v1, v2);
        e->appendToRadialCircle(pe);

        // assign edge to partial edge
        pe->e = edge_data_[undir_edge].get();
        // push first partial edge to face loops
        if (i == 0) {
            face->loops.emplace_back(pe);
        }
    }
    // update face circle and vertex disk link
    for (int i = 0; i < vertex_count; ++i) {
        int prev_idx = (i - 1) >= 0 ? (i - 1) : vertex_count - 1;

        BMeshVertex *prev = vertex_data_.at(vid_to_offset_.at(simple_loop[prev_idx])).get();
        BMeshVertex *cur = vertex_data_.at(vid_to_offset_.at(simple_loop[i])).get();
        BMeshVertex *next = vertex_data_.at(vid_to_offset_.at(simple_loop[(i + 1) % vertex_count])).get();

        DirectedEdge dir_edge_cur(cur->vertex_id, next->vertex_id);
        DirectedEdge dir_edge_prev(prev->vertex_id, cur->vertex_id);
        // update face circle
        BMeshPartialEdge *cur_pe = partial_edge_data_[dir_edge_cur][face].get();
        BMeshPartialEdge *prev_pe = partial_edge_data_[dir_edge_prev][face].get();

        cur_pe->prev = prev_pe;
        prev_pe->next = cur_pe;
        // update disk circle
        cur->disk_link.addNode(next);
        cur->disk_link.addNode(prev);
        // ccw sequence
        cur->disk_link.addEdge(next, prev);
    }
}

void BMesh::killFace(const BMeshFace *face) {
    if (!face_offset_.count(face)) {
        return;
    }
    size_t f_offset = face_offset_[face];
    // kill face should kill loops but keep edges and vertex
    std::unordered_map<DirectedEdge, std::unordered_set<BMeshFace *>> partial_edge_to_be_delete;
    std::queue<std::function<void()>> todo_queue;
    for (auto &loop : face->loops) {
        std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
        int circle_size = face_circle.size();
        for (int i = 0; i < circle_size; ++i) {
            // cur partial edge will be remove
            BMeshPartialEdge *cur = face_circle[i];
            DirectedEdge dir_edge = cur->edgeIndex();
            UndirectedEdge undir_edge = cur->e->edgeIndex();

            int prev_idx = (i - 1) >= 0 ? i - 1 : circle_size - 1;
            int next_idx = (i + 1) % circle_size;
            BMeshVertex *prev_vertex = face_circle[prev_idx]->v;
            BMeshVertex *vertex = cur->v;
            BMeshVertex *next_vertex = face_circle[next_idx]->v;

            std::vector<BMeshPartialEdge *> radial_cicle = cur->radialCircle();

            // remove cur partial edge
            todo_queue.emplace([this, cur, undir_edge, vertex, next_vertex, prev_vertex]() {
                if (cur->radial_next == cur) {
                    // if it is boundry
                    edge_data_[undir_edge]->pe = nullptr;
                } else {
                    cur->radial_next->radial_prev = cur->radial_prev;
                    cur->radial_prev->radial_next = cur->radial_next;
                    // update edge->pe when pe == cur, because cur will be delete
                    if (edge_data_[undir_edge]->pe == cur) {
                        edge_data_[undir_edge]->pe = cur->radial_next;
                    }
                }
                // delete edge because partial edge will be delete
                vertex->disk_link.deleteEdge(next_vertex, prev_vertex);
            });
            // delete partial edge
            partial_edge_to_be_delete[dir_edge].insert(cur->f);
            // cur pointer is invalid here because it has been deleted
        }
    }
    // pop queue
    while (!todo_queue.empty()) {
        todo_queue.front()();
        todo_queue.pop();
    }
    // delete partial edge
    for (auto &peid : partial_edge_to_be_delete) {
        for (const auto &fid : peid.second) {
            partial_edge_data_[peid.first].erase(fid);
        }
    }

    if (monitor_) {
        monitor_->killed_faces.insert(face);
    }
    // delete face
    face_offset_.erase(face);
    if (f_offset != face_data_.size() - 1) {
        face_offset_[face_data_.back().get()] = f_offset;
        std::swap(face_data_[f_offset], face_data_.back());
    }
    face_data_.pop_back();
}

void BMesh::killFaceAggressive(const BMeshFace *face) {
    if (!face_offset_.count(face)) {
        return;
    }
    size_t f_offset = face_offset_[face];
    // check manifold, only manifold vertex can be delete
    std::unordered_set<VertexId> vertex_to_be_delete;
    std::unordered_set<UndirectedEdge> edge_to_be_delete;
    std::unordered_map<DirectedEdge, std::unordered_set<BMeshFace *>> partial_edge_to_be_delete;
    std::queue<std::function<void()>> todo_queue;
    for (auto &loop : face->loops) {
        std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
        int circle_size = face_circle.size();
        for (int i = 0; i < circle_size; ++i) {
            // cur partial edge will be remove
            BMeshPartialEdge *cur = face_circle[i];
            DirectedEdge dir_edge = cur->edgeIndex();
            UndirectedEdge undir_edge = cur->e->edgeIndex();

            int prev_idx = (i - 1) >= 0 ? i - 1 : circle_size - 1;
            int next_idx = (i + 1) % circle_size;
            BMeshVertex *prev_vertex = face_circle[prev_idx]->v;
            BMeshVertex *vertex = cur->v;
            BMeshVertex *next_vertex = face_circle[next_idx]->v;

            std::vector<BMeshPartialEdge *> radial_cicle = cur->radialCircle();
            if (radial_cicle.size() == 1) {
                // update vertex disk
                if (vertex->disk_link.size() == 2) {
                    // delete vertex when it is on boundry
                    // disk node of vertex should delete vertex in vertex's disk link
                    todo_queue.emplace([vertex]() {
                        for (auto &node : vertex->disk_link.nodes()) {
                            node.first->disk_link.deleteNode(vertex);
                        }
                    });
                    // delete vertex
                    vertex_to_be_delete.insert(vertex->vertex_id);
                } else {
                    // vertex is on face, so at least it has two edge adjacent it
                    assert(vertex->disk_link.size() > 2);
                    todo_queue.emplace([vertex, next_vertex]() {
                        // because the edge and partial edge will be delete, so the vertex on another side
                        // must not exist in disk circle
                        vertex->disk_link.deleteNode(next_vertex);
                        // next_vertex's disk also have no vertex any more
                        next_vertex->disk_link.deleteNode(vertex);
                    });
                }
                // cur partial edge is boundry, also delete edge
                partial_edge_to_be_delete[dir_edge].insert(cur->f);
                edge_to_be_delete.insert(undir_edge);
            } else {
                // remove cur partial edge
                todo_queue.emplace([this, cur, undir_edge, vertex, next_vertex, prev_vertex]() {
                    cur->radial_next->radial_prev = cur->radial_prev;
                    cur->radial_prev->radial_next = cur->radial_next;
                    // update edge->pe when pe == cur, because cur will be delete
                    if (edge_data_[undir_edge]->pe == cur) {
                        edge_data_[undir_edge]->pe = cur->radial_next;
                    }
                    // delete edge because partial edge will be delete
                    vertex->disk_link.deleteEdge(next_vertex, prev_vertex);
                });
                // delete partial edge
                partial_edge_to_be_delete[dir_edge].insert(cur->f);
            }
            // cur pointer is invalid here because it has been deleted
        }
    }
    // pop queue
    while (!todo_queue.empty()) {
        todo_queue.front()();
        todo_queue.pop();
    }
    // delete vertex
    for (const auto &vid : vertex_to_be_delete) {
        size_t v_offset = vid_to_offset_[vid];
        vid_to_offset_.erase(vid);
        if (v_offset != vertex_data_.size() - 1) {
            vid_to_offset_[vertex_data_.back()->vertex_id] = v_offset;
            std::swap(vertex_data_[v_offset], vertex_data_.back());
        }
        if (monitor_) {
            monitor_->killed_vertices.insert(vid);
        }
        vertex_data_.pop_back();
    }
    // delete edge
    for (const auto &eid : edge_to_be_delete) {
        if (monitor_) {
            monitor_->killed_edges.insert(eid);
        }
        edge_data_.erase(eid);
    }
    // delete partial edge
    for (auto &peid : partial_edge_to_be_delete) {
        for (const auto &fid : peid.second) {
            partial_edge_data_[peid.first].erase(fid);
        }
    }

    if (monitor_) {
        monitor_->killed_faces.insert(face);
    }
    // delete face
    face_offset_.erase(face);
    if (f_offset != face_data_.size() - 1) {
        face_offset_[face_data_.back().get()] = f_offset;
        std::swap(face_data_[f_offset], face_data_.back());
    }
    face_data_.pop_back();
}

BMeshVertex *BMesh::splitEdgeMakeVertex(BMeshEdge *edge, VertexId v_new) {
    VERNON_EXPECT((edge->v1->vertex_id != v_new) && (edge->v2->vertex_id != v_new), "v_new is endpoint of edge");
    VERNON_EXPECT(!vid_to_offset_.count(v_new), "v_new already exists");
    BMeshVertex *vertex_new = makeVertex(v_new);
    BMeshEdge *edge1 = makeEdge(edge->v1, vertex_new);
    BMeshEdge *edge2 = makeEdge(vertex_new, edge->v2);

    std::unordered_set<DirectedEdge> partial_edges_to_be_delete;
    std::vector<BMeshPartialEdge *> radial_pe = edge->pe->radialCircle();

    std::vector<BMeshPartialEdge *> radial_pe1;
    std::vector<BMeshPartialEdge *> radial_pe2;

    int radial_size = radial_pe.size();
    for (int i = 0; i < radial_size; ++i) {
        BMeshPartialEdge *pe = radial_pe[i];
        DirectedEdge dir_edge = pe->edgeIndex();
        DirectedEdge dir_edge1(dir_edge.u, v_new);
        DirectedEdge dir_edge2(v_new, dir_edge.v);

        BMeshVertex *v1 = makeVertex(dir_edge.u);
        BMeshVertex *v2 = makeVertex(dir_edge.v);

        partial_edge_data_[dir_edge1][pe->f] =
            std::make_unique<BMeshPartialEdge>(BMeshPartialEdge{v1, edge1, pe->f, nullptr, nullptr, nullptr, nullptr});
        partial_edge_data_[dir_edge2][pe->f] = std::make_unique<BMeshPartialEdge>(
            BMeshPartialEdge{vertex_new, edge2, pe->f, nullptr, nullptr, nullptr, nullptr});
        BMeshPartialEdge *pe1 = partial_edge_data_[dir_edge1][pe->f].get();
        BMeshPartialEdge *pe2 = partial_edge_data_[dir_edge2][pe->f].get();

        radial_pe1.emplace_back(pe1);
        radial_pe2.emplace_back(pe2);

        if (i > 0) {
            BMeshPartialEdge *prev_pe1 = radial_pe1[i - 1];
            BMeshPartialEdge *prev_pe2 = radial_pe2[i - 1];
            prev_pe1->radial_next = pe1;
            pe1->radial_prev = prev_pe1;

            prev_pe2->radial_next = pe2;
            pe2->radial_prev = prev_pe2;
            // update radial circle of last partial edge
            if (i == radial_size - 1) {
                pe1->radial_next = radial_pe1[0];
                radial_pe1[0]->radial_prev = pe1;

                pe2->radial_next = radial_pe2[0];
                radial_pe2[0]->radial_prev = pe2;
            }
        } else if (radial_size == 1) {
            pe1->radial_next = pe1;
            pe1->radial_prev = pe1;

            pe2->radial_next = pe2;
            pe2->radial_prev = pe2;
        }

        pe1->prev = pe->prev;
        pe1->next = pe2;
        pe2->prev = pe1;
        pe2->next = pe->next;

        pe->prev->next = pe1;
        pe->next->prev = pe2;
        // update edge->pe
        if (edge->pe == pe) {
            edge1->pe = pe1;
            edge2->pe = pe2;
        }
        // update vertex disk link
        vertex_new->disk_link.addNode(v1);
        vertex_new->disk_link.addNode(v2);
        vertex_new->disk_link.addEdge(v2, v1);

        partial_edges_to_be_delete.insert(dir_edge);
    }
    // remove old edges
    for (const auto &dir_edge : partial_edges_to_be_delete) {
        partial_edge_data_.erase(dir_edge);
    }

    if (monitor_) {
        monitor_->killed_edges.insert(edge->edgeIndex());
    }
    edge_data_.erase(edge->edgeIndex());
    return vertex_new;
}

BMeshEdge *BMesh::splitFaceMakeEdge(BMeshFace *face, VertexId v1, VertexId v2) {
    VERNON_EXPECT(face->loops.size() == 1, "Face must have only one loop");
    VERNON_EXPECT(!edge_data_.count(UndirectedEdge(v1, v2)), "Edge is adjacent in face");
    BMeshPartialEdge *pe = face->loops.front();
    BMeshVertex *vertex1 = makeVertex(v1);
    BMeshVertex *vertex2 = makeVertex(v2);

    std::vector<VertexId> loop = face->getLoops()[0];
    int loop_size = loop.size();
    int v1_idx = -1;
    int v2_idx = -1;
    for (int i = 0; i < loop_size; ++i) {
        if (loop[i] == v1) {
            v1_idx = i;
        } else if (loop[i] == v2) {
            v2_idx = i;
        }
        if (v1_idx != -1 && v2_idx != -1) {
            break;
        }
    }
    VERNON_EXPECT(v1_idx != -1 && v2_idx != -1 && v1_idx != v2_idx, "Vertex v1 and v2 must be in loop");
    int first_idx = v1_idx < v2_idx ? v1_idx : v2_idx;
    int second_idx = v1_idx < v2_idx ? v2_idx : v1_idx;
    // calculate new loops
    std::vector<VertexId> new_loop1(loop.begin(), loop.begin() + first_idx + 1);
    new_loop1.insert(new_loop1.end(), loop.begin() + second_idx, loop.end());

    std::vector<VertexId> new_loop2(loop.begin() + first_idx, loop.begin() + second_idx + 1);
    // kill old face but keep edges
    killFace(face);
    // make new faces
    makeFace(new_loop1);
    makeFace(new_loop2);

    return edge_data_[UndirectedEdge(v1, v2)].get();
}

void BMesh::joinVertexKillEdge(BMeshEdge *e_kill, BMeshVertex *v_keep) {
    BMeshVertex *v_kill = (e_kill->v1 == v_keep) ? e_kill->v2 : e_kill->v1;
    assert(v_kill != v_keep);
    VertexId vid_keep = v_keep->vertex_id;
    VertexId vid_kill = v_kill->vertex_id;

    // Step 1: collect all faces touching v_kill
    std::unordered_set<const BMeshFace *> affected_faces;
    for (const auto &[adj_node, _] : v_kill->disk_link.nodes()) {
        VertexId adj_vid = adj_node->vertex_id;
        for (const DirectedEdge &de : {DirectedEdge{vid_kill, adj_vid}, DirectedEdge{adj_vid, vid_kill}}) {
            auto iter = partial_edge_data_.find(de);
            if (iter != partial_edge_data_.end()) {
                for (const auto &[face, pe] : iter->second) {
                    affected_faces.insert(face);
                }
            }
        }
    }

    // Step 2: build replacement loops (substitute vid_kill → vid_keep)
    struct Replacement {
        std::vector<VertexId> new_loop;
    };
    std::vector<Replacement> replacements;
    for (const BMeshFace *face : affected_faces) {
        BMeshPartialEdge *loop = face->loops.front();
        std::vector<VertexId> substituted;
        BMeshPartialEdge *pe = loop;
        do {
            substituted.push_back(pe->v->vertex_id == vid_kill ? vid_keep : pe->v->vertex_id);
            pe = pe->next;
        } while (pe != loop);
        // Remove consecutive duplicates (from collapsed e_kill)
        std::vector<VertexId> new_loop;
        for (size_t i = 0; i < substituted.size(); ++i) {
            if (substituted[i] != substituted[(i + 1) % substituted.size()]) {
                new_loop.push_back(substituted[i]);
            }
        }
        // Valid simple loop with >= 3 vertices
        std::unordered_set<VertexId> unique(new_loop.begin(), new_loop.end());
        if (unique.size() == new_loop.size() && new_loop.size() >= 3) {
            replacements.push_back({std::move(new_loop)});
        }
    }

    // Step 3: kill all affected faces
    for (const BMeshFace *face : affected_faces) {
        killFace(face);
    }

    // Step 4: kill v_kill and all its remaining edges (including e_kill)
    killVertex(vid_kill);

    // Step 5: recreate non-degenerate faces
    for (auto &rep : replacements) {
        makeFace(rep.new_loop);
    }
}

bool BMesh::spliceVertex(BMeshVertex *v_keep, BMeshVertex *v_kill) {
    VertexId vid_keep = v_keep->vertex_id;
    VertexId vid_kill = v_kill->vertex_id;
    assert(!edge_data_.count(UndirectedEdge(vid_keep, vid_kill)));

    // Step 1: collect all faces touching v_kill
    std::unordered_set<const BMeshFace *> affected_faces;
    for (const auto &[adj_node, _] : v_kill->disk_link.nodes()) {
        VertexId adj_vid = adj_node->vertex_id;
        for (const DirectedEdge &de : {DirectedEdge{vid_kill, adj_vid}, DirectedEdge{adj_vid, vid_kill}}) {
            auto iter = partial_edge_data_.find(de);
            if (iter != partial_edge_data_.end()) {
                for (const auto &[face, pe] : iter->second) {
                    affected_faces.insert(face);
                }
            }
        }
    }

    // Step 2: build replacement loops (substitute vid_kill → vid_keep)
    struct Replacement {
        std::vector<VertexId> new_loop;
    };
    std::vector<Replacement> replacements;
    for (const BMeshFace *face : affected_faces) {
        BMeshPartialEdge *loop = face->loops.front();
        std::vector<VertexId> new_loop;
        BMeshPartialEdge *pe = loop;
        do {
            new_loop.push_back(pe->v->vertex_id == vid_kill ? vid_keep : pe->v->vertex_id);
            pe = pe->next;
        } while (pe != loop);
        // skip degenerate: v_keep appears more than once (was already in the face)
        std::unordered_set<VertexId> unique(new_loop.begin(), new_loop.end());
        if (unique.size() == new_loop.size() && new_loop.size() >= 3) {
            replacements.push_back({std::move(new_loop)});
        }
    }

    // Step 3: kill all affected faces (keeps edges and vertices)
    for (const BMeshFace *face : affected_faces) {
        killFace(face);
    }

    // Step 4: kill v_kill and all its remaining edges
    killVertex(vid_kill);

    // Step 5: recreate non-degenerate faces with substituted vertex
    for (auto &rep : replacements) {
        makeFace(rep.new_loop);
    }
    return true;
}

} // namespace vernon::geometry