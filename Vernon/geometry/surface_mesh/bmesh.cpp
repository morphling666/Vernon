#include "bmesh.h"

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

BMesh::BMesh(const BMesh &mesh) { *this = mesh; }

BMesh::BMesh(BMesh &&mesh) noexcept { *this = std::move(mesh); }

BMesh &BMesh::operator=(const BMesh &mesh) {
    clear();
    for (auto &v_offset : mesh.vid_to_offset_) {
        addVertex(v_offset.first);
    }
    for (auto &f_offset : mesh.fid_to_offset_) {
        const BMeshFace *f = mesh.face_data_[f_offset.second].get();
        int bound_count = f->bound_count;
        std::vector<std::vector<VertexId>> boundry(bound_count);
        int i = 0;
        for (auto &loop : f->loops) {
            for (auto &pe : loop->faceCircle()) {
                boundry[i].emplace_back(pe->v->vertex_id);
            }
            ++i;
        }
        std::vector<std::vector<VertexId>> holes(bound_count - 1);
        for (int i = 0; i < bound_count - 1; ++i) {
            holes[i] = std::move(boundry[i + 1]);
        }
        addFace(f->face_id, boundry[0], holes);
    }
    return *this;
}

BMesh &BMesh::operator=(BMesh &&mesh) noexcept {
    vertex_data_ = std::move(mesh.vertex_data_);
    vid_to_offset_ = std::move(mesh.vid_to_offset_);
    face_data_ = std::move(mesh.face_data_);
    fid_to_offset_ = std::move(mesh.fid_to_offset_);
    partial_edge_data_ = std::move(mesh.partial_edge_data_);
    edge_data_ = std::move(mesh.edge_data_);
    return *this;
}

void BMesh::addVertex(VertexId vid) {
    if (!vid_to_offset_.count(vid)) {
        vertex_data_.emplace_back(std::make_unique<BMeshVertex>(vid));
        vid_to_offset_[vid] = vertex_data_.size() - 1;
    }
}

void BMesh::deleteVertex(VertexId vid) {
    /// TODO: delete vertex implement
    // if (vid_to_offset.count(vid)) {
    //     size_t offset = vid_to_offset[vid];
    //     BMeshVertex *vertex = _vertex_data[offset].get();
    //     // check manifold, only manifold vertex can be delete
    //     if (vertex->isAdjacentManifold()) {

    //         vid_to_offset.erase(vid);
    //         if (offset != _vertex_data.size() - 1) {
    //             vid_to_offset[_vertex_data.back()->vertex_id] = offset;
    //             std::swap(_vertex_data[offset], _vertex_data.back());
    //         }
    //         _vertex_data.pop_back();
    //     }
    // }
}

void BMesh::addFace(FaceId fid, const std::vector<VertexId> &ccw_bound,
                    const std::vector<std::vector<VertexId>> &holes) {
    int total_vertex_num = ccw_bound.size();
    for (auto &loop : holes) {
        total_vertex_num += loop.size();
    }
    int total_bound_num = 1 + holes.size();
    face_data_.emplace_back(std::make_unique<BMeshFace>(
        BMeshFace{fid, std::list<BMeshPartialEdge *>{}, total_bound_num, total_vertex_num}));
    fid_to_offset_[fid] = face_data_.size() - 1;

    BMeshFace *f = face_data_.back().get();
    addLoopToFace(f, ccw_bound);
    for (auto &loop : holes) {
        addLoopToFace(f, loop);
    }
}

Result<std::unordered_set<VertexId>, bool> BMesh::removeFace(FaceId fid) {
    if (fid_to_offset_.count(fid)) {
        size_t f_offset = fid_to_offset_[fid];
        BMeshFace *face = face_data_[f_offset].get();
        // check manifold, only manifold vertex can be delete
        std::unordered_set<VertexId> vertex_to_be_delete;
        std::unordered_set<UndirectedEdge> edge_to_be_delete;
        std::unordered_map<DirectedEdge, std::unordered_set<FaceId>> partial_edge_to_be_delete;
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
                        todo_queue.push([vertex]() {
                            for (auto &node : vertex->disk_link.nodes()) {
                                node.first->disk_link.deleteNode(vertex);
                            }
                        });
                        // delete vertex
                        vertex_to_be_delete.insert(vertex->vertex_id);
                    } else {
                        // vertex is on face, so at least it has two edge adjacent it
                        assert(vertex->disk_link.size() > 2);
                        todo_queue.push([vertex, next_vertex]() {
                            // because the edge and partial edge will be delete, so the vertex on another side
                            // must not exist in disk circle
                            vertex->disk_link.deleteNode(next_vertex);
                            // next_vertex's disk also have no vertex any more
                            next_vertex->disk_link.deleteNode(vertex);
                        });
                    }
                    // cur partial edge is boundry, also delete edge
                    partial_edge_to_be_delete[dir_edge].insert(cur->f->face_id);
                    edge_to_be_delete.insert(undir_edge);
                } else {
                    // remove cur partial edge
                    todo_queue.push([this, cur, undir_edge, vertex, next_vertex, prev_vertex]() {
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
                    partial_edge_to_be_delete[dir_edge].insert(cur->f->face_id);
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
        for (auto &vid : vertex_to_be_delete) {
            size_t v_offset = vid_to_offset_[vid];
            vid_to_offset_.erase(vid);
            if (v_offset != vertex_data_.size() - 1) {
                vid_to_offset_[vertex_data_.back()->vertex_id] = v_offset;
                std::swap(vertex_data_[v_offset], vertex_data_.back());
            }
            vertex_data_.pop_back();
        }
        // delete edge
        for (auto &eid : edge_to_be_delete) {
            edge_data_.erase(eid);
        }
        // delete partial edge
        for (auto &peid : partial_edge_to_be_delete) {
            for (auto &fid : peid.second)
                partial_edge_data_[peid.first].erase(fid);
        }
        // delete face
        fid_to_offset_.erase(fid);
        if (f_offset != face_data_.size() - 1) {
            fid_to_offset_[face_data_.back()->face_id] = f_offset;
            std::swap(face_data_[f_offset], face_data_.back());
        }
        face_data_.pop_back();
        return Ok(std::move(vertex_to_be_delete));
    }
    return Err(false);
}

void BMesh::removeEdge(const UndirectedEdge &undir_edge) {
    if (edge_data_.count(undir_edge)) {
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
            // Capture face IDs and edge indices before any face/vertex may be destroyed.
            const FaceId e1_face_id = e1->f->face_id;
            const FaceId e2_face_id = e2->f->face_id;
            const DirectedEdge e1_dir = e1->edgeIndex();
            const DirectedEdge e2_dir = e2->edgeIndex();
            // check loop
            auto it = e1->f->loops.begin();
            int old_vertex_num = 0;
            for (; it != e1->f->loops.end(); ++it) {
                if ((*it)->existInFaceCircle(e1)) {
                    // determine e1 in which loop, break and update partial edge
                    old_vertex_num = (*it)->faceSize();
                    *it = e1->next;
                    break;
                }
            }
            // 1. e1->f == e2->f, e1 and e2 must in the same face circle
            // case1: delete edge will produce hole, so we need to append new loop
            //  _________       _________
            // |   ___   |     |   ___   |
            // |  |___|  | --> |  |___|  |
            // |__e1|e2__|     |_________|
            //
            // case2: edge is dangling, delete edge will not produce new loop
            //  _________       _________
            // |   ___   |     |   ___   |
            // |  |___|  | --> |  |___|  |
            // |  e1|e2  |     |         |
            // |_________|     |_________|
            // update face loop
            // 2. e1->f != e2->f, e1 and e2 must in difference face circle
            //  _________       _________
            // |    |    |     |         |
            // |  e1|e2  | --> |         |
            // |____|____|     |_________|
            // in this implement, we always delete e2 face
            // bool case2 = false;
            int case_which = 3;
            if (e1->f == e2->f) {
                case_which = 1;
                if (e1->next == e2 || e2->next == e1)
                    case_which = 2;
            }
            // update e1 line
            e1->prev->next = e2->next;
            e2->next->prev = e1->prev;
            // update e2 line
            e1->next->prev = e2->prev;
            e2->prev->next = e1->next;

            // e1 loop
            BMeshPartialEdge *pe1 = *it;
            std::vector<BMeshPartialEdge *> new_face_circle1 = pe1->faceCircle();
            for (auto &pe : new_face_circle1) {
                pe->f = e1->f;
            }
            e1->f->vertex_count += (new_face_circle1.size() - old_vertex_num);
            // update vertex disk
            e1->v->disk_link.deleteNode(e2->v);
            e2->v->disk_link.deleteNode(e1->v);

            e1->v->disk_link.addEdge(e1->prev->v, e2->next->next->v);
            e2->v->disk_link.addEdge(e2->prev->v, e1->next->next->v);
            if (case_which == 1) {
                // append new loop, maybe e2->next or e2->prev
                // when the cycle is difference from pe1 circle, it is the new loop
                BMeshPartialEdge *pe2 = e2->next;
                // partial edge must exist along face
                assert(new_face_circle1.size() > 0);

                if (pe2->existInFaceCircle(new_face_circle1[0])) {
                    pe2 = e2->prev;
                }
                std::vector<BMeshPartialEdge *> new_face_circle2 = pe2->faceCircle();
                for (auto &pe : new_face_circle2) {
                    pe->f = e2->f;
                }
                e2->f->vertex_count += new_face_circle2.size();
                e2->f->loops.emplace_back(pe2);
            } else if (case_which == 2) {
                // delete dangling vertex
                VertexId vid = e1->v->vertex_id;
                if (e1->next == e2) {
                    vid = e2->v->vertex_id;
                }
                size_t v_offset = vid_to_offset_[vid];
                vid_to_offset_.erase(vid);
                if (v_offset != vertex_data_.size() - 1) {
                    vid_to_offset_[vertex_data_.back()->vertex_id] = v_offset;
                    std::swap(vertex_data_[v_offset], vertex_data_.back());
                }
                vertex_data_.pop_back();
            } else {
                // make e1 and e2 face be the same, here we always delete e2 face
                // delete e2 face
                FaceId fid = e2->f->face_id;
                size_t offset = fid_to_offset_[fid];
                fid_to_offset_.erase(fid);
                if (offset != face_data_.size() - 1) {
                    fid_to_offset_[face_data_.back()->face_id] = offset;
                    std::swap(face_data_[offset], face_data_.back());
                }
                face_data_.pop_back();
            }

            // delete edge
            partial_edge_data_[e1_dir].erase(e1_face_id);
            partial_edge_data_[e2_dir].erase(e2_face_id);
            edge_data_.erase(undir_edge);
        }
    }
}

void BMesh::removeEdge(VertexId v1, VertexId v2) { removeEdge(UndirectedEdge(v1, v2)); }

void BMesh::clear() {
    vertex_data_.clear();
    vid_to_offset_.clear();
    face_data_.clear();
    fid_to_offset_.clear();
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

const BMeshVertex *BMesh::vertex(VertexId id) const {
    if (vid_to_offset_.count(id)) {
        return vertex_data_.at(vid_to_offset_.at(id)).get();
    }
    return nullptr;
}

const BMeshPartialEdge *BMesh::partialEdge(VertexId a, VertexId b, FaceId fid) const {
    DirectedEdge dir_edge(a, b);
    if (partial_edge_data_.count(dir_edge)) {
        if (partial_edge_data_.at(dir_edge).count(fid)) {
            return partial_edge_data_.at(dir_edge).at(fid).get();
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

const BMeshFace *BMesh::face(FaceId id) const {
    if (fid_to_offset_.count(id)) {
        return face_data_.at(fid_to_offset_.at(id)).get();
    }
    return nullptr;
}

std::unordered_map<VertexId, size_t> BMesh::flattenVertexIndex() const { return vid_to_offset_; }

std::unordered_map<DirectedEdge, size_t> BMesh::flattenEdgeIndex() const {
    std::unordered_map<DirectedEdge, size_t> edge_to_index;
    size_t eid = 0;
    for (const auto &edge : edge_data_) {
        // assume this as positive direction
        DirectedEdge de{edge.first.u, edge.first.v};
        edge_to_index[de] = eid++;
    }
    return edge_to_index;
}

std::unordered_map<FaceId, size_t> BMesh::flattenFaceIndex() const { return fid_to_offset_; }

size_t BMesh::vertexNum() const { return vertex_data_.size(); }

size_t BMesh::edgeNum() const { return edge_data_.size(); }

size_t BMesh::faceNum() const { return face_data_.size(); }

void BMesh::addLoopToFace(BMeshFace *f, const std::vector<VertexId> &bound_loop) {
    FaceId fid = f->face_id;
    int vertex_count = bound_loop.size();
    // std::cout << "fid=" << f->face_id<< std::endl;
    // std::cout << "vertex_count=" << vertex_count << std::endl;
    // update radial cycle
    for (int i = 0; i < vertex_count; ++i) {
        BMeshVertex *v1 = vertex_data_.at(vid_to_offset_.at(bound_loop[i])).get();
        BMeshVertex *v2 = vertex_data_.at(vid_to_offset_.at(bound_loop[(i + 1) % vertex_count])).get();
        // std::cout << "v1=" << v1->vertex_id << ",v2=" << v2->vertex_id << std::endl;
        UndirectedEdge undir_edge(v1->vertex_id, v2->vertex_id);
        DirectedEdge dir_edge(v1->vertex_id, v2->vertex_id);
        // create partial edge
        partial_edge_data_[dir_edge][fid] =
            std::make_unique<BMeshPartialEdge>(BMeshPartialEdge{v1, nullptr, f, nullptr, nullptr, nullptr, nullptr});
        BMeshPartialEdge *pe = partial_edge_data_[dir_edge][fid].get();

        if (!edge_data_.count(undir_edge)) {
            edge_data_[UndirectedEdge(v1->vertex_id, v2->vertex_id)] =
                std::make_unique<BMeshEdge>(BMeshEdge{v1, v2, pe});
            // only one edge exist, radial next and prev are itself
            pe->radial_next = pe;
            pe->radial_prev = pe;
        } else {
            // add new partial edge to radial circle
            edge_data_[undir_edge]->pe->appendToRadialCircle(pe);
        }
        // assign edge to partial edge
        pe->e = edge_data_[undir_edge].get();
        // push first partial edge to face loops
        if (i == 0) {
            f->loops.emplace_back(pe);
        }
    }

    for (int i = 0; i < vertex_count; ++i) {
        int prev_idx = (i - 1) >= 0 ? (i - 1) : vertex_count - 1;

        BMeshVertex *prev = vertex_data_.at(vid_to_offset_.at(bound_loop[prev_idx])).get();
        BMeshVertex *cur = vertex_data_.at(vid_to_offset_.at(bound_loop[i])).get();
        BMeshVertex *next = vertex_data_.at(vid_to_offset_.at(bound_loop[(i + 1) % vertex_count])).get();

        DirectedEdge dir_edge_cur(cur->vertex_id, next->vertex_id);
        DirectedEdge dir_edge_prev(prev->vertex_id, cur->vertex_id);
        // update face circle
        BMeshPartialEdge *cur_pe = partial_edge_data_[dir_edge_cur][fid].get();
        BMeshPartialEdge *prev_pe = partial_edge_data_[dir_edge_prev][fid].get();

        cur_pe->prev = prev_pe;
        prev_pe->next = cur_pe;
        // update disk circle
        cur->disk_link.addNode(next);
        cur->disk_link.addNode(prev);
        // ccw sequence
        cur->disk_link.addEdge(next, prev);
    }
}

} // namespace vernon::geometry