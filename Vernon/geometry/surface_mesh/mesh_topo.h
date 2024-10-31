#ifndef VERNON_MESH_TOPO_H
#define VERNON_MESH_TOPO_H

#include "primitive.h"

namespace Vernon {
namespace Geometry {

/// \brief reference to blender bmesh https://developer.blender.org/docs/features/objects/mesh/bmesh/

using VertexId = int;
using FaceId = int;

struct EdgePair {
    EdgePair() {}
    EdgePair(VertexId v1, VertexId v2) : u(v1), v(v2) {}
    VertexId u;
    VertexId v;
};

struct UndirectedEdge : public EdgePair {
    UndirectedEdge() {}
    UndirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const UndirectedEdge &ep) const { return (u == ep.u && v == ep.v) || (u == ep.v && v == ep.u); }
    bool operator!=(const UndirectedEdge &ep) const { return !(*this == ep); }
    struct Hash {
        size_t operator()(const UndirectedEdge &ue) const {
            VertexId v = ue.u > ue.v ? ue.v : ue.u;
            VertexId u = ue.u > ue.v ? ue.u : ue.v;
            return static_cast<size_t>(u) << 32 | static_cast<size_t>(v);
        }
    };
};

struct DirectedEdge : public EdgePair {
    DirectedEdge() {}
    DirectedEdge(VertexId v1, VertexId v2) : EdgePair(v1, v2) {}
    bool operator==(const DirectedEdge &ep) const { return (u == ep.u && v == ep.v); }
    bool operator!=(const DirectedEdge &ep) const { return !(*this == ep); }
    struct Hash {
        size_t operator()(const DirectedEdge &de) const {
            return static_cast<size_t>(de.u) << 32 | static_cast<size_t>(de.v);
        }
    };
};

struct BMeshVertex;
struct BMeshEdge;
struct BMeshPartialEdge;
struct BMeshFace;

struct BMeshVertex {
    BMeshVertex(VertexId vid) : vertex_id(vid) {}
    bool isAdjacentManifold() const {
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

    VertexId vertex_id;
    // disk circle
    Utils::DirectedGraph<BMeshVertex *> disk_link;

private:
    bool recursiveVisit(BMeshVertex *v, std::unordered_set<BMeshVertex *> &visited) const {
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
};

struct BMeshEdge {
    UndirectedEdge edgeIndex() const { return UndirectedEdge{v1->vertex_id, v2->vertex_id}; }
    BMeshVertex *v1;
    BMeshVertex *v2;
    BMeshPartialEdge *pe;
};

/// \brief extension to halfedge, support radial circle info instead of edge pair
struct BMeshPartialEdge {
    DirectedEdge edgeIndex() const {
        // std::cout << "v="<<v <<",e="<<e<<",f=" << f << std::endl;
        BMeshVertex *bv = (e->v1 == v) ? e->v2 : e->v1;
        // std::cout << "vid="<<v->vertex_id << std::endl;
        // std::cout << "bv="<<bv<<",id="<<bv->vertex_id << std::endl;
        return DirectedEdge{v->vertex_id, bv->vertex_id};
    }
    /// \brief radial circle edge number, must be larger and equal than 1
    int radialSize() const {
        const BMeshPartialEdge *tmp = this;
        int loop_size = 0;
        do {
            tmp = tmp->radial_next;
            ++loop_size;
        } while (tmp != this);
        return loop_size;
    }
    std::vector<BMeshPartialEdge *> radialCircle() {
        std::vector<BMeshPartialEdge *> circle;
        BMeshPartialEdge *tmp = this;
        do {
            circle.emplace_back(tmp);
            tmp = tmp->radial_next;
        } while (tmp != this);
        return circle;
    }
    int faceSize() const {
        const BMeshPartialEdge *tmp = this;
        int loop_size = 0;
        do {
            tmp = tmp->next;
            ++loop_size;
        } while (tmp != this);
        return loop_size;
    }
    std::vector<BMeshPartialEdge *> faceCircle() {
        std::vector<BMeshPartialEdge *> circle;
        BMeshPartialEdge *tmp = this;
        do {
            circle.emplace_back(tmp);
            // std::cout << "face=" << tmp << std::endl;
            tmp = tmp->next;
        } while (tmp != this);
        return circle;
    }
    bool existInFaceCircle(BMeshPartialEdge *pe) const {
        const BMeshPartialEdge *tmp = this;
        do {
            if (pe == tmp) {
                return true;
            }
            tmp = tmp->next;
        } while (tmp != this);
        return false;
    }
    void appendToRadialCircle(BMeshPartialEdge *new_edge) {
        // append after radial_prev
        BMeshPartialEdge *prev = radial_prev;
        prev->radial_next = new_edge;
        new_edge->radial_prev = prev;

        radial_prev = new_edge;
        new_edge->radial_next = this;
    }
    BMeshVertex *v;
    BMeshEdge *e;
    BMeshFace *f;
    // radial circle
    BMeshPartialEdge *radial_prev;
    BMeshPartialEdge *radial_next;
    // face circle
    BMeshPartialEdge *prev;
    BMeshPartialEdge *next;
};

struct BMeshFace {
    FaceId face_id;
    // at least have a loop which is bound, others are holes
    // each loop only store one partial edge
    std::list<BMeshPartialEdge *> loops;
    // face may have holes, 1 + holes num
    int bound_count;
    // vertex number around the face
    int vertex_count;
};

class BMesh {
public:
    BMesh() {}
    BMesh(const BMesh &mesh) { *this = mesh; }
    BMesh(BMesh &&mesh) { *this = std::move(mesh); }
    BMesh &operator=(const BMesh &mesh) {
        clear();
        for (auto &v_offset : mesh.vid_to_offset) {
            addVertex(v_offset.first);
        }
        for (auto &f_offset : mesh.fid_to_offset) {
            const BMeshFace *f = mesh._face_data[f_offset.second].get();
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
    BMesh &operator=(BMesh &&mesh) {
        std::cout << "mesh move" << std::endl;
        _vertex_data = std::move(mesh._vertex_data);
        vid_to_offset = std::move(mesh.vid_to_offset);
        _face_data = std::move(mesh._face_data);
        fid_to_offset = std::move(mesh.fid_to_offset);
        _partial_edge_data = std::move(mesh._partial_edge_data);
        _edge_data = std::move(mesh._edge_data);
        return *this;
    }
    void addVertex(VertexId vid) {
        if (!vid_to_offset.count(vid)) {
            _vertex_data.emplace_back(std::make_unique<BMeshVertex>(vid));
            vid_to_offset[vid] = _vertex_data.size() - 1;
        }
    }
    // TODO: delete vertex implement
    // void deleteVertex(VertexId vid) {
    //     if (vid_to_offset.count(vid)) {
    //         size_t offset = vid_to_offset[vid];
    //         BMeshVertex *vertex = _vertex_data[offset].get();
    //         // check manifold, only manifold vertex can be delete
    //         if (vertex->isAdjacentManifold()) {

    //             vid_to_offset.erase(vid);
    //             if (offset != _vertex_data.size() - 1) {
    //                 vid_to_offset[_vertex_data.back()->vertex_id] = offset;
    //                 std::swap(_vertex_data[offset], _vertex_data.back());
    //             }
    //             _vertex_data.pop_back();
    //         }
    //     }
    // }
    /// \brief add face in right-hand vertex sequence with holes
    void addFace(FaceId fid, const std::vector<VertexId> &ccw_bound,
                 const std::vector<std::vector<VertexId>> &holes = std::vector<std::vector<VertexId>>{}) {
        int total_vertex_num = ccw_bound.size();
        for (auto &loop : holes) {
            total_vertex_num += loop.size();
        }
        int total_bound_num = 1 + holes.size();
        _face_data.emplace_back(std::make_unique<BMeshFace>(
            BMeshFace{fid, std::list<BMeshPartialEdge *>{}, total_bound_num, total_vertex_num}));
        fid_to_offset[fid] = _face_data.size() - 1;

        BMeshFace *f = _face_data.back().get();
        addLoopToFace(f, ccw_bound);
        for (auto &loop : holes) {
            addLoopToFace(f, loop);
        }
    }
    /// \brief delete face by id
    void removeFace(FaceId fid) {
        if (fid_to_offset.count(fid)) {
            size_t f_offset = fid_to_offset[fid];
            BMeshFace *face = _face_data[f_offset].get();
            // check manifold, only manifold vertex can be delete
            std::cout << "delete face:" << face->face_id << std::endl;
            std::unordered_set<VertexId> vertex_to_be_delete;
            std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> edge_to_be_delete;
            std::unordered_map<DirectedEdge, std::unordered_set<FaceId>, DirectedEdge::Hash> partial_edge_to_be_delete;
            std::queue<std::function<void()>> todo_queue;
            for (auto &loop : face->loops) {
                std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
                int circle_size = face_circle.size();
                for (int i = 0; i < circle_size; ++i) {
                    // cur partial edge will be remove
                    std::cout << "i=" << i << std::endl;
                    BMeshPartialEdge *cur = face_circle[i];
                    DirectedEdge dir_edge = cur->edgeIndex();
                    UndirectedEdge undir_edge = cur->e->edgeIndex();

                    int prev_idx = (i - 1) >= 0 ? i - 1 : circle_size - 1;
                    int next_idx = (i + 1) % circle_size;
                    BMeshVertex *prev_vertex = face_circle[prev_idx]->v;
                    BMeshVertex *vertex = cur->v;
                    BMeshVertex *next_vertex = face_circle[next_idx]->v;

                    std::cout << "delete prev:" << prev_vertex->vertex_id << ", cur:" << vertex->vertex_id
                              << ", next:" << next_vertex->vertex_id << std::endl;
                    std::vector<BMeshPartialEdge *> radial_cicle = cur->radialCircle();
                    if (radial_cicle.size() == 1) {
                        std::cout << "radial size=1" << std::endl;
                        // update vertex disk
                        if (vertex->disk_link.size() == 2) {
                            std::cout << "11" << std::endl;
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
                            std::cout << "12" << std::endl;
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
                        std::cout << "radial size > 1" << std::endl;
                        // remove cur partial edge
                        todo_queue.push([this, cur, undir_edge, vertex, next_vertex, prev_vertex]() {
                            cur->radial_next->radial_prev = cur->radial_prev;
                            cur->radial_prev->radial_next = cur->radial_next;
                            // update edge->pe when pe == cur, because cur will be delete
                            if (_edge_data[undir_edge]->pe == cur) {
                                _edge_data[undir_edge]->pe = cur->radial_next;
                            }
                            // delete edge because partial edge will be delete
                            vertex->disk_link.deleteEdge(next_vertex, prev_vertex);
                        });
                        std::cout << "22" << std::endl;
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
                size_t v_offset = vid_to_offset[vid];
                vid_to_offset.erase(vid);
                if (v_offset != _vertex_data.size() - 1) {
                    vid_to_offset[_vertex_data.back()->vertex_id] = v_offset;
                    std::swap(_vertex_data[v_offset], _vertex_data.back());
                }
                _vertex_data.pop_back();
            }
            // delete edge
            for (auto &eid : edge_to_be_delete) {
                _edge_data.erase(eid);
            }
            // delete partial edge
            for (auto &peid : partial_edge_to_be_delete) {
                for (auto &fid : peid.second)
                    _partial_edge_data[peid.first].erase(fid);
            }
            // delete face
            fid_to_offset.erase(fid);
            if (f_offset != _face_data.size() - 1) {
                fid_to_offset[_face_data.back()->face_id] = f_offset;
                std::swap(_face_data[f_offset], _face_data.back());
            }
            _face_data.pop_back();
        }
    }
    /// \brief delete edge
    void removeEdge(const UndirectedEdge &undir_edge) {
        if (_edge_data.count(undir_edge)) {
            BMeshPartialEdge *pe = _edge_data[undir_edge]->pe;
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
                std::cout << "v1=" << e1->v->vertex_id << ",v2=" << e2->v->vertex_id << std::endl;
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
                std::cout << "pe v=" << (*it)->v->vertex_id << std::endl;
                std::cout << "pe f=" << (*it)->f->face_id << std::endl;
                std::cout << "old_vertex_num=" << old_vertex_num << std::endl;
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
                    std::cout << "new face v=" << pe->v->vertex_id << std::endl;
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
                        std::cout << "new loop face v=" << pe->v->vertex_id << std::endl;
                    }
                    e2->f->vertex_count += new_face_circle2.size();
                    e2->f->loops.emplace_back(pe2);
                } else if (case_which == 2) {
                    // delete dangling vertex
                    VertexId vid = e1->v->vertex_id;
                    if (e1->next == e2) {
                        vid = e2->v->vertex_id;
                    }
                    size_t v_offset = vid_to_offset[vid];
                    vid_to_offset.erase(vid);
                    if (v_offset != _vertex_data.size() - 1) {
                        vid_to_offset[_vertex_data.back()->vertex_id] = v_offset;
                        std::swap(_vertex_data[v_offset], _vertex_data.back());
                    }
                    _vertex_data.pop_back();
                } else {
                    // make e1 and e2 face be the same, here we always delete e2 face
                    // delete e2 face
                    FaceId fid = e2->f->face_id;
                    size_t offset = fid_to_offset[fid];
                    fid_to_offset.erase(fid);
                    if (offset != _face_data.size() - 1) {
                        fid_to_offset[_face_data.back()->face_id] = offset;
                        std::swap(_face_data[offset], _face_data.back());
                    }
                    _face_data.pop_back();
                }

                // delete edge
                _partial_edge_data[e1->edgeIndex()].erase(e1->f->face_id);
                _partial_edge_data[e2->edgeIndex()].erase(e2->f->face_id);
                _edge_data.erase(undir_edge);
            }
        }
    }
    void removeEdge(VertexId v1, VertexId v2) { removeEdge(UndirectedEdge(v1, v2)); }
    /// \brief check whether mesh is manifold, when all vertex is manifold on its adjacent region, mesh is manifold
    bool isManifold() const {
        for (auto &vertex : _vertex_data) {
            if (!vertex->isAdjacentManifold()) {
                return false;
            }
        }
        return true;
    }
    const BMeshVertex *vertex(VertexId id) const {
        if (vid_to_offset.count(id)) {
            return _vertex_data.at(vid_to_offset.at(id)).get();
        }
        return nullptr;
    }
    const BMeshPartialEdge *partialEdge(VertexId a, VertexId b, FaceId fid) const {
        DirectedEdge dir_edge(a, b);
        if (_partial_edge_data.count(dir_edge)) {
            if (_partial_edge_data.at(dir_edge).count(fid)) {
                return _partial_edge_data.at(dir_edge).at(fid).get();
            }
        }
        return nullptr;
    }
    const BMeshEdge *edge(VertexId a, VertexId b) const {
        UndirectedEdge undir_edge(a, b);
        if (_edge_data.count(undir_edge)) {
            return _edge_data.at(undir_edge).get();
        }
        return nullptr;
    }
    const BMeshFace *face(FaceId id) const {
        if (fid_to_offset.count(id)) {
            return _face_data.at(fid_to_offset.at(id)).get();
        }
        return nullptr;
    }
    size_t vertexNum() const { return _vertex_data.size(); }
    size_t edgeNum() const { return _edge_data.size(); }
    size_t faceNum() const { return _face_data.size(); }

    void clear() {
        _vertex_data.clear();
        vid_to_offset.clear();
        _face_data.clear();
        fid_to_offset.clear();
        _partial_edge_data.clear();
        _edge_data.clear();
    }

private:
    /// \brief add face in right-hand vertex sequence without holes
    void addLoopToFace(BMeshFace *f, const std::vector<VertexId> &bound_loop) {
        FaceId fid = f->face_id;
        int vertex_count = bound_loop.size();
        // std::cout << "fid=" << f->face_id<< std::endl;
        // std::cout << "vertex_count=" << vertex_count << std::endl;
        // update radial cycle
        for (int i = 0; i < vertex_count; ++i) {
            BMeshVertex *v1 = _vertex_data.at(vid_to_offset.at(bound_loop[i])).get();
            BMeshVertex *v2 = _vertex_data.at(vid_to_offset.at(bound_loop[(i + 1) % vertex_count])).get();
            // std::cout << "v1=" << v1->vertex_id << ",v2=" << v2->vertex_id << std::endl;
            UndirectedEdge undir_edge(v1->vertex_id, v2->vertex_id);
            DirectedEdge dir_edge(v1->vertex_id, v2->vertex_id);
            // create partial edge
            _partial_edge_data[dir_edge][fid] = std::make_unique<BMeshPartialEdge>(
                BMeshPartialEdge{v1, nullptr, f, nullptr, nullptr, nullptr, nullptr});
            BMeshPartialEdge *pe = _partial_edge_data[dir_edge][fid].get();

            if (!_edge_data.count(undir_edge)) {
                _edge_data[UndirectedEdge(v1->vertex_id, v2->vertex_id)] =
                    std::make_unique<BMeshEdge>(BMeshEdge{v1, v2, pe});
                // only one edge exist, radial next and prev are itself
                pe->radial_next = pe;
                pe->radial_prev = pe;
            } else {
                // add new partial edge to radial circle
                _edge_data[undir_edge]->pe->appendToRadialCircle(pe);
            }
            // assign edge to partial edge
            pe->e = _edge_data[undir_edge].get();
            // push first partial edge to face loops
            if (i == 0) {
                f->loops.emplace_back(pe);
            }
        }

        for (int i = 0; i < vertex_count; ++i) {
            int prev_idx = (i - 1) >= 0 ? (i - 1) : vertex_count - 1;
            // std::cout << "prev_id=" << prev_idx << std::endl;
            BMeshVertex *prev = _vertex_data.at(vid_to_offset.at(bound_loop[prev_idx])).get();
            BMeshVertex *cur = _vertex_data.at(vid_to_offset.at(bound_loop[i])).get();
            BMeshVertex *next = _vertex_data.at(vid_to_offset.at(bound_loop[(i + 1) % vertex_count])).get();

            DirectedEdge dir_edge_cur(cur->vertex_id, next->vertex_id);
            DirectedEdge dir_edge_prev(prev->vertex_id, cur->vertex_id);
            // update face circle
            BMeshPartialEdge *cur_pe = _partial_edge_data[dir_edge_cur][fid].get();
            BMeshPartialEdge *prev_pe = _partial_edge_data[dir_edge_prev][fid].get();
            // std::cout << "cur_pe=" << cur_pe << ",prev_pe=" << prev_pe << std::endl;
            cur_pe->prev = prev_pe;
            prev_pe->next = cur_pe;
            // update disk circle
            cur->disk_link.addNode(next);
            cur->disk_link.addNode(prev);
            // ccw sequence
            cur->disk_link.addEdge(next, prev);
        }
    }

    // vertex
    std::vector<std::unique_ptr<BMeshVertex>> _vertex_data;
    std::unordered_map<VertexId, size_t> vid_to_offset;
    // face
    std::vector<std::unique_ptr<BMeshFace>> _face_data;
    std::unordered_map<FaceId, size_t> fid_to_offset;
    // partial edge
    std::unordered_map<DirectedEdge, std::unordered_map<FaceId, std::unique_ptr<BMeshPartialEdge>>, DirectedEdge::Hash>
        _partial_edge_data;
    // edge
    std::unordered_map<UndirectedEdge, std::unique_ptr<BMeshEdge>, UndirectedEdge::Hash> _edge_data;
};

} // namespace Geometry
} // namespace Vernon

#endif