#include "voronoi.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <iostream>
using namespace std;
using namespace Eigen;

namespace Vernon {
namespace Geometry {

DelaunayVoronoi2D::DelaunayVoronoi2D() {}
DelaunayVoronoi2D::DelaunayVoronoi2D(std::vector<Vector3f> &points) { generateDefault(points); }

std::shared_ptr<PolygonMesh> &DelaunayVoronoi2D::getDelanuaryMesh() { return DelaunayMesh; }
std::shared_ptr<PolygonMesh> &DelaunayVoronoi2D::getVoronoiMesh() { return VoronoiMesh; }

void DelaunayVoronoi2D::generateDefault(std::vector<Vector3f> &points) { generateFast(points); }

void DelaunayVoronoi2D::generateFast(std::vector<Vector3f> &points) {
    //    BoundBox box(points);
    //    float width = box.maxVertex.x() - box.minVertex.x();
    //    float height = box.maxVertex.y() - box.minVertex.y();
    //    float epi = 0.001;
    //    int size = points.size();
    //    vector<Vector3f> regular_points(size);
    //    // promise {x, y} in (0.0, 1.0) x (0.0, 1.0)
    //    for (int i = 0; i < size; ++i) {
    //        regular_points[i].x() = (points[i].x() - box.minVertex.x()) / (width + epi);
    //        regular_points[i].y() = (points[i].y() - box.minVertex.y()) / (height + epi);
    //        regular_points[i].z() = 0.0f;
    //    }
    //    // Step0: Sort Sites into Buckets
    //    int m = std::ceil(size / std::log2(size));
    //    vector<vector<map<Eigen::Vector3f, int, VectorCmp>>> bucket(m, vector<map<Eigen::Vector3f, int,
    //    VectorCmp>>(m)); for (int i = 0; i < size; ++i) {
    //        int row_index = std::floor(regular_points[i].x() * m);
    //        int col_index = std::floor(regular_points[i].x() * m);
    //        bucket[row_index][col_index].insert({points[i], i});
    //    }
    //    // Step1: Triangulate Cells
    //    for(int i = 0; i < m; ++i) {
    //        for(int j = 0; j < m; ++j) {
    //            generateDelaunay(bucket[i][j]);
    //        }
    //    }
    //    // Step 2: Merge Cells into Rows
    //    for(int k = 0; k < std::ceil(log10(m)); ++k) {
    //        for(int i = 0; i < m; ++i) {
    //            for(int j = 0; j < m; j += (1 << (k + 1))) {
    //                mergeDelaunay(bucket[i][j]);
    //            }
    //        }
    //    }
    //    // Step 3: Merge Rows
    //    for(int k = 0; k < std::ceil(log10(m)); ++k) {
    //        for(int i = 0; i < m; i += (1 << (k + 1))) {
    //            mergeDelaunay(bucket[i][0]);
    //        }
    //    }
}

VoroTriangle *DelaunayVoronoi2D::generateDelaunay(int left, int right, std::vector<Vector3f> &points) {
    //    if (right - left <= 3) {
    //        Triangle *triangles = new Triangle();
    //        for(int i = left; i < right; ++i)
    //            triangles->vertex[i] = points[i];
    //        if (right - left == 3) {
    //            vector<int> vert(3);
    //            Vector3f edge1 = points[left + 1] - points[left];
    //            Vector3f edge2 = points[right] - points[left + 1];
    //            if (edge1.cross(edge2).z() > 0) {
    //                vert[0] = left;
    //                vert[1] = left + 1;
    //                vert[2] = right;
    //            } else {
    //                vert[0] = left;
    //                vert[1] = right;
    //                vert[2] = left + 1;
    //            }
    //            triangles->face.emplace_back(vert);
    //        } else if (right - left == 2) {
    //            triangles->edge.emplace_back(std::pair(left, right));
    //        }
    //        return triangles;
    //    }
    //    int mid = (left + right) / 2;
    //    Triangle *DT_left = generateDelaunay(left, mid, points);
    //    Triangle *DT_right = generateDelaunay(mid, right, points);
    //    return mergeDelaunay(DT_left, DT_right);
    return nullptr;
}

VoroTriangle *DelaunayVoronoi2D::mergeDelaunay(VoroTriangle *left, VoroTriangle *right) { return nullptr; }

void Voronoi::drawPoints(const Render::FrameBuffer &framebuffer, Render::Shader &shader) {
    size_t n = points_map.size();
    GLfloat *point = new GLfloat[3 * n];
    int i = 0;
    int width = framebuffer.width();
    int height = framebuffer.height();
    // shader.bind();
    for (auto it = points_map.begin(); it != points_map.end(); ++it) {
        point[3 * i] = it->first.x() / width;
        point[3 * i + 1] = it->first.y() / height;
        // cout<<"x="<<point[3*i]<<",y="<<point[3*i+1]<<endl;
        point[3 * i + 2] = 0.0f;
        ++i;
    }
    unsigned int VBO, VAO;
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, 3 * n * sizeof(GLfloat), point, GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glDrawArrays(GL_POINTS, 0, n); // draw point
    // shader.release();
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    delete[] point;
}

void Voronoi::draw(const Render::FrameBuffer &framebuffer, Render::Shader &shader) {
    int width = framebuffer.width();
    int height = framebuffer.height();
    DelaunayMesh->scalePoints(width, height);
    VoronoiMesh->scalePoints(width, height);
    // if (display_mode & DELAUNAY)
    //     DelaunayMesh->renderEdge();
    // if (display_mode & VORONOI)
    //     VoronoiMesh->renderEdge();
}

void Voronoi::setDisplay(bool is_displayed, int mode) {
    display_mode = is_displayed ? (display_mode | mode) : (~mode & display_mode);
}

void Voronoi::drawBeachLine(const Render::FrameBuffer &framebuffer, Render::Shader &shader) {
    size_t n = node_list.size();
    int width = framebuffer.width();
    int height = framebuffer.height();
    vector<GLfloat> lines;
    for (int i = 0; i < n; ++i) {
        Parabola p = node_list[i]->value;
        Vector3f focus = p.focus;
        GLfloat left = (p.lbreakpoint.x() < (-width)) ? (-width) : p.lbreakpoint.x();
        GLfloat right = (p.rbreakpoint.x() > width) ? width : p.rbreakpoint.x();
        for (GLfloat x = left; x <= right; x += 0.1) {
            GLfloat y = pow(x - focus.x(), 2) / (2.0f * (focus.y() - guideline)) + (focus.y() + guideline) / 2.0f;
            lines.emplace_back(x / 700.f);
            lines.emplace_back(y / 600.f);
            lines.emplace_back(0.0f);
        }
    }
    shader.shaderBind();
    int sz = lines.size();
    unsigned int VBO, VAO;
    VernonOpenGLBackend.glGenVertexArrays(1, &VAO);
    VernonOpenGLBackend.glGenBuffers(1, &VBO);
    VernonOpenGLBackend.glBindVertexArray(VAO);
    VernonOpenGLBackend.glBindBuffer(GL_ARRAY_BUFFER, VBO);
    VernonOpenGLBackend.glBufferData(GL_ARRAY_BUFFER, sz * sizeof(GLfloat), lines.data(), GL_STATIC_DRAW);
    VernonOpenGLBackend.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void *)0);
    VernonOpenGLBackend.glEnableVertexAttribArray(0);
    VernonOpenGLBackend.glDrawArrays(GL_LINE_STRIP, 0, sz / 3); // draw point
    VernonOpenGLBackend.glDeleteVertexArrays(1, &VAO);
    VernonOpenGLBackend.glDeleteBuffers(1, &VBO);
    shader.shaderRelease();
}

bool circle(Vector3f &a, Vector3f &b, Vector3f &c, float &y, Vector3f &o) {
    // Check that bc is a "right turn" from ab.
    if ((b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y()) > 0)
        return false;

    // Algorithm from O'Rourke 2ed p. 189.
    float A = b.x() - a.x();
    float B = b.y() - a.y();
    float C = c.x() - a.x();
    float D = c.y() - a.y();
    float E = A * (a.x() + b.x()) + B * (a.y() + b.y());
    float F = C * (a.x() + c.x()) + D * (a.y() + c.y());
    float G = 2 * (A * (c.y() - b.y()) - B * (c.x() - b.x()));

    if (G == 0)
        return false; // Points are co-linear.

    // Point o is the center of the circle.
    o.x() = (D * E - B * F) / G;
    o.y() = (A * F - C * E) / G;
    o.z() = 0.0f;
    // o.x plus radius equals max x coordinate.
    y = o.y() - sqrt(pow(a.x() - o.x(), 2) + pow(a.y() - o.y(), 2));
    return true;
}

void Voronoi::addCircleEvent(AVLNode *node) {
    if (!node || !node->prev_node || !node->succ_node)
        return;
    float y;
    Vector3f o;
    if (circle(node->prev_node->value.focus, node->value.focus, node->succ_node->value.focus, y, o)) {
        // cout<<"circle="<<o.x()<<", "<<o.y()<<endl;
        Event e(o, y, node->prev_node, node, node->succ_node);
        events.push(e);
    }
}

void Voronoi::deleteEvents(AVLNode *node) {
    if (!node)
        return;
    priority_queue<Event> tmp_q;
    while (!events.empty()) {
        Event e = events.top();
        if (e.left != node && e.middle != node && e.right != node) {
            tmp_q.push(e);
        }
        events.pop();
    }
    events = tmp_q;
}

void Voronoi::processVertex(Vector3f &v, int i) {
    DelaunayMesh->addVertex(i, v);
    // cout<<"add vertex:"<<i<<" ,pos="<<v.x()<<" "<<v.y()<<endl;
    Parabola p(v, i);
    // AVLNode *node = BeachLine->searchParabola(p);
    // deleteEvents(node);
    AVLNode *node = BeachLine->insertParabola(p);
    deleteEvents(node->prev_node);
    addCircleEvent(node->prev_node);
    if (node->prev_node)
        addCircleEvent(node->prev_node->prev_node);
    addCircleEvent(node->succ_node);
    if (node->succ_node)
        addCircleEvent(node->succ_node->succ_node);
}

void Voronoi::processEvent(int idx) {
    Event e = events.top();
    AVLNode *node = e.middle;
    Vector3f o = e.center;
    // centers.emplace_back(e.left->value.focus);
    // centers.emplace_back(node->value.focus);
    // centers.emplace_back(e.right->value.focus);
    vector<int> vert_idx(3, 0);
    vert_idx[0] = e.left->value.index;
    vert_idx[1] = e.right->value.index;
    vert_idx[2] = node->value.index;
    // cout<<"left="<<e.left->value.focus.x()<<",
    // "<<e.left->value.focus.y()<<endl;
    // cout<<"middle="<<node->value.focus.x()<<",
    // "<<node->value.focus.y()<<endl;
    // cout<<"right="<<e.right->value.focus.x()<<",
    // "<<e.right->value.focus.y()<<endl;
    DelaunayMesh->addFace(idx, vert_idx);

    // Vector3f zero_vec(0.0f, 0.0f, 0.0f);
    // edges_map[pair<int,int>(vert_idx(0),vert_idx(1))] = new VoronoiEdge();
    // edges_map[pair<int,int>(vert_idx(0),vert_idx(1))]->end_point = o;

    // edges_map[pair<int,int>(vert_idx(1),vert_idx(2))] = new VoronoiEdge();
    // edges_map[pair<int,int>(vert_idx(1),vert_idx(2))]->end_point = o;
    // if(edges_map.find(pair<int,int>(vert_idx(2),vert_idx(1)))!=edges_map.end()){
    //     centers.emplace_back(o);
    //     centers.emplace_back(edges_map[pair<int,int>(vert_idx(2),vert_idx(1))]->end_point);
    //     centers.emplace_back(zero_vec);
    // }
    // edges_map[pair<int,int>(vert_idx(2),vert_idx(0))] = new VoronoiEdge();
    // edges_map[pair<int,int>(vert_idx(2),vert_idx(0))]->end_point = o;
    // if(edges_map.find(pair<int,int>(vert_idx(0),vert_idx(2)))!=edges_map.end()){
    //     centers.emplace_back(o);
    //     centers.emplace_back(edges_map[pair<int,int>(vert_idx(0),vert_idx(2))]->end_point);
    //     centers.emplace_back(zero_vec);
    // }
    deleteEvents(node);
    if (node->lnode && node->rnode) {
        priority_queue<Event> tmp_q;
        int balanceFactor = node->diff();
        AVLNode *tmp = NULL;
        if (balanceFactor >= 0) {
            tmp = node->prev_node;
        } else {
            tmp = node->succ_node;
        }
        while (!events.empty()) {
            Event e = events.top();
            if (e.left == tmp) {
                e.left = node;
            }
            if (e.middle == tmp) {
                e.middle = node;
            }
            if (e.right == tmp) {
                e.right = node;
            }
            tmp_q.push(e);
            events.pop();
        }
        events = tmp_q;
    }
    pair<AVLNode *, AVLNode *> p = BeachLine->deleteParabola(node);

    addCircleEvent(p.first);
    // if(p.first)
    //     addCircleEvent(p.first->prev_node);
    addCircleEvent(p.second);
    // if(p.second)
    //     addCircleEvent(p.second->succ_node);
}

bool equal(priority_queue<Event> &a, priority_queue<Event> &b) {
    if (a.size() != b.size())
        return false;
    priority_queue<Event> tmp1 = a;
    priority_queue<Event> tmp2 = b;

    while (!tmp1.empty()) {
        Event e1 = tmp1.top();
        Event e2 = tmp2.top();
        if (e1.left == e2.left && e1.middle == e2.middle && e1.right == e2.right) {
            tmp1.pop();
            tmp2.pop();
        } else {
            return false;
        }
    }
    return true;
}

void Voronoi::generate(float guideline) {
    auto it = points_map.begin();
    int idx = 0;
    while (it != points_map.end()) {
        Vector3f e = it->first;
        if (e.y() < guideline)
            break;
        if (!events.empty() && events.top().lowest_y > e.y()) {
            processEvent(idx++);
        } else {
            processVertex(e, it->second);
            ++it;
        }
    }
    while (!events.empty()) {
        Vector3f e = it->first;
        priority_queue<Event> tmp_q = events;
        if (events.top().lowest_y >= guideline)
            processEvent(idx++);
        if (equal(tmp_q, events)) {
            break;
        }
    }
    node_list = BeachLine->updateBeachLine(guideline);
    DelaunayMesh->generateVoronoi(VoronoiMesh);
    // for(int i=0;i<node_list.size();++i){
    //     cout<<"node: "<<node_list[i]->value.focus.x()<<",
    //     "<<node_list[i]->value.focus.y()<<endl;
    // }
    // cout<<"end guideline"<<endl;
}

// void Voronoi::getPoints(GLFWwindow *window, int button, int action, int
// mods){
//     Vector3f pos;
//     int screenWidth, screenHeight ;
//     glfwGetWindowSize(window, &screenWidth, &screenHeight);
//     double clickPointX, clickPointY;
//     glfwGetCursorPos(window, &clickPointX, &clickPointY);
//     pair<double,double> curPos(0,0);
//     curPos.first = 2 * clickPointX - screenWidth;
// 	curPos.second = screenHeight - 2 * clickPointY;
//     if(action == GLFW_PRESS){
// 		switch(button){
// 			case GLFW_MOUSE_BUTTON_LEFT:
//             {
//                 pos = {curPos.first, curPos.second, 0.0f};
//                 cout<<"(x, y) = "<<curPos.first<<", "<<curPos.second<<endl;
//                 if(points_map.find(pos) == points_map.end())
//                     points_map.insert(pair<Vector3f,int>(pos,
//                     points_map.size()));
//                 else
//                     return;
// 				break;
//             }
// 			default:
// 				break;
// 		}
// 	}
// }

// void Voronoi::getBeachLine(GLFWwindow *window, double x, double y){
//     pair<double,double> curPos;
//     int screenWidth, screenHeight;
//     glfwGetWindowSize(window, &screenWidth, &screenHeight);
//     curPos.first = 2 * x - screenWidth;
// 	curPos.second = screenHeight - 2 * y;
//     edges_map.clear();
//     centers.clear();
//     node_list.clear();
//     //cout<<"(x, y) = "<<curPos.first<<", "<<curPos.second<<endl;
//     events = priority_queue<Event>();
//     delete BeachLine;
//     delete DelaunayMesh;
//     delete VoronoiMesh;
//     VoronoiMesh = new Mesh();
//     DelaunayMesh = new Mesh();
//     BeachLine = new AVL();
//     guideline = curPos.second;
//     generate(curPos.second);
// }

unsigned long long prev_timestamp = 0;
unsigned long long timestamp = 0;

void Voronoi::randomMovePoints() {
    //    int screenWidth = window->width();
    //    int screenHeight = window->height();

    srand((unsigned)time(NULL));
    auto now = chrono::system_clock::now();
    auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch()) % 1000;
    timestamp = ms.count();

    if (timestamp - prev_timestamp > (unsigned long long)20) {
        std::map<Eigen::Vector3f, int, VectorCmp> tmp_map;
        for (auto it = points_map.begin(); it != points_map.end(); ++it) {
            float x = rand() % 2 - 0.5f;
            float y = rand() % 2 - 0.5f;
            Vector3f pos = {it->first.x() + x, it->first.y() + y, 0.0f};
            if (tmp_map.find(pos) == tmp_map.end())
                tmp_map.insert(pair<Vector3f, int>(pos, tmp_map.size()));
            else
                continue;
        }
        points_map = tmp_map;
        prev_timestamp = timestamp;
    }
}

void Voronoi::improveMesh() {
    auto now = chrono::system_clock::now();
    auto ms = chrono::duration_cast<chrono::milliseconds>(now.time_since_epoch()) % 1000;
    timestamp = ms.count();

    if (timestamp - prev_timestamp > (unsigned long long)20) {
        genDVPair();
        DelaunayMesh->meshImprove(points_map);
        prev_timestamp = timestamp;
    }
}

// Voronoi *Voronoi::GLFWCallbackWrapper::static_voronoi = nullptr;

void Voronoi::resetRuntimeResource() {
    centers.clear();
    edges_map.clear();
    events = priority_queue<Event>();
    BeachLine.reset(new AVL());
    DelaunayMesh.reset(new PolygonMesh());
    VoronoiMesh.reset(new PolygonMesh());
}

void Voronoi::genDVPair() {
    resetRuntimeResource();
    auto it = points_map.begin();
    int idx = 0;
    while (it != points_map.end()) {
        Vector3f e = it->first;
        if (!events.empty() && events.top().lowest_y > e.y()) {
            processEvent(idx++);
        } else {
            processVertex(e, it->second);
            ++it;
        }
    }
    while (!events.empty()) {
        processEvent(idx++);
    }
    DelaunayMesh->meshFinalized();
    DelaunayMesh->generateVoronoi(VoronoiMesh);
}

void Voronoi::genDVPair(vector<Vector3f> &points) {
    cout << "before gen delaunay" << endl;
    resetRuntimeResource();
    int points_num = points.size();
    for (int i = 0; i < points_num; ++i) {
        points_record[i] = points[i];
        if (points_map.find(points[i]) == points_map.end())
            points_map.insert(pair<Vector3f, int>(points[i], i));
        else
            continue;
    }
    auto it = points_map.begin();
    int idx = 0;
    while (it != points_map.end()) {
        Vector3f e = it->first;
        if (!events.empty() && events.top().lowest_y > e.y()) {
            processEvent(idx++);
        } else {
            processVertex(e, it->second);
            ++it;
        }
    }
    while (!events.empty()) {
        processEvent(idx++);
    }
    cout << "before finalize" << endl;
    DelaunayMesh->meshFinalized();
    cout << "after finalize" << endl;
    DelaunayMesh->generateVoronoi(VoronoiMesh);
}

void Voronoi::genDelaunay(std::unordered_map<int, Eigen::Vector3f> &points) {
    resetRuntimeResource();
    for (auto it = points.begin(); it != points.end(); ++it) {
        int i = it->first;
        if (points_map.find(points[i]) == points_map.end())
            points_map.insert(pair<Vector3f, int>(points[i], i));
        else
            continue;
    }
    auto it = points_map.begin();
    int idx = 0;
    while (it != points_map.end()) {
        Vector3f e = it->first;
        if (!events.empty() && events.top().lowest_y > e.y()) {
            processEvent(idx++);
        } else {
            processVertex(e, it->second);
            ++it;
        }
    }
    while (!events.empty()) {
        processEvent(idx++);
    }
    while (!events.empty()) {
        processEvent(idx++);
    }
    DelaunayMesh->meshFinalized();
    DelaunayMesh->generateVoronoi(VoronoiMesh);
}

void Voronoi::reTriangularize(std::vector<int> &index) {
    if (!index.size())
        return;
    unique_ptr<Voronoi> voro = make_unique<Voronoi>();
    unordered_map<int, Vector3f> tmp_points;
    for (auto it = index.begin(); it != index.end(); ++it) {
        tmp_points[*it] = points_record[*it];
    }
    voro->genDelaunay(tmp_points);
    vector<vector<int>> &faces_index = voro->getDelaunay()->getFaceIndex();
    int size = faces_index.size();
    for (int i = 0; i < size; ++i) {
        int face_vertex_size = faces_index[i].size();
        if (face_vertex_size >= 3) {
            DelaunayMesh->addFace(faces_index[i]);
        }
    }
}

void Voronoi::applyConstrainEdges(std::unordered_set<UndirectedEdge, UndirectedEdge::Hash> &constrains_edges) {
    vector<vector<int>> &faces_index = DelaunayMesh->getFaceIndex();
    int size = faces_index.size();
    int i = 0;
    for (auto it = constrains_edges.begin(); it != constrains_edges.end(); ++it) {
        int u = it->u;
        int v = it->v;
        std::unordered_map<DirectedEdge, HalfEdgeEdge *, DirectedEdge::Hash> &edges = DelaunayMesh->getHalfEdges();
        if (edges.find(DirectedEdge(u, v)) != edges.end() || edges.find(DirectedEdge(v, u)) != edges.end()) {
            continue;
        }
        Vector3f v_u = DelaunayMesh->getVertices()[u]->position;
        Vector3f v_v = DelaunayMesh->getVertices()[v]->position;
        Vector3f dir = (v_v - v_u).normalized();
        v_u += 0.0001 * dir;
        v_v -= 0.0001 * dir;
        unordered_set<int> need_deleted_faces;
        for (int i = 0; i < size; ++i) {
            int face_vertex_size = faces_index[i].size();
            for (int j = 1; j < face_vertex_size - 1; ++j) {
                Vector3f v0 = DelaunayMesh->getVertices()[faces_index[i][0]]->position;
                Vector3f v1 = DelaunayMesh->getVertices()[faces_index[i][j]]->position;
                Vector3f v2 = DelaunayMesh->getVertices()[faces_index[i][j + 1]]->position;
                if (Utils::lineSegmentIntersectWithTriangle2D(v0.head<2>(), v1.head<2>(), v2.head<2>(), v_u.head<2>(),
                                                              v_v.head<2>())) {
                    need_deleted_faces.insert(i);
                    break;
                }
            }
        }
        for (auto face_it = need_deleted_faces.begin(); face_it != need_deleted_faces.end(); ++face_it) {
            int face_idx = *face_it;
            cout << "delete face idx=" << face_idx << endl;
            DelaunayMesh->deleteFace(face_idx);
        }
        cout << "start find boundry" << endl;
        std::vector<int> boundry_side1 = DelaunayMesh->findBoundryFromEndToEnd(u, v);
        cout << "boundry_side1=" << boundry_side1.size() << endl;
        reTriangularize(boundry_side1);
        std::vector<int> boundry_side2 = DelaunayMesh->findBoundryFromEndToEnd(v, u);
        cout << "boundry_side2=" << boundry_side2.size() << endl;
        reTriangularize(boundry_side2);
    }
    DelaunayMesh->meshFinalized();
}

void Voronoi::genRandomPoint(const Render::FrameBuffer &framebuffer, size_t number) {
    points_map.clear();
    int screenWidth = framebuffer.width();
    int screenHeight = framebuffer.height();
    srand((unsigned)time(NULL));
    for (int i = 0; i < number; ++i) {
        float x = (float)(rand() % (2 * screenWidth) - screenWidth);
        float y = (float)(rand() % (2 * screenHeight) - screenHeight);
        // cout<<"x="<<x<<",y="<<y<<endl;
        Vector3f pos = {x, y, 0.0f};
        if (points_map.find(pos) == points_map.end())
            points_map.insert(pair<Vector3f, int>(pos, points_map.size()));
        else
            continue;
    }
}

} // namespace Geometry
} // namespace Vernon
