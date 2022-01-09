#include "mesh.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

Vector3f ComputeNormal(Vector3f &p, vector<HalfEdgeEdge *> *edge_set){
    Vector3f normal(0.0,0.0,0.0);
    int n = edge_set->size();
    for(int i = n-1; i >= 0; --i){
        if(edge_set->at(i)->face != NULL){
            Vector3f direction0 = edge_set->at(i)->vertex->position - p;
            Vector3f direction1 = edge_set->at(i)->next->vertex->position - p;
            edge_set->at(i)->face->normal = direction0.cross(direction1).normalized();
            normal += edge_set->at(i)->face->normal;
        }
    }
    normal /= n;
    return normal.normalized();
}

float voronoiAreaCompute(vector<HalfEdgeEdge *> *edge_set, Vector3f &p){
    int n = edge_set->size();
    float A_mixed = 0.0f;
    for(int i = 0; i < n; ++i){
        Vector3f c = edge_set->at(i)->vertex->position - p;
        Vector3f b = edge_set->at(i)->next->vertex->position - p;
        Vector3f a = edge_set->at(i)->next->vertex->position - edge_set->at(i)->vertex->position;
        float S = sqrtf(c.lpNorm<2>()*b.lpNorm<2>() - c.dot(b) * c.dot(b)) /2.0;
        float cot_B = a.dot(-c)/sqrtf(a.lpNorm<2>()*c.lpNorm<2>() - a.dot(-c) * a.dot(-c));
        float cot_C = -a.dot(-b)/sqrtf(a.lpNorm<2>()*b.lpNorm<2>() - (-a).dot(-b) * (-a).dot(-b));
        if(b.dot(c)<0){
            A_mixed += S/2.0;
        }else{
            if(a.dot(-c)>=0&&(-a).dot(-b)>=0){
                float A = (c.lpNorm<2>()*cot_B+b.lpNorm<2>()*cot_C)/8.0f;
                A_mixed += A;
            }else
                A_mixed += S/4.0;
        }
    }
    return A_mixed;
}

void Mesh::render(QOpenGLWidget *window, QOpenGLShaderProgram &shader){

    int screenWidth = window->width();
    int screenHeight = window->height();

	unsigned int VBO,VAO;
	glGenVertexArrays(1,&VAO);
	glGenBuffers(1,&VBO);
	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER,VBO);
    int n = face_map.size();
    for(int i = 0; i < n; ++i){
        vector<GLfloat> vertex_data;
        HalfEdgeFace *face = face_map[i];
        HalfEdgeEdge *edge = face->edge;
        do{
            edge = edge->next;
            vertex_data.emplace_back(edge->vertex->position(0));
            vertex_data.emplace_back(edge->vertex->position(1));
            vertex_data.emplace_back(edge->vertex->position(2));
            vertex_data.emplace_back(edge->vertex->normal(0));
            vertex_data.emplace_back(edge->vertex->normal(1));
            vertex_data.emplace_back(edge->vertex->normal(2));
        }while(edge!=face->edge);
        //cout<<vertex_data.size()/6<<endl;
        glBufferData(GL_ARRAY_BUFFER,vertex_data.size() * sizeof(GLfloat),vertex_data.data(),GL_STATIC_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)(3*sizeof(float)));
        glEnableVertexAttribArray(1);
        //glDrawArrays(GL_TRIANGLES,0,3);
        //glDrawArrays(GL_TRIANGLES, 0, vertex_data.size()/6);
        glDrawArrays(GL_LINE_LOOP, 0, vertex_data.size()/6);
    }
	glDeleteVertexArrays(1,&VAO);
	glDeleteBuffers(1,&VBO);
}

void Mesh::loadObjectFile(std::string &objFilePath){
    ifstream file(objFilePath);
    if(!file.is_open()){
        cerr<<"object file "<<objFilePath<<" open failed"<<endl;
        return;
    }
    int vertex_idx = 0;
    int normal_idx = 0;
    int texture_idx = 0;
    int face_idx = 0;
    string line;
    while(getline(file, line)){
        string value;
        stringstream ss(line);
        if(ss>>value){
            if(value == "v"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                HalfEdgeVertex *vert = new HalfEdgeVertex(vertex_idx, point);
                vertex_map[vertex_idx++] = vert;
                uv_map.position.emplace_back(point);
            }else if(value == "vn"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                vertex_map[normal_idx++]->normal = point;
            }else if(value == "vt"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                VectorXf tex(i);
                for(int k=0;k<i;++k){
                    tex(k) = point(k);
                }
                vertex_map[texture_idx++]->tex = tex;
                uv_map.texture.emplace_back(tex);
            }else if(value == "f"){
                vector<int> idx;
                while(ss>>value){
                    idx.emplace_back(stoi(value)-1);
                }
                addFace(face_idx++, idx);
            }else if(value == "#"){
                continue;
            }else{
                cerr<<"keyword "<<value<<" do not support yet"<<endl;
                continue;
            }
        }
    }
    file.close();
    ComputeVertexNormal();
}

void Mesh::fixEdge(HalfEdgeEdge *edge, int index){
    HalfEdgeVertex *vert0 = vertex_map[index];
    HalfEdgeVertex *vert1 = edge->vertex;
    vert0->isBoundary = true;
    int u = vert0->vertex_id;
    int v = vert1->vertex_id;
    HalfEdgeEdge *new_edge = new HalfEdgeEdge(vert0);
    edge_map[pair<int,int>(v,u)]=new_edge;
    edge_map[pair<int,int>(v,u)]->pair=edge_map[pair<int,int>(u,v)];
    edge_map[pair<int,int>(u,v)]->pair=edge_map[pair<int,int>(v,u)];
    HalfEdgeEdge *tmp_edge = new_edge;
    while(tmp_edge->pair){
        HalfEdgeEdge *tmp = tmp_edge->pair->next;
        if(tmp == NULL){
            tmp_edge->pair->next = new_edge;
            return;
        }
        tmp_edge = tmp;
    }
    fixEdge(tmp_edge, v);
    tmp_edge->pair->next = new_edge;
}

vector<HalfEdgeEdge *> *Mesh::getAllAdjacentEdge(int index){
    HalfEdgeVertex *vertex = vertex_map[index];
    HalfEdgeEdge *edge = vertex->edge;
    vector<HalfEdgeEdge *> *edge_set = new vector<HalfEdgeEdge *>();
    do{
        if(edge->pair==NULL){
            fixEdge(edge, index);
        }
        edge = edge->pair->next;
        edge_set->emplace_back(edge);
    }while(edge!=vertex->edge);
    return edge_set;
}

void Mesh::MeanCurvature(int mode){
    switch(mode){
        case LaplaceBeltrami:
            LaplaceBeltramiCompute();
        case GaussBonnet:
            GaussBonnetCompute();
        default:
            cerr<<"unknown mode"<<endl;
            break;
    }
}

void Mesh::ComputeVertexNormal(){
    if(vertex_map.size() < 3)
        return;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        Vector3f normal = ComputeNormal(it->second->position, getAllAdjacentEdge(i));

        vertex_map[i]->normal = normal;
    }

}

void Mesh::addVertex(int idx, Eigen::Vector3f &vert){
    HalfEdgeVertex *vertex = new HalfEdgeVertex(idx, vert);
    vertex_map[idx] = vertex;
}

bool Mesh::faceExist(vector<int> &vert_idx){
    int i = 0;
    int size = vert_idx.size();
    while(i < size){
        int u = vert_idx[i];
        int v = vert_idx[(i + 1) % size];
        if(edge_map.find(pair<int,int>(u, v)) == edge_map.end())
            break;
        ++i;
    }
    if(i == size)
    {
        cout<<"dup face"<<endl;
        return true;
    }
    return false;
}

void Mesh::addFace(int idx, vector<int> &vert_idx){
    int size = vert_idx.size();
    int i = 0;
    HalfEdgeFace *face = nullptr;
    if(!faceExist(vert_idx)){
        while(i < size){
            int u = vert_idx[i];
            int v = vert_idx[(i + 1) % size];
            HalfEdgeVertex *vertex0 = vertex_map[u];
            HalfEdgeVertex *vertex1 = vertex_map[v];
            edge_map[pair<int,int>(u, v)] = new HalfEdgeEdge(vertex1);
            vertex0->edge = edge_map[pair<int,int>(u, v)];
            if(i == 0){
                face = new HalfEdgeFace(idx, edge_map[pair<int,int>(u, v)]);
                face_map[idx] = face;
            }
            edge_map[pair<int,int>(u, v)]->face = face;
            ++i;
        }
        i = 0;
        while(i < size){
            int u = vert_idx[i];
            int v = vert_idx[(i + 1) % size];
            int w = vert_idx[(i + 2) % size];
            edge_map[pair<int,int>(u, v)]->next = edge_map[pair<int,int>(v, w)];
            if(edge_map.find(pair<int,int>(v, u)) != edge_map.end()){
                edge_map[pair<int,int>(u, v)]->pair = edge_map[pair<int,int>(v, u)];
                edge_map[pair<int,int>(v, u)]->pair = edge_map[pair<int,int>(u, v)];
            }
            ++i;
        }
    }
}


void Mesh::genLOD(int level){
    int n = vertex_map.size();
    if(level >= n)
        return;
    unordered_map<int, Matrix4f> error_map;
    for(int i = 0; i < n; ++i){
        vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
        int m = edge_set->size();
        Vector3f pos = vertex_map[i]->position;
        Vector4f v(pos.x(), pos.y(), pos.z(), 1.0f);
        Matrix4f Q = Matrix4f::Zero();
        for(int j = m - 1; j >= 0; --j){
            if(edge_set->at(j)->face != NULL){
                Vector3f normal = edge_set->at(j)->face->normal;
                float d = -(normal.x() * pos.x() + normal.y() * pos.y() + normal.z() * pos.z());
                Vector4f p(normal.x(), normal.y(), normal.z(), d);
                cout << "a, b, c, d = " << normal.x() <<", "<< normal.y() << ", " << normal.z() << "," << d << endl;
                Q += p * p.transpose();
            }
        }
        error_map[i] = Q;
    }
//    for(auto it = edge_map.begin(); it != edge_map.end(); ++it){
//        Matrix4f Q = error_map[it->first.first] + error_map[it->first.second];
//        Vector4f b(0.0f ,0.0f, 0.0f, 1.0f);
//        Vector4f v_bar = Q.inverse() * b;
//        float error = v_bar.transpose() * Q * v_bar;
//        quadric_error.push(error);
//    }
//    while(!quadric_error.empty()){
//        cout<<"error: "<<quadric_error.top()<<endl;
//        quadric_error.pop();
//    }
}

void Mesh::smooth(float lambda, int times){
    unordered_map<int, HalfEdgeVertex *> newpos = vertex_map;
    for(int k = 0; k < times; ++k){
        LaplaceBeltramiCompute();
        //int n = vertex_map.size();
        for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
            int i = it->first;
            if(!vertex_map[i]->isBoundary){
                newpos[i]->position = vertex_map[i]->position + lambda * vertex_map[i]->dir;
                //cout<<newpos[j](0)<<" "<<newpos[j](1)<<" "<<newpos[j](2)<<endl;
            }
        }
        for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
            int i = it->first;
            if(!vertex_map[i]->isBoundary){
                vertex_map[i]->position = newpos[i]->position;
            }
        }
    }
    ComputeVertexNormal();
}

void Mesh::globalSmooth(int mode){
    int boundry_count=0;
    int index = 0;
    unordered_map<int,int> vertex_to_index;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(vertex_map[i]->isBoundary)
            ++boundry_count;
        else{
            vertex_to_index[i] = index;
            ++index;
        }
    }
    int sz = vertex_map.size() - boundry_count;
    Eigen::VectorXf delta_x = VectorXf::Zero(sz);
    Eigen::VectorXf delta_y = VectorXf::Zero(sz);
    Eigen::VectorXf delta_z = VectorXf::Zero(sz);
    SparseMatrix<float> L(sz,sz);

    vector<Triplet<float>> coefficients;
    index = 0;
    map<pair<int,int>,float>  L_value;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int n = edge_set->size();
            for(int k = 0; k < n; ++k){
                float wij = 1.0f/n;
                if(mode == CotangentWeight){
                    HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                    Vector3f right_vec = vertex_map[i]->position - edge_set->at(k)->next->vertex->position;
                    Vector3f left_vec = vertex_map[i]->position - neighbor->vertex->position;
                    Vector3f left_vec_pair = neighbor->next->vertex->position - neighbor->vertex->position;
                    Vector3f right_vec_pair = edge_set->at(k)->vertex->position - edge_set->at(k)->next->vertex->position;
                    float cos_alpha = left_vec.dot(left_vec_pair);
                    float cos_beta = right_vec.dot(right_vec_pair);
                    float sin_alpha = left_vec.cross(left_vec_pair).norm();
                    float sin_beta = right_vec.cross(right_vec_pair).norm();
                    wij = cos_alpha/sin_alpha +  cos_beta/sin_beta;
                }
                L_value[pair<int,int>(index,index)] += wij;
                if(edge_set->at(k)->vertex->isBoundary){
                    delta_x(index) += uv_map.position[edge_set->at(k)->vertex->vertex_id](0)*wij;
                    delta_y(index) += uv_map.position[edge_set->at(k)->vertex->vertex_id](1)*wij;
                    delta_z(index) += uv_map.position[edge_set->at(k)->vertex->vertex_id](2)*wij;
                }else{
                    int col = vertex_to_index[edge_set->at(k)->vertex->vertex_id];
                    L_value[pair<int,int>(index,col)] -= wij;
                }
            }
            ++index;
        }
    }
    for(auto it = L_value.begin(); it != L_value.end(); ++it){
        float val = it->second;
        coefficients.emplace_back(Triplet<float>(it->first.first, it->first.second, val));
    }
    L.setFromTriplets(coefficients.begin(), coefficients.end());
    SparseLU<SparseMatrix<float>> SolverSparse;
    SolverSparse.compute(L);
    VectorXf vx= SolverSparse.solve(delta_x);
    VectorXf vy= SolverSparse.solve(delta_y);
    VectorXf vz= SolverSparse.solve(delta_z);

    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            index = vertex_to_index[i];
            Vector3f newpos(vx(index),vy(index),vz(index));
            vertex_map[i]->position = newpos;
        }else{
            vertex_map[i]->position = uv_map.position[i];
        }
    }
    ComputeVertexNormal();
}

void Mesh::smooth(int level, bool is_global){
    if(is_global)
        globalSmooth(CotangentWeight);
    else
        smooth(0.01, level);
}

vector<HalfEdgeVertex *> *Mesh::getMeshBoundry(int index){
    vector<HalfEdgeVertex *> *vertex_set = new vector<HalfEdgeVertex *>();
    HalfEdgeVertex *vertex = vertex_map[index];
    do{
        HalfEdgeEdge *edge = vertex->edge;
        while(edge->face != NULL){
            edge = edge->pair->next;
        }
        vertex = edge->vertex;
        vertex_set->emplace_back(vertex);
    }while(vertex != vertex_map[index]);
    return vertex_set;
}

void Mesh::getUVMap(int mode){
    vector<HalfEdgeVertex *> *vertex_set = nullptr;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(vertex_map[i]->isBoundary){
            vertex_set = getMeshBoundry(i);
            break;
        }
    }
    if(!vertex_set){
        cerr << "not support closed-mesh yet" << endl;
        return;
    }
    float boundryLen = 0.0f;
    vector<float> length;
    int n = vertex_set->size();
    for(int i = 0; i < n; ++i){
        int cur_pos = i;
        int next_pos =(i + 1) % n;
        HalfEdgeVertex *v0 = vertex_set->at(cur_pos);
        HalfEdgeVertex *v1 = vertex_set->at(next_pos);

        float len = (v1->position - v0->position).norm();
        boundryLen += len;
        length.emplace_back(boundryLen);
    }
    float scale_value = 4.0f/boundryLen;
    int k = length.size();
    for(int i = 0; i < k; ++i){
        int idx = vertex_set->at(i)->vertex_id;
        if(length[i] * scale_value <= 1.0f){
            uv_map.position[idx] = {0.0f, length[i] * scale_value, 0.0f};
        }else if(length[i] * scale_value<=2.0f){
            uv_map.position[idx] =  {length[i] * scale_value - 1.0f, 1.0f, 0.0f};
        }else if(length[i] * scale_value<=3.0f){
            uv_map.position[idx] =  {1.0f, 3.0 - length[i] * scale_value, 0.0f};
        }else{
            uv_map.position[idx] =  {4.0f - length[i] * scale_value, 0.0f, 0.0f};
        }
    }

    globalSmooth(mode);
}

void Mesh::LaplaceBeltramiCompute(){
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            float voronoi_area = voronoiAreaCompute(edge_set, vertex_map[i]->position);
            //cout<<voronoi_area<<endl;
            int n = edge_set->size();
            vertex_map[i]->curvate = 0.0f;
            Vector3f sum(0.0f, 0.0f, 0.0f);
            for(int k = 0; k < n; ++k){
                Vector3f PQ = edge_set->at(k)->vertex->position - vertex_map[i]->position;
                HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                Vector3f right_vec = vertex_map[i]->position - edge_set->at(k)->next->vertex->position;
                Vector3f left_vec = vertex_map[i]->position - neighbor->vertex->position;
                Vector3f left_vec_pair = neighbor->next->vertex->position - neighbor->vertex->position;
                Vector3f right_vec_pair = edge_set->at(k)->vertex->position - edge_set->at(k)->next->vertex->position;
                float cos_alpha = left_vec.dot(left_vec_pair);
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_alpha = left_vec.cross(left_vec_pair).norm();
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                sum += PQ*(cos_alpha/sin_alpha +  cos_beta/sin_beta);
                //cout<<"alpha="<<tanf(alpha)<<",beta="<<tanf(beta)<<endl;
                vertex_map[i]->curvate += PQ.norm()*(cos_alpha/sin_alpha +  cos_beta/sin_beta);
            }
            vertex_map[i]->curvate /= 2.0*voronoi_area;
            vertex_map[i]->dir = sum;///(4.0*voronoi_area);
            //cout<<obj.vertex_map[j]->curvate<<endl;
        }
    }
}

void Mesh::GaussBonnetCompute(){
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            float voronoi_area = voronoiAreaCompute(edge_set, vertex_map[i]->position);
            //cout<<voronoi_area<<endl;
            int n = edge_set->size();
            float sum = 0.0f;
            for(int k = 0; k < n; ++k){
                Vector3f left_vec = edge_set->at(k)->vertex->position - vertex_map[i]->position;
                Vector3f right_vec = edge_set->at(k)->next->vertex->position - vertex_map[i]->position;
                //Vector3f PQ = edge_set->at(k)->vertex->position - vertex_map[i]->position;
                float theta = acosf(left_vec.dot(right_vec)/(left_vec.norm()*right_vec.norm()));
                sum += theta;
            }
            vertex_map[i]->curvate = (2*M_PI - sum)/voronoi_area;
        }
    }
}

bool circle(Vector3f &a, Vector3f &b, Vector3f &c, Vector3f &o)
{
    // Check that bc is a "right turn" from ab.
    if ((b.x()-a.x())*(c.y()-a.y()) - (c.x()-a.x())*(b.y()-a.y()) > 0)
        return false;

    // Algorithm from O'Rourke 2ed p. 189.
    float A = b.x() - a.x();
    float B = b.y() - a.y();
    float C = c.x() - a.x();
    float D = c.y() - a.y();
    float E = A*(a.x()+b.x()) + B*(a.y()+b.y());
    float F = C*(a.x()+c.x()) + D*(a.y()+c.y());
    float G = 2*(A*(c.y()-b.y()) - B*(c.x()-b.x()));

    if (G == 0) return false;  // Points are co-linear.

    // Point o is the center of the circle.
    o.x() = (D*E-B*F)/G;
    o.y() = (A*F-C*E)/G;
    o.z() = 0.0f;

    return true;
}

void Mesh::generateVoronoi(Mesh *voronoi){
    ComputeVertexNormal();
    int n = vertex_map.size();
    if(n < 3)
        return;
    std::map<Eigen::Vector3f, int, VectorCmp> vertex_set;
    int idx = 0;
    int face_idx = 0;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int m = edge_set->size();
            if(m != 0){
                vector<int> tmp;
                for(int j = m - 1; j >= 0; --j){
                    HalfEdgeVertex *v = edge_set->at(j)->vertex;
                    int u_idx = ((j-1)<0)?m-1:j-1;
                    HalfEdgeVertex *u = edge_set->at(u_idx)->vertex;
                    Vector3f o;
                    int v_id;
                    if(circle(vertex_map[i]->position, u->position, v->position, o)){
                        if(vertex_set.find(o) == vertex_set.end()){
                            voronoi->addVertex(idx, o);
                            v_id = idx;
                            ++idx;
                        }else{
                            v_id = vertex_set[o];
                        }
                        tmp.emplace_back(v_id);
                    }
                }
                voronoi->addFace(face_idx++, tmp);
            }
        }
    }
    voronoi->ComputeVertexNormal();
}

void Mesh::meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map){
    ComputeVertexNormal();
    int n = vertex_map.size();
    if(n < 3)
        return;
    vector<Vector3f> new_vertex(n, Vector3f(0.0f, 0.0f, 0.0f));
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int m = edge_set->size();
            Vector3f gravity(0.0f, 0.0f, 0.0f);
            float S_sum = 0;
            for(int j = 0; j < m; ++j){
                Vector3f A = vertex_map[i]->position;
                Vector3f B = edge_set->at(j)->vertex->position;
                Vector3f C = edge_set->at(j)->next->vertex->position;
                Vector3f tri_gravity = (A+B+C)/3.0f;
                Vector3f c = B - A;
                Vector3f b = A - C;
                float S = b.cross(c).norm()/2.0;
                gravity += S * tri_gravity;
                S_sum += S;
            }
            new_vertex[i] = gravity / S_sum;
        }else{
            new_vertex[i] = vertex_map[i]->position;
        }
    }
    points_map.clear();
    for(int i = 0; i < n; ++i){
        if(points_map.find(new_vertex[i])==points_map.end())
            points_map.insert(pair<Vector3f,int>(new_vertex[i], points_map.size()));
    }
}

void Mesh::scalePoints(int width, int height){
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        vertex_map[i]->position(0) /= width;
        vertex_map[i]->position(1) /= height;
    }
}
