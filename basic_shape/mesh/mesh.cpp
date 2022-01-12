#include "mesh.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

Vector3f ComputeNormal(Vector3f &p, vector<HalfEdgeEdge *> *edge_set){
    Vector3f normal(0.0,0.0,0.0);
    int n = edge_set->size();
    if(!n)
        return normal;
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


vector<int> &Mesh::getAdjacentVertex(int u, int v){
    vector<int> *adjacent_vert = new vector<int>();
    unordered_set<int> outer_edge;
    vector<HalfEdgeEdge *> *edge_set1 = getAllAdjacentEdge(u);
    vector<HalfEdgeEdge *> *edge_set2 = getAllAdjacentEdge(v);
    for(size_t i = 0; i < edge_set1->size(); ++i){
        int vertex_id = edge_set1->at(i)->vertex->vertex_id;
        if(vertex_id != v){
            outer_edge.insert(vertex_id);
            adjacent_vert->emplace_back(vertex_id);
        }
    }
    for(size_t i = 0; i < edge_set2->size(); ++i){
        int vertex_id = edge_set2->at(i)->vertex->vertex_id;
        if(outer_edge.find(vertex_id) == outer_edge.end() && vertex_id != u){
            outer_edge.insert(vertex_id);
            adjacent_vert->emplace_back(vertex_id);
        }
    }
    return *adjacent_vert;
}
void Mesh::loadObjectFile(std::string &objFilePath){
    ifstream file(objFilePath);
    if(!file.is_open()){
        cerr<<"object file "<<objFilePath<<" open failed"<<endl;
        return;
    }
    int normal_idx = 0;
    int texture_idx = 0;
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
                HalfEdgeVertex *vert = new HalfEdgeVertex(max_vert_idx, point);
                vertex_map[max_vert_idx++] = vert;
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
                addFace(max_face_idx++, idx);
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
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        updateErrorMap(i, getAllAdjacentEdge(i));
    }
    for(auto it = edge_map.begin(); it != edge_map.end(); ++it){
        int u = it->first.first;
        int v = it->first.second;
        EdgePair edgePair(u, v);
        if(edge_pair.find(edgePair) == edge_pair.end()){
            updateEdgePair(edgePair);
            edge_pair.insert(edgePair);
            vector<int> adjacent_vert = getAdjacentVertex(u, v);
            quadric_error.insert({edgePair, adjacent_vert});
            //cout<<"error="<<error<<endl;
        }
    }
}

vector<HalfEdgeEdge *> *Mesh::getAllAdjacentEdge(int index){
    HalfEdgeVertex *vertex = vertex_map[index];
    HalfEdgeEdge *edge = vertex->edge;
    vector<HalfEdgeEdge *> *edge_set = new vector<HalfEdgeEdge *>();
    if(!edge)
        return edge_set;
    do{
//        if(edge->pair == NULL){
//            cout<<"need fix"<<endl;
//            fixEdge(edge, index);
//        }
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

void Mesh::boundryEdgeRepair(HalfEdgeEdge *edge, int index){
    HalfEdgeVertex *vert0 = vertex_map[index];
    HalfEdgeVertex *vert1 = edge->vertex;
    vert0->isBoundary = true;
    int u = vert0->vertex_id;
    int v = vert1->vertex_id;
    HalfEdgeEdge *new_edge = nullptr;
    if(edge_map.find(pair<int,int>(v,u)) != edge_map.end()){
        new_edge = edge_map[pair<int,int>(v,u)];
    }else{
        new_edge = new HalfEdgeEdge(vert0);
        new_edge->isBoundary = true;
        edge_map[pair<int,int>(v,u)]=new_edge;
        edge_map[pair<int,int>(v,u)]->pair=edge_map[pair<int,int>(u,v)];
        edge_map[pair<int,int>(u,v)]->pair=edge_map[pair<int,int>(v,u)];
    }
    HalfEdgeEdge *tmp_edge = new_edge;
    while(tmp_edge->pair){
        HalfEdgeEdge *tmp = tmp_edge->pair->next;
        if(tmp == NULL){
            tmp_edge->pair->next = new_edge;
            return;
        }
        if(tmp->isBoundary == true)
            break;
        tmp_edge = tmp;
    }
    boundryEdgeRepair(tmp_edge, v);
    tmp_edge->pair->next = new_edge;
}

HalfEdgeEdge *getEndEdge(HalfEdgeEdge *edge){
    HalfEdgeEdge *tmp = edge;
    HalfEdgeEdge *prev_edge = edge;
    do{
        prev_edge = tmp;
        tmp = tmp->next;
    }while(tmp!=NULL&&tmp!=edge);
    return prev_edge;
}

void Mesh::addFace(int idx, vector<int> &vert_idx){
    int size = vert_idx.size();
    int i = 0;
    HalfEdgeFace *face = nullptr;
    vector<HalfEdgeEdge *> end_edge_vector;
    while(i < size){
        int u = vert_idx[i];
        int v = vert_idx[(i + 1) % size];
        HalfEdgeVertex *vertex0 = vertex_map[u];
        HalfEdgeVertex *vertex1 = vertex_map[v];
        HalfEdgeEdge *edge = nullptr;
        auto it = edge_map.find(pair<int,int>(u, v));
        if(it != edge_map.end()){
            if(it->second->face != nullptr){
                cout<<" edge exist" <<endl;
                return;
            }
            edge = edge_map[pair<int,int>(u, v)];
            edge_map[pair<int,int>(u, v)]->isBoundary = false;
            vertex_map[u]->isBoundary = false;
            vertex_map[v]->isBoundary = false;
            HalfEdgeEdge *end_edge = getEndEdge(edge);
            end_edge_vector.emplace_back(end_edge);

        }else{
            edge = new HalfEdgeEdge(vertex1);
        }
        edge_map[pair<int,int>(u, v)] = edge;
        vertex0->edge = edge;
        if(i == 0){
            face = new HalfEdgeFace(idx, edge_map[pair<int,int>(u, v)]);
            face_map[idx] = face;
        }
        edge_map[pair<int,int>(u, v)]->face = face;
        ++i;
    }
    for(i = 0; i < end_edge_vector.size(); ++i)
        end_edge_vector[i]->next = NULL;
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
    for(i = 0; i < size; ++i){
        int index = vert_idx[i];
        HalfEdgeVertex *vertex = vertex_map[index];
        HalfEdgeEdge *edge = vertex->edge;
        do{
            while(edge->pair == NULL){
                //cout<<"4"<<endl;
                boundryEdgeRepair(edge, index);
            }
            while(edge->pair->next == NULL){
                //cout<<"3"<<endl;
                boundryEdgeRepair(edge, index);
            }
            edge = edge->pair->next;
        }while(edge!=vertex->edge);
    }
    //ComputeVertexNormal();
}

void Mesh::updateErrorMap(int idx, vector<HalfEdgeEdge *> *edge_set){
    Matrix4f Q = Matrix4f::Zero();
    Vector3f pos = vertex_map[idx]->position;
    int m = edge_set->size();
    for(int j = m - 1; j >= 0; --j){
        if(edge_set->at(j)->face != NULL){
            Vector3f normal = edge_set->at(j)->face->normal;
            float d = -(normal.x() * pos.x() + normal.y() * pos.y() + normal.z() * pos.z());
            Vector4f p(normal.x(), normal.y(), normal.z(), d);
            //cout << "a, b, c, d = " << normal.x() <<", "<< normal.y() << ", " << normal.z() << "," << d << endl;
            Q += p * p.transpose();
        }
    }
    error_map[idx] = Q;
}

void Mesh::updateEdgePair(EdgePair &ep){
    Matrix4f Q = error_map[ep.u] + error_map[ep.v];
    Vector4f b(0.0f ,0.0f, 0.0f, 1.0f);
    Matrix4f Q_differential = Q;
    Q_differential(3,0) = 0.0f;
    Q_differential(3,1) = 0.0f;
    Q_differential(3,2) = 0.0f;
    Q_differential(3,3) = 1.0f;
    Vector4f v_bar = Q_differential.householderQr().solve(b);
    float error = v_bar.transpose() * Q * v_bar;
    ep.error = error;
    ep.newPos = Vector3f(v_bar.x(), v_bar.y(), v_bar.z());
}

void Mesh::updateQuadricError(int idx){
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(idx);
    for(size_t i = 0; i<edge_set->size();++i){
        auto it = edge_pair.find(EdgePair(idx, edge_set->at(i)->vertex->vertex_id));
        vector<int> adjacent_vert = getAdjacentVertex(idx, edge_set->at(i)->vertex->vertex_id);
        if(it == edge_pair.end()){
            EdgePair ep(idx, edge_set->at(i)->vertex->vertex_id);
            updateErrorMap(idx, edge_set);
            updateEdgePair(ep);
            quadric_error.insert({ep, adjacent_vert});
        }else{
            EdgePair ep = *it;
            auto quadric_it = quadric_error.find(ep);
            updateErrorMap(idx, edge_set);
            updateEdgePair(ep);
            quadric_error.erase(quadric_it);
            quadric_error.insert({ep, adjacent_vert});

        }
    }
}

void Mesh::deleteQuadricError(int idx){
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(idx);
    for(size_t i = 0; i<edge_set->size();++i){
        auto it = edge_pair.find(EdgePair(idx, edge_set->at(i)->vertex->vertex_id));
        EdgePair ep = *it;
        quadric_error.erase(ep);
    }
}

void Mesh::edgeContraction(int u, int v, Vector3f &newPos, vector<int> &adjacent_vert){
    deleteVertex(v);
    vertex_map[u]->position= newPos;
    for(size_t i = 0; i < adjacent_vert.size(); ++i){
        int tmp_u = adjacent_vert[i];
        int tmp_v = adjacent_vert[(i + 1) % adjacent_vert.size()];
        if(edge_map[pair<int,int>(v, u)]->face){
            vector<int> vert_idx(3, 0);
            vert_idx[0] = u;
            vert_idx[1] = tmp_v;
            vert_idx[2] = tmp_u;
            addFace(edge_map[pair<int,int>(tmp_v, tmp_u)]->face->face_id, vert_idx);
        }
    }
    for(size_t i = 0; i < adjacent_vert.size(); ++i){
        int tmp_u = adjacent_vert[i];
        updateQuadricError(tmp_u);
    }
    updateQuadricError(u);
    deleteQuadricError(v);
}

void Mesh::genLOD(int level){
    int n = vertex_map.size();
    if(level >= n)
        return;
//    for(auto it = quadric_error.begin(); it != quadric_error.end(); ++it){
//        cout<<"error: "<<it->first.error<<endl;
//    }
    for(int k = 0; k < level; ++k){
        auto it = quadric_error.begin();
        Vector3f newPos = it->first.newPos;
        edgeContraction(it->first.u, it->first.v, newPos, it->second);
    }
}

void Mesh::deleteVertex(int idx){
    HalfEdgeVertex *vert = vertex_map[idx];
    vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(idx);
    for(size_t i = 0; i < edge_set->size(); ++i){
        HalfEdgeFace *face = edge_set->at(i)->face;
        HalfEdgeEdge *edge = edge_set->at(i);
        HalfEdgeEdge *tmp = edge;
        vector<HalfEdgeEdge *> edge_vector;
        do{
            edge_vector.emplace_back(edge);
            edge = edge->next;
        }while(tmp != edge);
        int u = idx;
        for(size_t j = 0; j < edge_vector.size(); ++j){
            edge_map.erase(pair<int,int>(u, edge_vector[j]->vertex->vertex_id));
            u = edge_vector[j]->vertex->vertex_id;
            delete edge_vector[j];
        }
        face_map.erase(face->face_id);
        delete face;
    }
    vertex_map.erase(idx);
    delete vert;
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
