#include "mesh.h"
#include <fstream>
#include <iostream>
using namespace std;
using namespace Eigen;

void Mesh::addFace(int idx, MeshInfo &obj){
    if(obj.face_map.find(idx)!=obj.face_map.end()){
        return;
    }
    int i = 0;
    int n = obj.face_index[idx].size();
    VectorXi vert_idx(n);
    for(i=0;i<n;++i)
        vert_idx(i) = obj.face_index[idx](i);
    i = 0;
    HalfEdgeFace *face;
    int size = vert_idx.size();
    while(i<size){
        HalfEdgeVertex *vertex0;
        HalfEdgeVertex *vertex1;
        int u = vert_idx(i);
        int v = vert_idx((i+1)%size);
        if(obj.vertex_map.find(u)==obj.vertex_map.end()){
            vertex0 = new HalfEdgeVertex(u, obj.position[u]);
            obj.vertex_map[u] = vertex0;
        }else
            vertex0 = obj.vertex_map[u];
        
        if(obj.vertex_map.find(v)==obj.vertex_map.end()){
            vertex1 = new HalfEdgeVertex(v, obj.position[v]);
            obj.vertex_map[v] = vertex1;
        }else
            vertex1 = obj.vertex_map[v];
        
        obj.edge_map[pair<int,int>(u,v)] = new HalfEdgeEdge(vertex1);
        vertex0->edge = obj.edge_map[pair<int,int>(u,v)];
        if(i==0)
            face = new HalfEdgeFace(idx, obj.edge_map[pair<int,int>(u,v)]);
        obj.edge_map[pair<int,int>(u,v)]->face = face;
        ++i;
    }
    i = 0;
    while(i<size){
        int u = vert_idx(i);
        int v = vert_idx((i+1)%size);
        int w = vert_idx((i+2)%size);
        obj.edge_map[pair<int,int>(u,v)]->next = obj.edge_map[pair<int,int>(v,w)];
        if(obj.edge_map.find(pair<int,int>(v,u))!=obj.edge_map.end()){
            obj.edge_map[pair<int,int>(u,v)]->pair = obj.edge_map[pair<int,int>(v,u)];
            obj.edge_map[pair<int,int>(v,u)]->pair = obj.edge_map[pair<int,int>(u,v)];
        }
        ++i;
    }
}

void Mesh::loadObjectFile(string &objFilePath){
    ifstream file(objFilePath);
    if(!file.is_open()){
        cerr<<"object file "<<objFilePath<<" open failed"<<endl;
        return;
    }
    MeshInfo obj;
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
                obj.position.emplace_back(point);
            }else if(value == "vn"){
                Vector3f point;
                int i = 0;
                while(ss>>value){
                    point(i++)=stof(value);
                }
                obj.normal.emplace_back(point);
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
                obj.texture.emplace_back(tex);
            }else if(value == "f"){
                Vector3i idx;
                int i = 0;
                while(ss>>value){
                    idx(i++)=stoi(value)-1;
                }
                obj.face_index.emplace_back(idx);
            }else if(value == "#"){
                continue;
            }else{
                cerr<<"keyword "<<value<<" do not support yet"<<endl;
                return;
            }
        }
    }
    file.close();
    // cout<<"triangle pos:"<<endl;
    // for(int i=0;i<obj.position.size();++i){
    //     cout<<obj.position[i](0)<<" "<<obj.position[i](1)<<" "<<obj.position[i](2)<<endl;
    // }
    // cout<<"face idx:"<<endl;

    for(int i=0;i<obj.face_index.size();++i){
        addFace(i, obj);
    }
    ComputeVertexNormal(obj);
    object.emplace_back(obj);
}

Vector3f ComputeNormal(Vector3f &p, vector<HalfEdgeEdge *> *edge_set){
    Vector3f normal(0.0,0.0,0.0);
    int n = edge_set->size();
    for(int i=n-1;i>=0;--i){
        Vector3f direction0 = edge_set->at(i)->vertex->position - p;
        Vector3f direction1;
        if(i==0)
            direction1 = edge_set->at(n-1)->vertex->position - p;
        else
            direction1 = edge_set->at(i-1)->vertex->position - p;
        normal += direction0.cross(direction1).normalized();
    }
    normal /= n;
    return normal.normalized();
}

void Mesh::fixEdge(MeshInfo &obj, HalfEdgeEdge *edge, int index){
    HalfEdgeVertex *vert0 = obj.vertex_map[index];
    HalfEdgeVertex *vert1 = edge->vertex;
    int u = vert0->vertex_id;
    int v = vert1->vertex_id;
    HalfEdgeEdge *new_edge = new HalfEdgeEdge(vert0);
    obj.edge_map[pair<int,int>(v,u)]=new_edge;
    obj.edge_map[pair<int,int>(v,u)]->pair=obj.edge_map[pair<int,int>(u,v)];
    obj.edge_map[pair<int,int>(u,v)]->pair=obj.edge_map[pair<int,int>(v,u)];
    HalfEdgeEdge *tmp_edge = new_edge;
    while(tmp_edge->pair){
        HalfEdgeEdge *tmp = tmp_edge->pair->next;
        if(tmp == NULL){
            tmp_edge->pair->next = new_edge;
            return;
        }
        tmp_edge = tmp;
    }
    fixEdge(obj, tmp_edge, v);
    tmp_edge->pair->next = new_edge;
}

vector<HalfEdgeEdge *> *Mesh::getAllAdjacentEdge(MeshInfo &obj, int index){
    HalfEdgeVertex *vertex = obj.vertex_map[index];
    HalfEdgeEdge *edge = vertex->edge;
    vector<HalfEdgeEdge *> *edge_set = new vector<HalfEdgeEdge *>();
    do{
        if(edge->pair==NULL){
            fixEdge(obj, edge, index);
        }
        edge = edge->pair->next;
        edge_set->emplace_back(edge);
    }while(edge!=vertex->edge);
    return edge_set;
}

void Mesh::ComputeVertexNormal(MeshInfo &obj){
    for(int i=0;i<obj.position.size();++i){
        Vector3f normal = ComputeNormal(obj.position[i], getAllAdjacentEdge(obj, i));
        if(obj.normal.size()<obj.position.size()){
            obj.normal.emplace_back(normal);
            //cout<<obj.normal[i](0)<<" "<<obj.normal[i](1)<<" "<<obj.normal[i](2)<<endl;
        }
    }

}