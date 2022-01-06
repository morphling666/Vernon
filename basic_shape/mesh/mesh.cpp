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
        if(i==0){
            face = new HalfEdgeFace(idx, obj.edge_map[pair<int,int>(u,v)]);
            obj.face_map[idx] = face;
        }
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
    UVInfo uv;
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
                uv.position.emplace_back(point);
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
                uv.texture.emplace_back(tex);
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
                continue;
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
    uv_map.emplace_back(uv);
}

Vector3f ComputeNormal(Vector3f &p, vector<HalfEdgeEdge *> *edge_set){
    Vector3f normal(0.0,0.0,0.0);
    int n = edge_set->size();
    for(int i=n-1;i>=0;--i){
        if(edge_set->at(i)->face!=NULL){
            Vector3f direction0 = edge_set->at(i)->vertex->position - p;
            Vector3f direction1 = edge_set->at(i)->next->vertex->position - p;
            normal += direction0.cross(direction1);
        }
    }
    normal /= n;
    return normal.normalized();
}

void Mesh::fixEdge(MeshInfo &obj, HalfEdgeEdge *edge, int index){
    HalfEdgeVertex *vert0 = obj.vertex_map[index];
    HalfEdgeVertex *vert1 = edge->vertex;
    vert0->isBoundary = true;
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
        obj.vertex_map[i]->normal = normal;
    }

}

void Mesh::render(QOpenGLWidget *window, QOpenGLShaderProgram &shader){
    int screenWidth = window->width();
    int screenHeight = window->height();
    shader.bind();
    glm::mat4 transform = getTransformMatrix(window,screenWidth,screenWidth);
    unsigned transformLoc = glGetUniformLocation(shader.programId(),"transform");
	glUniformMatrix4fv(transformLoc,1,GL_FALSE,glm::value_ptr(transform));
	unsigned int VBO,VAO;
	glGenVertexArrays(1,&VAO);
	glGenBuffers(1,&VBO);
	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER,VBO);

    for(int i=0;i<object.size();++i){
        //cout<<object[i].face_map.size()<<endl;
        for(int j=0;j<object[i].face_map.size();++j){
            vector<GLfloat> vertex_data;
            HalfEdgeFace *face = object[i].face_map[j];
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
    
            glBufferData(GL_ARRAY_BUFFER,vertex_data.size() * sizeof(GLfloat),vertex_data.data(),GL_STATIC_DRAW);
            glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)0);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)(3*sizeof(float)));
            glEnableVertexAttribArray(1);
            //glDrawArrays(GL_LINE_LOOP,0,3);
            glDrawArrays(GL_TRIANGLES,0,3);
        }
    }
    shader.release();
	glDeleteVertexArrays(1,&VAO);
	glDeleteBuffers(1,&VBO);
}
glm::mat4 Mesh::getTransformMatrix(QOpenGLWidget *window, int screenWidth, int screenHeight){
    glm::mat4 transform = glm::mat4(1.0f);
    glm::mat4 rotate = glm::mat4(1.0f);
    glm::mat4 scaleMat = glm::mat4(1.0f);

    // if(glfwGetKey(window,GLFW_KEY_A) == GLFW_PRESS){
    //     angleY -= glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_D) == GLFW_PRESS){
    //     angleY += glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_W) == GLFW_PRESS){
    //     angleX -= glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_S) == GLFW_PRESS){
    //     angleX += glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_Z) == GLFW_PRESS){
    //     scale *= 1.2;
    // }else if(glfwGetKey(window,GLFW_KEY_X) == GLFW_PRESS){
    //     scale *= 0.9;
    // }else if(glfwGetKey(window,GLFW_KEY_UP) == GLFW_PRESS){
    //     pos_Y += 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_DOWN) == GLFW_PRESS){
    //     pos_Y -= 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_LEFT) == GLFW_PRESS){
    //     pos_X -= 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_RIGHT) == GLFW_PRESS){
    //     pos_X += 0.1;
    // }
    glm::mat4 projection = glm::mat4(1.0f);
    projection = glm::perspective(glm::radians(45.0f), (float)screenWidth / screenHeight, 0.1f, 100.0f);
    glm::mat4 view = glm::mat4(1.0f);
    view = glm::translate(view, glm::vec3(0.0f, 0.0f, -3.0f));
    transform = glm::translate(transform, glm::vec3(pos_X, pos_Y, 0.0f));
    rotate = glm::rotate(rotate,angleX,glm::vec3(1.0f,0.0f,0.0f));
    rotate = glm::rotate(rotate,angleY,glm::vec3(0.0f,1.0f,0.0f));
    scaleMat = glm::scale(scaleMat,glm::vec3(scale,scale,scale));
	transform = projection * view * rotate * scaleMat * transform;

    return transform;
}

float voronoiAreaCompute(vector<HalfEdgeEdge *> *edge_set, Vector3f &p){
    int n = edge_set->size();
    float A_mixed = 0.0f;
    for(int i=0;i<n;++i){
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

void Mesh::LaplaceBeltramiCompute(MeshInfo &obj){
    for(int j=0;j<obj.position.size();++j){
        if(!obj.vertex_map[j]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(obj, j);
            float voronoi_area = voronoiAreaCompute(edge_set, obj.position[j]);
            //cout<<voronoi_area<<endl;
            int n = edge_set->size();
            obj.vertex_map[j]->curvate = 0.0f;
            Vector3f sum(0.0f, 0.0f, 0.0f);
            for(int k=0;k<n;++k){
                Vector3f PQ = edge_set->at(k)->vertex->position - obj.position[j];
                HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                Vector3f right_vec = obj.position[j] - edge_set->at(k)->next->vertex->position;
                Vector3f left_vec = obj.position[j] - neighbor->vertex->position;
                Vector3f left_vec_pair = neighbor->next->vertex->position - neighbor->vertex->position;
                Vector3f right_vec_pair = edge_set->at(k)->vertex->position - edge_set->at(k)->next->vertex->position;
                float cos_alpha = left_vec.dot(left_vec_pair);
                float cos_beta = right_vec.dot(right_vec_pair);
                float sin_alpha = left_vec.cross(left_vec_pair).norm();
                float sin_beta = right_vec.cross(right_vec_pair).norm();
                sum += PQ*(cos_alpha/sin_alpha +  cos_beta/sin_beta);
                //cout<<"alpha="<<tanf(alpha)<<",beta="<<tanf(beta)<<endl;
                obj.vertex_map[j]->curvate += PQ.norm()*(cos_alpha/sin_alpha +  cos_beta/sin_beta);
            }
            obj.vertex_map[j]->curvate /= 2.0*voronoi_area;
            obj.vertex_map[j]->dir = sum;///(4.0*voronoi_area);
            //cout<<obj.vertex_map[j]->curvate<<endl;
        }
    }
}

void Mesh::GaussBonnetCompute(MeshInfo &obj){
    for(int j=0;j<obj.position.size();++j){
        if(!obj.vertex_map[j]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(obj, j);
            float voronoi_area = voronoiAreaCompute(edge_set, obj.position[j]);
            //cout<<voronoi_area<<endl;
            int n = edge_set->size();
            float sum = 0.0f;
            for(int k=0;k<n;++k){
                Vector3f left_vec = edge_set->at(k)->vertex->position - obj.position[j];
                Vector3f right_vec = edge_set->at(k)->next->vertex->position - obj.position[j];
                Vector3f PQ = edge_set->at(k)->vertex->position - obj.position[j];
                float theta = acosf(left_vec.dot(right_vec)/(left_vec.norm()*right_vec.norm()));
                sum += theta;
            }
            obj.vertex_map[j]->curvate = (2*M_PI - sum)/voronoi_area;
        }
    }
}

void Mesh::MeanCurvature(int mode){
    for(int i=0;i<object.size();++i){
        switch(mode){
            case LaplaceBeltrami:
                LaplaceBeltramiCompute(object[i]);
            case GaussBonnet:
                GaussBonnetCompute(object[i]);
            default:
                cerr<<"unknown mode"<<endl;
                break;
        }
    }
}
void Mesh::smooth(float lambda, int times){
    for(int i=0;i<object.size();++i){
        vector<Vector3f> newpos = object[i].position;
        for(int k = 0; k<times;++k){
            LaplaceBeltramiCompute(object[i]);
            vector<Vector3f> oldpos = newpos;
            for(int j=0;j<object[i].position.size();++j){
                if(!object[i].vertex_map[j]->isBoundary){
                    newpos[j] = oldpos[j] + lambda * object[i].vertex_map[j]->dir;
                    //cout<<newpos[j](0)<<" "<<newpos[j](1)<<" "<<newpos[j](2)<<endl;
                }
            }
            for(int j=0;j<object[i].position.size();++j){
                if(!object[i].vertex_map[j]->isBoundary){
                    object[i].vertex_map[j]->position = newpos[j];
                    object[i].position[j] = newpos[j];
                }
            }
        }
        ComputeVertexNormal(object[i]);
    }
}

void Mesh::globalSmooth(int mode){
    for(int i=0;i<object.size();++i){
        int boundry_count=0;
        int index = 0;
        unordered_map<int,int> vertex_to_index;
        for(int j=0;j<object[i].position.size();++j){
            if(object[i].vertex_map[j]->isBoundary)
                ++boundry_count;
            else{
                vertex_to_index[j] = index;
                ++index;
            }
        }
        int sz = object[i].position.size()-boundry_count;
        Eigen::VectorXf delta_x = VectorXf::Zero(sz);
        Eigen::VectorXf delta_y = VectorXf::Zero(sz);
        Eigen::VectorXf delta_z = VectorXf::Zero(sz);
        SparseMatrix<float> L(sz,sz);
        
        vector<Triplet<float>> coefficients;
        index = 0;
        map<pair<int,int>,float>  L_value;
        for(int j=0;j<object[i].position.size();++j){
            if(!object[i].vertex_map[j]->isBoundary){
                vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(object[i],j);
                int n = edge_set->size();
                for(int k=0;k<n;++k){
                    float wij = 1.0f/n;
                    if(mode == CotangentWeight){
                        HalfEdgeEdge *neighbor = edge_set->at(k)->pair->next;
                        Vector3f right_vec = object[i].position[j] - edge_set->at(k)->next->vertex->position;
                        Vector3f left_vec = object[i].position[j] - neighbor->vertex->position;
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
                        delta_x(index) += uv_map[i].position[edge_set->at(k)->vertex->vertex_id](0)*wij;
                        delta_y(index) += uv_map[i].position[edge_set->at(k)->vertex->vertex_id](1)*wij;
                        delta_z(index) += uv_map[i].position[edge_set->at(k)->vertex->vertex_id](2)*wij;
                    }else{
                        int col = vertex_to_index[edge_set->at(k)->vertex->vertex_id];
                        L_value[pair<int,int>(index,col)] -= wij;
                    }
                }
                ++index;
            }
        }
        for(auto it=L_value.begin();it!=L_value.end();++it){
            float val = it->second;
            coefficients.emplace_back(Triplet<float>(it->first.first,it->first.second,val));
        }
        L.setFromTriplets(coefficients.begin(), coefficients.end());
        SparseLU<SparseMatrix<float>> SolverSparse;
        SolverSparse.compute(L);
        VectorXf vx= SolverSparse.solve(delta_x);
        VectorXf vy= SolverSparse.solve(delta_y);
        VectorXf vz= SolverSparse.solve(delta_z);
        
        for(int j=0;j<object[i].position.size();++j){
            if(!object[i].vertex_map[j]->isBoundary){
                index = vertex_to_index[j];
                Vector3f newpos(vx(index),vy(index),vz(index));
                object[i].position[j] = newpos;
                object[i].vertex_map[j]->position = newpos;
            }else{
                object[i].position[j] = uv_map[i].position[j];
                object[i].vertex_map[j]->position = uv_map[i].position[j];
            }
        }
        ComputeVertexNormal(object[i]);
    }
}

void Mesh::smooth(int level, bool is_global){
    if(is_global)
        globalSmooth(CotangentWeight);
    else
        smooth(0.01, level);
}

vector<HalfEdgeVertex *> *getAllBoundry(MeshInfo &obj, int index){
    vector<HalfEdgeVertex *> *vertex_set = new vector<HalfEdgeVertex *>();
    HalfEdgeVertex *vertex = obj.vertex_map[index];
    do{
        HalfEdgeEdge *edge = vertex->edge;
        while(edge->face != NULL){
            edge = edge->pair->next;
        }
        vertex = edge->vertex;
        vertex_set->emplace_back(vertex);
    }while(vertex!=obj.vertex_map[index]);
    return vertex_set;
}


void Mesh::getUVMap(int mode){

    for(int i=0;i<object.size();++i){
        vector<HalfEdgeVertex *> *vertex_set;
        for(int j=0;j<object[i].position.size();++j){
            if(object[i].vertex_map[j]->isBoundary){
                vertex_set = getAllBoundry(object[i],j);
                break;
            }
        }
        float boundryLen = 0.0f;
        vector<float> length;
        int n = vertex_set->size();
        for(int j=0;j<n;++j){
            int cur_pos = j;
            int next_pos =(j+ 1) % n;
            HalfEdgeVertex *v0=vertex_set->at(cur_pos);
            HalfEdgeVertex *v1=vertex_set->at(next_pos);

            float len = (v1->position - v0->position).norm();
            boundryLen += len;
            length.emplace_back(boundryLen);
        }
        float scale_value = 4.0f/boundryLen;
        for(int j=0;j<length.size();++j){
            int idx = vertex_set->at(j)->vertex_id;
            if(length[j] * scale_value <= 1.0f){
                uv_map[i].position[idx] = {0.0f, length[j] * scale_value, 0.0f};
            }else if(length[j] * scale_value<=2.0f){
                uv_map[i].position[idx] =  {length[j] * scale_value - 1.0f, 1.0f, 0.0f};       
            }else if(length[j] * scale_value<=3.0f){
                uv_map[i].position[idx] =  {1.0f, 3.0 - length[j] * scale_value, 0.0f}; 
            }else{
                uv_map[i].position[idx] =  {4.0f - length[j] * scale_value, 0.0f, 0.0f}; 
            }
        }
    }
    
    globalSmooth(mode);
}

void NewMesh::render(QOpenGLWidget *window, QOpenGLShaderProgram &shader){

    int screenWidth = window->width();
    int screenHeight = window->height();
    
    glm::mat4 transform = getTransformMatrix(window, screenWidth, screenHeight);
    shader.bind();
    unsigned transformLoc = glGetUniformLocation(shader.programId(),"transform");
	glUniformMatrix4fv(transformLoc,1,GL_FALSE,glm::value_ptr(transform));
	unsigned int VBO,VAO;
	glGenVertexArrays(1,&VAO);
	glGenBuffers(1,&VBO);
	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER,VBO);

    for(int i = 0; i < face_map.size(); ++i){
        vector<GLfloat> vertex_data;
        HalfEdgeFace *face = face_map[i];
        HalfEdgeEdge *edge = face->edge;
        do{
            edge = edge->next;
            vertex_data.emplace_back(edge->vertex->position(0)/screenWidth);
            vertex_data.emplace_back(edge->vertex->position(1)/screenHeight);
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
        glDrawArrays(GL_LINE_LOOP,0,vertex_data.size()/6);
    }
    shader.release();
	glDeleteVertexArrays(1,&VAO);
	glDeleteBuffers(1,&VBO);
}

glm::mat4 NewMesh::getTransformMatrix(QOpenGLWidget *window, int screenWidth, int screenHeight){
    glm::mat4 transform = glm::mat4(1.0f);
    glm::mat4 rotate = glm::mat4(1.0f);
    glm::mat4 scaleMat = glm::mat4(1.0f);

    // if(glfwGetKey(window,GLFW_KEY_A) == GLFW_PRESS){
    //     angleY -= glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_D) == GLFW_PRESS){
    //     angleY += glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_W) == GLFW_PRESS){
    //     angleX -= glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_S) == GLFW_PRESS){
    //     angleX += glm::radians(15.0f);
    // }else if(glfwGetKey(window,GLFW_KEY_Z) == GLFW_PRESS){
    //     scale *= 1.2;
    // }else if(glfwGetKey(window,GLFW_KEY_X) == GLFW_PRESS){
    //     scale *= 0.9;
    // }else if(glfwGetKey(window,GLFW_KEY_UP) == GLFW_PRESS){
    //     pos_Y += 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_DOWN) == GLFW_PRESS){
    //     pos_Y -= 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_LEFT) == GLFW_PRESS){
    //     pos_X -= 0.1;
    // }else if(glfwGetKey(window,GLFW_KEY_RIGHT) == GLFW_PRESS){
    //     pos_X += 0.1;
    // }
    glm::mat4 projection = glm::mat4(1.0f);
    projection = glm::perspective(glm::radians(45.0f), (float)screenWidth / screenHeight, 0.1f, 100.0f);
    glm::mat4 view = glm::mat4(1.0f);
    view = glm::translate(view, glm::vec3(0.0f, 0.0f, -3.0f));
    transform = glm::translate(transform, glm::vec3(pos_X, pos_Y, 0.0f));
    rotate = glm::rotate(rotate,angleX,glm::vec3(1.0f,0.0f,0.0f));
    rotate = glm::rotate(rotate,angleY,glm::vec3(0.0f,1.0f,0.0f));
    scaleMat = glm::scale(scaleMat,glm::vec3(scale,scale,scale));
	transform = projection * view * rotate * scaleMat * transform;

    return transform;
}

void NewMesh::fixEdge(HalfEdgeEdge *edge, int index){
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

vector<HalfEdgeEdge *> *NewMesh::getAllAdjacentEdge(int index){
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


void NewMesh::ComputeVertexNormal(){
    if(vertex_map.size() < 3)
        return;
    for(auto it = vertex_map.begin(); it != vertex_map.end(); ++it){
        int i = it->first;
        Vector3f normal = ComputeNormal(it->second->position, getAllAdjacentEdge(i));

        vertex_map[i]->normal = normal;
    }

}

void NewMesh::addVertex(int idx, Eigen::Vector3f &vert){
    HalfEdgeVertex *vertex = new HalfEdgeVertex(idx, vert);
    vertex_map[idx] = vertex;
}

void NewMesh::addFace(Eigen::VectorXi &vert_idx){
    int idx = face_map.size();
    int size = vert_idx.size();
    int i = 0;
    HalfEdgeFace *face = NULL;
    while(i < size){
        int u = vert_idx(i);
        int v = vert_idx((i+1)%size);
        if(edge_map.find(pair<int,int>(u,v)) == edge_map.end())
            break;
        ++i;   
    }
    if(i==size)
    {
        cout<<"dup face"<<endl;
        return;
    }
    i = 0;
    while(i < size){
        int u = vert_idx(i);
        int v = vert_idx((i+1)%size);
        HalfEdgeVertex *vertex0 = vertex_map[u];
        HalfEdgeVertex *vertex1 = vertex_map[v];
        edge_map[pair<int,int>(u,v)] = new HalfEdgeEdge(vertex1);
        vertex0->edge = edge_map[pair<int,int>(u,v)];
        if(i==0){
            face = new HalfEdgeFace(idx, edge_map[pair<int,int>(u,v)]);
            face_map[idx] = face;
        }
        edge_map[pair<int,int>(u,v)]->face = face;
        ++i;        
    }
    i = 0;
    while(i < size){
        int u = vert_idx(i);
        int v = vert_idx((i+1)%size);
        int w = vert_idx((i+2)%size);
        edge_map[pair<int,int>(u,v)]->next = edge_map[pair<int,int>(v,w)];
        if(edge_map.find(pair<int,int>(v,u)) != edge_map.end()){
            edge_map[pair<int,int>(u,v)]->pair = edge_map[pair<int,int>(v,u)];
            edge_map[pair<int,int>(v,u)]->pair = edge_map[pair<int,int>(u,v)];
        }
        ++i;
    }
}


void NewMesh::addFace(vector<int> &vert_idx){
    int idx = face_map.size();
    int size = vert_idx.size();
    int i = 0;
    HalfEdgeFace *face = NULL;
    while(i < size){
        int u = vert_idx[i];
        int v = vert_idx[(i+1)%size];
        if(edge_map.find(pair<int,int>(u,v)) == edge_map.end())
            break;
        ++i;   
    }
    if(i==size)
    {
        cout<<"dup face"<<endl;
        return;
    }
    i = 0;
    while(i < size){
        int u = vert_idx[i];
        int v = vert_idx[(i+1)%size];
        HalfEdgeVertex *vertex0 = vertex_map[u];
        HalfEdgeVertex *vertex1 = vertex_map[v];
        edge_map[pair<int,int>(u,v)] = new HalfEdgeEdge(vertex1);
        vertex0->edge = edge_map[pair<int,int>(u,v)];
        if(i==0){
            face = new HalfEdgeFace(idx, edge_map[pair<int,int>(u,v)]);
            face_map[idx] = face;
        }
        edge_map[pair<int,int>(u,v)]->face = face;
        ++i;        
    }
    i = 0;
    while(i < size){
        int u = vert_idx[i];
        int v = vert_idx[(i+1)%size];
        int w = vert_idx[(i+2)%size];
        edge_map[pair<int,int>(u,v)]->next = edge_map[pair<int,int>(v,w)];
        if(edge_map.find(pair<int,int>(v,u)) != edge_map.end()){
            edge_map[pair<int,int>(u,v)]->pair = edge_map[pair<int,int>(v,u)];
            edge_map[pair<int,int>(v,u)]->pair = edge_map[pair<int,int>(u,v)];
        }
        ++i;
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

void NewMesh::generateVoronoi(NewMesh *voronoi){
    ComputeVertexNormal();
    int n = vertex_map.size();
    if(n < 3)
        return;
    std::map<Eigen::Vector3f, int, VectorCmp> vertex_set;
    int idx = 0;
    for(int i = 0; i < n; ++i){
        if(!vertex_map[i]->isBoundary){
            vector<HalfEdgeEdge *> *edge_set = getAllAdjacentEdge(i);
            int m = edge_set->size();
            if(m != 0){
                vector<int> tmp;
                for(int j = m-1; j >= 0; --j){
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
                voronoi->addFace(tmp);
            }
        }
    }
    voronoi->ComputeVertexNormal();
}

void NewMesh::meshImprove(std::map<Eigen::Vector3f, int, VectorCmp> &points_map){
    ComputeVertexNormal();
    int n = vertex_map.size();
    if(n < 3)
        return;
    vector<Vector3f> new_vertex(n, Vector3f(0.0f, 0.0f, 0.0f));
    for(int i = 0; i < n; ++i){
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
