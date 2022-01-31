#ifndef MARCHING_CUBES_H
#define MARCHING_CUBES_H

#include "octree.h"
#include <QOpenGLWidget>
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <iostream>
//class ImplicitSurface{
//public:
//    virtual float compute(Eigen::Vector3f &v) = 0;
//};
struct Vector3fCmp{
    bool operator()(const Eigen::Vector3f &v1, const Eigen::Vector3f &v2) const{
        if(abs(v1.z() - v2.z()) < 1e-6){
            if(abs(v1.y() - v2.y()) < 1e-6)
                return v1.x() < v2.x();
            else
                return v1.y() < v2.y();
        }else
            return v1.z() > v2.z();
    }
};

class SphereSurface{
public:
    SphereSurface(){}
    float compute(Eigen::Vector3f &v){
        float value =  pow(v.x(), 2) + pow(v.y(), 2) + pow(v.z(), 2) - 0.25;
        //float value =  sqrt(pow(v.x(), 2) + pow(v.z(), 2)) + v.y();
        //float value =  v.y() - pow(v.z(), 2) + pow(v.x(), 2);
        //std::cout<<value<<std::endl;
        return value;
    }
};

class MarchingCubes
{
public:
    MarchingCubes(SphereSurface *s);
    void generate();
    void render(QOpenGLWidget *window, QOpenGLShaderProgram &shader);
    ~MarchingCubes(){
        delete mesh;
        delete octree;
    }
private:
    SphereSurface *surface;
    Mesh *mesh;
    Octree *octree;
    std::unordered_map<int,std::pair<int,int>> edgeMap;
};

#endif // MARCHING_CUBES_H
