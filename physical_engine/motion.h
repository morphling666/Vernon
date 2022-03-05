#ifndef MOTION_H
#define MOTION_H

#include "basic_shape/mesh/mesh.h"
#include "rigid_body.h"

class Motion
{
public:
    Motion(){}
//    Motion(Mesh &ms) : mesh(ms) {
//        mesh.getVertex(points);
//        rigid.init(points, mesh.getCentriod());
//    }
    void setMesh(Mesh *ms){
        mesh = ms;
        mesh->getVertex(points);
        rigid.init(points, mesh->getCentriod());
    }
    void setFrame(float delat_t);
    void update();
private:
    RigidBody rigid;
    //Mesh &mesh;
    Mesh *mesh;
    std::vector<Eigen::Vector3f> points;
    float frame_interval;
};

#endif // MOTION_H
