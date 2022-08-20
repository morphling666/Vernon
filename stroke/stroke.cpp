#include "Scene.h"
using namespace Eigen;
using namespace std;

namespace Vernon {


Stroke::Stroke(Scene *sc) {
    scene = sc;
}

void Stroke::addSamplePoint(Eigen::Vector2f &pos) {
//    if(scene->getSelectedObject() == NULL)
//        return;
    sample_points.emplace_back(pos);
    if (sample_points.size() > 1) {
        curve.reset(new Curve(sample_points));
        vector<Vector3f> inter_points = curve->cubicSpineFit();
        for(auto &p: inter_points) {
            glm::vec4 screen_pos(p.x(), p.y(), 1.0f, 1.0f);
            glm::vec4 world_pos = glm::inverse(scene->getProjection() * scene->getView()) * screen_pos;

            Vector3f position(world_pos.x / world_pos.w, world_pos.y / world_pos.w,
                              world_pos.z / world_pos.w);
            Vector3f dir = (position - scene->getCamera().position).normalized();

            Ray ray(scene->getCamera().position, dir);
            //Intersection intsect = scene->getSelectedObject()->get_mesh()->rayIntersect(ray);
        }
    }
}

SubdivisionStroke::SubdivisionStroke(Scene *sc)
   : Stroke(sc) {

}

void SubdivisionStroke::strokeDisplay() {}

void SubdivisionStroke::apply() {

}

RelaxationStroke::RelaxationStroke(Scene *sc)
    : Stroke(sc) {

}

void RelaxationStroke::strokeDisplay() {}
void RelaxationStroke::apply() {}


MoveStroke::MoveStroke(Scene *sc)
    : Stroke(sc) {

}

void MoveStroke::strokeDisplay() {

}

void MoveStroke::apply() {

}

ExtrusionStroke::ExtrusionStroke(Scene *sc)
    : Stroke(sc) {

}

void ExtrusionStroke::strokeDisplay() {
    curve->renderCurve();
}

void ExtrusionStroke::apply() {}

ReliefStroke::ReliefStroke(Scene *sc)
    : Stroke(sc) {

}

void ReliefStroke::strokeDisplay() {}

void ReliefStroke::apply() {}

EngraveStroke::EngraveStroke(Scene *sc)
    : Stroke(sc) {

}

void EngraveStroke::strokeDisplay() {}

void EngraveStroke::apply() {}

CreaseStroke::CreaseStroke(Scene *sc)
    : Stroke(sc) {

}

void CreaseStroke::strokeDisplay() {}

void CreaseStroke::apply() {}

SmoothStroke::SmoothStroke(Scene *sc)
    : Stroke(sc) {

}

void SmoothStroke::strokeDisplay() {}

void SmoothStroke::apply() {}

FlattenStroke::FlattenStroke(Scene *sc)
    : Stroke(sc) {

}

void FlattenStroke::strokeDisplay() {}

void FlattenStroke::apply() {}


}

