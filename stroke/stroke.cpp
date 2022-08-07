#include "Scene.h"


Stroke::Stroke(Scene *sc) {
    scene = sc;
}

void Stroke::addSamplePoint(Eigen::Vector2f &pos) {
    sample_points.emplace_back(pos);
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

void ExtrusionStroke::strokeDisplay() {}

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






