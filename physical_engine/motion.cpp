#include "motion.h"
#include <iostream>
using namespace Eigen;
using namespace std;

void Motion::setFrame(float delat_t){
   frame_interval = delat_t;
}

void Motion::update(){
    rigid.updateStatus(frame_interval);
    mesh->updateVertex(rigid.particle);
}
