#ifndef STROKE_H
#define STROKE_H

#include "Shader.h"
#include "basic_shape/object.h"
#include "basic_shape/curve.h"

namespace Vernon {

class Scene;

class Stroke {
public:
    Stroke(Scene *sc);
    void addSamplePoint(Eigen::Vector2f &pos);
    virtual void strokeDisplay() {}
    virtual void apply() {}
protected:
    Scene *scene;
    std::vector<Eigen::Vector2f> sample_points;
    std::unique_ptr<Curve> curve;
    std::unique_ptr<Object> object;
    Shader shader;
    Eigen::Vector3f centroid;
    float radius;
};

class SubdivisionStroke: public Stroke {
public:
    SubdivisionStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class RelaxationStroke: public Stroke {
public:
    RelaxationStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class MoveStroke: public Stroke {
public:
    MoveStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class ExtrusionStroke: public Stroke {
public:
    ExtrusionStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};


class ReliefStroke: public Stroke {
public:
    ReliefStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class EngraveStroke: public Stroke {
public:
    EngraveStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class CreaseStroke: public Stroke {
public:
    CreaseStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class SmoothStroke: public Stroke {
public:
    SmoothStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

class FlattenStroke: public Stroke {
public:
    FlattenStroke(Scene *sc);
    void strokeDisplay();
    void apply();
};

}

#endif
