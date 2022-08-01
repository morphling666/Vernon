#ifndef STROKE_H
#define STROKE_H

#include "Shader.h"
#include "basic_shape/object.h"

class Stroke {
public:
    Stroke() {}
    virtual void strokeDisplay() {}
    virtual void apply() {}
protected:
    std::unique_ptr<Object> object;
    Shader shader;
    Eigen::Vector3f centroid;
    float radius;
};

class SubdivisionStroke: public Stroke {
public:
    SubdivisionStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class RelaxationStroke: public Stroke {
public:
    RelaxationStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class MoveStroke: public Stroke {
public:
    MoveStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class ExtrusionStroke: public Stroke {
public:
    ExtrusionStroke() {}
    void strokeDisplay() {}
    void apply() {}
};


class ReliefStroke: public Stroke {
public:
    ReliefStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class EngraveStroke: public Stroke {
public:
    EngraveStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class CreaseStroke: public Stroke {
public:
    CreaseStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class SmoothStroke: public Stroke {
public:
    SmoothStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

class FlattenStroke: public Stroke {
public:
    FlattenStroke() {}
    void strokeDisplay() {}
    void apply() {}
};

#endif
