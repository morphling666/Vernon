#ifndef STROKE_H
#define STROKE_H

#include "render/Shader.h"
#include "geometry/mesh/voxel_mesh.h"
#include "geometry/curve.h"

namespace Vernon {

class Scene;

class Stroke {
public:
    Stroke(Scene *sc);
    void strokePointDisplay();
    void strokeFaceDisplay();
    virtual void strokeSampling(Eigen::Vector2f &pos);
    virtual void strokeDisplay();
    virtual void strokeTerminate();
    virtual ~Stroke() {
        curve.reset();
    }
protected:
    Scene *scene;
    std::vector<Eigen::Vector2f> sample_points;
    std::unique_ptr<Curve> curve;
    std::shared_ptr<PolygonMesh> mesh;
    std::vector<Eigen::Vector3f> mesh_points;
    std::unordered_set<int> mesh_faces;
    std::unordered_set<int> mesh_vertices;
    std::vector<float> mesh_points_buffer;
    //std::unordered_map<int, bool> boundry_vertex;
    GLuint VAO, VBO;
    Shader vertexShader;
    Shader faceShader;
    Eigen::Vector3f centroid;
    float radius;
};

class SubdivisionStroke: public Stroke {
public:
    SubdivisionStroke(Scene *sc);
    void strokeDisplay();
    void strokeSampling(Eigen::Vector2f &pos);
    ~SubdivisionStroke() {}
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

class EngraveStroke: public SubdivisionStroke {
public:
    EngraveStroke(Scene *sc);
    void strokeSampling(Eigen::Vector2f &pos);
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

struct Color {
    float r,g,b,a;
};

struct ExponentialMap {
    ExponentialMap() {
        uv = Eigen::Vector2f::Zero();
    }
    ExponentialMap(const ExponentialMap &em) {
        local_coord = em.local_coord;
        uv = em.uv;
    }
    ExponentialMap &operator=(const ExponentialMap &em) {
        local_coord = em.local_coord;
        uv = em.uv;
        return *this;
    }
    NormalCoord local_coord;
    Eigen::Vector2f uv;
};

class ShadingStroke: public Stroke {
public:
    ShadingStroke(Scene *sc);
    ShadingStroke(Scene *sc, const std::string &tex_path);
    ShadingStroke(Scene *sc, const Color &color);
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeDisplay() override;
    void strokeTerminate() override;
    ~ShadingStroke();
protected:
    void strokeParameterize();
    void updateParameterization(std::unordered_map<int, bool> &boundry_vertex);
private:
    bool uvValid(Eigen::Vector2f &uv);
    TextureEntry texture;
    std::vector<int> stroke_face_index;
    std::unordered_map<int, ExponentialMap> stroke_local_coord;
    // [min_u, max_u]
    Eigen::Vector2f u_range;
    // [min_v, max_v]
    Eigen::Vector2f v_range;
};

}

#endif
