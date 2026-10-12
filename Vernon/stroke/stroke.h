#ifndef STROKE_H
#define STROKE_H

#include "geometry/curve.h"
#include "geometry/volume_mesh/polygon_mesh.h"
#include "render/shader/shader.h"
#include "render/texture/texture.h"

namespace vernon {

class Scene;

enum StrokeType {
    VIEW_STROKE,
    ENGRAVE_STROKE,
    RELIEF_STROKE,
    CREASE_STROKE,
    SHADING_STROKE,
    EXTRUSION_STROKE,
    MOVE_STROKE
};

struct Aperture {
    Aperture() {
        inner_radius = 0.0;
        outer_radius = 0.1;
    }
    float inner_radius;
    float outer_radius;
};

class Stroke {
public:
    Stroke(Scene *sc);
    void strokePointDisplay();
    void setTargetObject(const std::shared_ptr<geometry::PolygonMesh> &obj);
    void strokeFaceDisplay();
    virtual void strokeSampling(Eigen::Vector2f &pos);
    virtual void strokeDisplay();
    virtual void strokeTerminate();
    virtual ~Stroke();

protected:
    float calculateWorldRadius(float scene_radius);
    Scene *scene;
    std::vector<float> vertex_buffer;
    std::vector<int> edge_index_buffer;
    std::vector<Eigen::Vector2f> sample_points;
    std::unique_ptr<geometry::Curve> curve;
    std::shared_ptr<geometry::PolygonMesh> mesh;
    std::vector<Eigen::Vector3f> mesh_points;
    std::unordered_set<int> mesh_faces;
    std::unordered_set<int> mesh_vertices;
    std::vector<float> mesh_points_buffer;
    // std::unordered_map<int, bool> boundry_vertex;
    u32 VAO, VBO;
    render::Shader vertexShader;
    render::Shader faceShader;
    Eigen::Vector3f centroid;
    Aperture aperture;
    float radius;
};

class SubdivisionStroke : public Stroke {
public:
    SubdivisionStroke(Scene *sc);
    void strokeDisplay();
    void strokeSampling(Eigen::Vector2f &pos);
    void strokeTerminate();
    ~SubdivisionStroke() {}
};

class RelaxationStroke : public Stroke {
public:
    RelaxationStroke(Scene *sc);
    void strokeDisplay();
    void strokeSampling(Eigen::Vector2f &pos);
    void strokeTerminate();
    ~RelaxationStroke() {}
};

class MoveStroke : public Stroke {
public:
    MoveStroke(Scene *sc);
    void strokeDisplay();
    void strokeSampling(Eigen::Vector2f &pos);
    void strokeTerminate();
    ~MoveStroke() {}
};

class ExtrusionStroke : public Stroke {
public:
    ExtrusionStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
    ~ExtrusionStroke() {}
};

class ReliefStroke : public Stroke {
public:
    ReliefStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
    ~ReliefStroke() {}
};

class CreaseStroke : public Stroke {
public:
    CreaseStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
    ~CreaseStroke() {}
};

class SmoothStroke : public Stroke {
public:
    SmoothStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
    ~SmoothStroke() {}
};

class FlattenStroke : public Stroke {
public:
    FlattenStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
    ~FlattenStroke() {}
};

class ShadingStroke : public Stroke {
public:
    ShadingStroke(Scene *sc);
    ShadingStroke(Scene *sc, const std::string &tex_path);
    ShadingStroke(Scene *sc, const Eigen::Vector3f &color);
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeDisplay() override;
    void strokeTerminate() override;
    ~ShadingStroke();

protected:
    void display_valid_region();
    void strokeParameterize();
    void drawTexture();
    void updateParameterization(std::unordered_map<int, bool> &boundry_vertex);
    bool uvValid(Eigen::Vector2f &uv);
    render::Texture2D texture;
    std::vector<int> stroke_face_index;
    std::unordered_map<int, geometry::ExponentialMap> stroke_local_coord;
    // [min_u, max_u]
    Eigen::Vector2f u_range;
    // [min_v, max_v]
    Eigen::Vector2f v_range;
};

class EngraveStroke : public ShadingStroke {
public:
    EngraveStroke(Scene *sc);
    void strokeDisplay() override;
    void strokeSampling(Eigen::Vector2f &pos) override;
    void strokeTerminate() override;
};

} // namespace vernon

#endif
