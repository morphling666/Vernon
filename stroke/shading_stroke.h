#ifndef SHADING_STROKE
#define SHADING_STROKE

#include "stroke.h"

namespace Vernon {
    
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
    void display_valid_region();
    void strokeParameterize();
    void updateParameterization(std::unordered_map<int, bool> &boundry_vertex);
    bool uvValid(Eigen::Vector2f &uv);
    TextureEntry texture;
    std::vector<int> stroke_face_index;
    std::unordered_map<int, ExponentialMap> stroke_local_coord;
    // [min_u, max_u]
    Eigen::Vector2f u_range;
    // [min_v, max_v]
    Eigen::Vector2f v_range;
};



} // namespace Vernon






#endif