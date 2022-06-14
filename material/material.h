#ifndef MATERIAL_H
#define MATERIAL_H

#include "physical_engine/physical_element.h"
#include <QOpenGLFunctions>
#include <QOpenGLShader>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <eigen3/Eigen/Eigen>

struct NormalDistributionFunction {
    virtual double compute(Eigen::Vector3f &n, Eigen::Vector3f &h,
                           double rough) = 0;
};

struct GGX : public NormalDistributionFunction {
    double compute(Eigen::Vector3f &n, Eigen::Vector3f &h, double rough) {
        double alpha_2 = pow(rough, 4);
        return alpha_2 / (M_PI * pow(n.dot(h), 2) * pow(alpha_2 - 1 + 1, 2));
    }
};

class MicrofacetBRDF {
public:
    MicrofacetBRDF();
    MicrofacetBRDF(float above, float below, double rough,
                   NormalDistributionFunction *f);
    double computeBRDF(Eigen::Vector3f &incident, Eigen::Vector3f &outgoing,
                       Eigen::Vector3f &normal);
    double computeFresnelTerm(Eigen::Vector3f &incident,
                              Eigen::Vector3f &outgoing);
    double computeShadowMaskingTerm(Eigen::Vector3f &incident,
                                    Eigen::Vector3f &outgoing);
    double computeNormalDistribution(Eigen::Vector3f &n, Eigen::Vector3f &h);

protected:
    float n1 = 1.0;
    float n2 = 1.0;
    double roughness = 1.0;
    double R0;
    NormalDistributionFunction *NDF;
};

class DisneyBRDF {};

class Material {
public:
    Material() {}
    Material(Eigen::Vector3f &ambient, Eigen::Vector3f &diffuse,
             Eigen::Vector3f &specular, PhysicalElement *pe = NULL) {
        ka = ambient;
        kd = diffuse;
        ks = specular;
        sim_elem = pe;
    }
    std::string name;
    Eigen::Vector3f ka;
    Eigen::Vector3f kd;
    Eigen::Vector3f ks;
    Eigen::Vector3f ke;
    /* optical density (aka index of refraction) in the current material. The
    values can range
    from 0.001 to 10. A value of 1.0 means that light does not bend as it passes
    through an object.*/
    float Ni;
    /* focus of specular highlights in the material. Ns values normally range
    from 0 to 1000, with a high value resulting in a tight, concentrated
    highlight. */
    float Ns;
    /* factor for dissolve, how much this material dissolves into the
    background. A factor of 1.0 is fully opaque. A factor of 0.0 is completely
    transparent.    */
    float d;
    /* illum model
    illum 0: a constant color illumination model, using the Kd for the material
    illum 1: a diffuse illumination model using Lambertian shading, taking into
    account Ka, Kd, the intensity and position of each light source and the
    angle at which it strikes the surface. illum 2: a diffuse and specular
    illumination model using Lambertian shading and Blinn's interpretation of
    Phong's specular illumination model, taking into account Ka, Kd, Ks, and the
    intensity and position of each light source and the angle at which it
    strikes the surface.   */
    int illum;
    std::string map_Kd; // color texture file to be applied to the diffuse
                        // reflectivity of the material
    // GLuint textureId = 0;

    GLuint normTextureId = 0;

    GLuint diffuseTextureId = 0;

    PhysicalElement *sim_elem;
};

#endif
