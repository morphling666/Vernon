#ifndef CURVE_H
#define CURVE_H

#include "backends/OpenGL/opengl_impl.h"
#include "primitive.h"
#include <eigen3/Eigen/Eigen>
#include <vector>

namespace Vernon {
namespace Geometry {

enum class CurveFitMode {
    PolynomialMode,
    GaussMode,
    LeastSquaresMethodMode,
    RidgeRegressionMode,
    SingleParameterMode,
    Bezier,
    Chaikin,
    InterSubvision
};

enum class CurveStrideMode { Uniform, Chordal, Centripetal };
enum class CurveFitMethod { CubicSpline };

enum class ChaikinPower { SquareChaikin, CubicChaikin };

class Curve : public Primitive {
public:
    Curve();
    Curve(std::vector<Eigen::Vector2f> &points);
    Curve(std::vector<Eigen::Vector3f> &points);
    const Eigen::Vector3f &center() const { return _center; }
    void draw(CurveFitMode mode, CurveStrideMode submode = CurveStrideMode::Uniform,
              CurveFitMethod method = CurveFitMethod::CubicSpline);
    std::vector<Eigen::Vector3f> &cubicSpineFit();
    void renderCurve();

private:
    void draw(int idx, std::vector<GLfloat> &point, int mode);
    float CubicCompute(int i, float x, std::vector<float> &t, Eigen::VectorXf &vec_M, Eigen::VectorXf &h, int x_y_z);
    void CubicSplineCurve(std::vector<float> &t);
    void NormalCurve(int n, std::vector<float> &stride);
    void ComputeStride(std::vector<float> &t, CurveStrideMode mode);
    void Polynomial(int n);
    void Gauss(int n);
    void LeastSquaresMethod(int n, int m);
    void RidgeRegression(int n, int m);
    void SingleParameter(int n, CurveStrideMode mode, CurveFitMethod method);
    float PolynomialCompute(GLfloat x, Eigen::VectorXf &a, int n);
    float GaussCompute(GLfloat x, Eigen::VectorXf &b, int n);
    float LeastSquaresCompute(GLfloat x, Eigen::VectorXf &b, int m);
    void BezierCurve(int n);
    Eigen::Vector3f BezierCompute(int n, float t);
    void ChaikinMethod(int n, ChaikinPower power, int level);
    void InterpolationSubvision(int n, float alpha, int level);
    Eigen::Vector3f _center;
    std::vector<GLfloat> ControlPoint;
    std::vector<GLfloat> InterpolationPoint;
    int sample_size;
    std::vector<Eigen::Vector3f> interpolation_points;
};
} // namespace Geometry
} // namespace Vernon

#endif
