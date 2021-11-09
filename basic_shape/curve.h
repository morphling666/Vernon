#include "object.h"
#include <vector>

#define PolynomialMode          0
#define GaussMode               1
#define LeastSquaresMethodMode  2
#define RidgeRegressionMode     3
#define SingleParameterMode     4
#define Bezier                  5
#define Chaikin                 6
#define InterSubvision          7

#define Uniform         0
#define Chordal         1
#define Centripetal     2

#define CubicSpline     1
#define SquareChaikin   2
#define CubicChaikin    3

class Curve: public Object{
public:
    Curve(){
        hit = false;
        hit_index = 0;
        // ControlPoint.push_back(0.0);
        // ControlPoint.push_back(0.0);
        // ControlPoint.push_back(0.0);
        // ControlPoint.push_back(100.0);
        // ControlPoint.push_back(100.0);
        // ControlPoint.push_back(0.0);
        // ControlPoint.push_back(200.0);
        // ControlPoint.push_back(0.0);
        // ControlPoint.push_back(0.0);
    }
	void MouseCallback(GLFWwindow *window, int button, int action, int mods,
						std::pair<double,double> &curPos,std::pair<double,double> &prevPos);
    void draw(int mode, int submode = 0, int method = 0);
private:
    void draw(int idx, std::vector<GLfloat> point, int mode);
    float CubicCompute(int i, float x, std::vector<float> &t, Eigen::VectorXf &vec_M, Eigen::VectorXf &h, int x_y_z);
    void CubicSplineCurve(std::vector<float> &t);
    void NormalCurve(int n, std::vector<float> &stride);
    void ComputeStride(std::vector<float> &t, int mode);
    void Polynomial(int n);
    void Gauss(int n);
    void LeastSquaresMethod(int n, int m);
    void RidgeRegression(int n, int m);
    void SingleParameter(int n,int mode, int method = 0);
    float PolynomialCompute(GLfloat x, Eigen::VectorXf &a, int n);
    float GaussCompute(GLfloat x, Eigen::VectorXf &b, int n);
    float LeastSquaresCompute(GLfloat x, Eigen::VectorXf &b, int m);
    void BezierCurve(int n);
    Eigen::Vector3f BezierCompute(int n, float t);
    void ChaikinMethod(int n, int power, int level);
    void InterpolationSubvision(int n, float alpha, int level);
    std::vector<GLfloat> ControlPoint;
    std::vector<GLfloat> InterpolationPoint;
    bool hit;
    int hit_index;
};