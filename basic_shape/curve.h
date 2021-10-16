#include "object.h"
#include <vector>

#define PolynomialMode          0
#define GaussMode               1
#define LeastSquaresMethodMode  2
#define RidgeRegressionMode     3

class Curve: public Object{
public:
    Curve(){
        hit = false;
        hit_index = 0;
    }
	void MouseCallback(GLFWwindow *window, int button, int action, int mods,
						std::pair<double,double> &curPos,std::pair<double,double> &prevPos);
    void draw(int mode);
private:
    void draw(int idx, std::vector<GLfloat> &point, int mode);
    void Polynomial(int n);
    void Gauss(int n);
    void LeastSquaresMethod(int n, int m);
    void RidgeRegression(int n, int m);
    float PolynomialCompute(GLfloat x, Eigen::VectorXf &a, int n);
    float GaussCompute(GLfloat x, Eigen::VectorXf &b, int n);
    float LeastSquaresCompute(GLfloat x, Eigen::VectorXf &b, int m);
    std::vector<GLfloat> ControlPoint;
    std::vector<GLfloat> InterpolationPoint;
    bool hit;
    int hit_index;
};