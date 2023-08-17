#include <iostream>
#include <eigen3/Eigen/Eigen>
#include <eigen3/unsupported/Eigen/AutoDiff>
 
using namespace std;
 
template<typename T>
T scalarFunctionOne(T const & x) {
  return 2*x*x + 3*x + 1;
};
 
void checkFunctionOne(double & x, double & dfdx) {
  dfdx = 4*x + 3;
}
 
template<typename T>
T scalarFunctionTwo(T const & x, T const & y) {
  return 2*x*x + 3*x + 3*x*y*y + 2*y + 1;
};
 
void checkFunctionTwo(double & x, double & y, double & dfdx, double & dfdy ) {
  dfdx = 4*x + 3 + 3*y*y;
  dfdy = 6*x*y + 2;
}

struct x_tag {};
struct y_tag {};
struct z_tag {};

int main () {
    double x, y, z, f, g, dfdx, dgdy, dgdz;
    Eigen::AutoDiffScalar<Eigen::VectorXd> xA, yA, zA, fA, gA;
    
    cout << endl << "Testing scalar function with 1 input..." << endl;
    cout<<Eigen::VectorXd::Unit(1, 0)<<endl;
    xA.value() = 1;
    xA.derivatives() = Eigen::VectorXd::Unit(1, 0);
    
    fA = scalarFunctionOne(xA);
    
    cout << "  AutoDiff:" << endl;
    cout << "    Function output: " << fA.value() << endl;
    cout << "    Derivative: " << fA.derivatives() << endl;
    
    x = 1;
    checkFunctionOne(x, dfdx);
    
    cout << "  Hand differentiation:" << endl;
    cout << "    Derivative: " << dfdx << endl << endl;
    
    cout << "Testing scalar function with 2 inputs..." << endl;
    
    yA.value() = 1;
    zA.value() = 2;
    
    yA.derivatives() = Eigen::VectorXd::Unit(2, 0);
    zA.derivatives() = Eigen::VectorXd::Unit(2, 1);
    
    gA = scalarFunctionTwo(yA, zA);
    
    cout << "  AutoDiff:" << endl;
    cout << "    Function output: " << gA.value() << endl;
    cout << "    Derivative: " << gA.derivatives()[0] << ", "
        << gA.derivatives()[1] << endl;
    
    y = 1;
    z = 2;
    checkFunctionTwo(y, z, dgdy, dgdz);
    
    cout << "  Hand differentiation:" << endl;
    cout << "    Derivative: " << dgdy << ", "
        << dgdz << endl;

    Eigen::symbolic::SymbolExpr<x_tag> a;
    Eigen::symbolic::SymbolExpr<y_tag> b;
    Eigen::symbolic::SymbolExpr<z_tag> c;
 
    // Defines an expression:
    auto expr = (a+3)/b+c;
 
    // And evaluate it: (c++14)
    std::cout << expr.eval(a=6,b=3,c=-13) << "\n";
    return EXIT_SUCCESS;
}