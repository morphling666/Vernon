#include <iostream>
#include <eigen3/Eigen/Eigen>
using namespace std;
using namespace Eigen;

namespace Vernon {

MatrixXf pinv(MatrixXf &A)
{
    /*
    A = U * S * V.transpose()
    A.pinv() = V * S.inv * U.transpose()
    A.pinv() * A = I
    */
    Eigen::JacobiSVD<Eigen::MatrixXf> svd(A, Eigen::ComputeFullU | Eigen::ComputeFullV);
    int row = A.rows();
    int col = A.cols();
    int k = min(row,col);
    MatrixXf A_inv = Eigen::MatrixXf::Zero(col,row);
    MatrixXf singularValues = svd.singularValues();
    MatrixXf singularValues_inv = Eigen::MatrixXf::Zero(col, row);
    for (int i = 0; i < k; ++i)
    {
        singularValues_inv(i, i) = 1.0f / singularValues(i);
    }
    A_inv = svd.matrixV() * singularValues_inv * svd.matrixU().transpose();

    return A_inv;

}

void LinearEquationSolver(Eigen::MatrixXf &A, Eigen::MatrixXf &X, Eigen::MatrixXf &b) {
    X = pinv(A) * b;
    //X = A.inverse() * b;
}

float sign_utils(float x) {
    if(x == 0.0)
        return 0.0f;
    else if(x > 0.0)
        return 1.0;
    else
        return -1.0;
}

}
