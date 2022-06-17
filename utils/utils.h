#ifndef UTILS_H
#define UTILS_H

#include <eigen3/Eigen/Eigen>

Eigen::MatrixXf pinv(Eigen::MatrixXf &A);
void LinearEquationSolver(Eigen::MatrixXf &A, Eigen::MatrixXf &X, Eigen::MatrixXf &b);
float sign_utils(float x);

#endif
